"""
Nodo que aplica la calibración de la cámara a sus imágenes con OpenCV.

Lee la calibración (K, D, R, P) que ``usb_cam`` publica en ``/camera_info``
y con ella corrige la distorsión de cada imagen de ``/image_raw``. La imagen
corregida se publica en ``/image_rect``.

La corrección se hace en dos fases:

1. Con el primer ``CameraInfo`` se calculan una sola vez los mapas de
   corrección (``cv2.initUndistortRectifyMap``): para cada píxel de la imagen
   corregida, de qué posición de la imagen original hay que tomar el color.
2. Con cada imagen solo se aplican esos mapas (``cv2.remap``), que es mucho
   más barato que ``cv2.undistort``, el cual recalcula los mapas en cada
   llamada.
"""

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

# Codificación de las imágenes de OpenCV en color.
CODIFICACION_OPENCV: str = 'bgr8'

# Segundos entre avisos repetidos mientras no haya calibración disponible.
PERIODO_AVISO_S: float = 5.0


class CorrectorImagen(Node):
    """
    Corrige la distorsión de las imágenes usando la calibración de la cámara.

    Parámetros ROS
    --------------
    topic_imagen : str
        Topic de entrada con la imagen sin corregir.
    topic_info : str
        Topic ``CameraInfo`` con la calibración de la cámara.
    topic_salida : str
        Topic donde se publica la imagen corregida.

    """

    def __init__(self) -> None:
        """Declara los parámetros, las suscripciones y el publicador."""
        super().__init__('corrector_imagen')

        topic_imagen: str = self.declare_parameter(
            'topic_imagen', '/image_raw').value
        topic_info: str = self.declare_parameter(
            'topic_info', '/camera_info').value
        topic_salida: str = self.declare_parameter(
            'topic_salida', '/image_rect').value

        self._bridge: CvBridge = CvBridge()
        # Mapas de corrección (coordenada x e y de origen para cada píxel).
        # Son None hasta recibir la calibración.
        self._mapa_x: np.ndarray | None = None
        self._mapa_y: np.ndarray | None = None
        self._tamano_calibrado: tuple[int, int] | None = None

        self._suscripcion_info = self.create_subscription(
            CameraInfo, topic_info, self._info_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, topic_imagen, self._imagen_callback,
            qos_profile_sensor_data)
        self._publicador = self.create_publisher(
            Image, topic_salida, qos_profile_sensor_data)

        self.get_logger().info(
            f'Esperando calibración en "{topic_info}" para corregir '
            f'"{topic_imagen}" -> "{topic_salida}"')

    def _info_callback(self, info: CameraInfo) -> None:
        """
        Calcula los mapas de corrección a partir de la calibración recibida.

        La calibración es fija, así que basta con el primer mensaje: después
        se elimina la suscripción para no procesar ~30 mensajes por segundo
        que no aportan nada.

        Parameters
        ----------
        info : CameraInfo
            Calibración publicada por la cámara.

        """
        matriz_k: np.ndarray = np.array(info.k, dtype=np.float64).reshape(3, 3)
        # Sin calibración, usb_cam publica K con todo ceros.
        if not np.any(matriz_k):
            self.get_logger().warn(
                'CameraInfo sin calibración (K a ceros). ¿Falta '
                'camera_info_url en usb_cam?',
                throttle_duration_sec=PERIODO_AVISO_S)
            return

        coeficientes_d: np.ndarray = np.array(info.d, dtype=np.float64)
        matriz_r: np.ndarray = np.array(info.r, dtype=np.float64).reshape(3, 3)
        # P es 3x4; sus 3 primeras columnas son la matriz de cámara de la
        # imagen ya corregida (la calcula cameracalibrator para que la imagen
        # corregida no tenga bordes negros).
        matriz_p: np.ndarray = np.array(
            info.p, dtype=np.float64).reshape(3, 4)[:, :3]
        tamano: tuple[int, int] = (info.width, info.height)

        self._mapa_x, self._mapa_y = cv2.initUndistortRectifyMap(
            matriz_k, coeficientes_d, matriz_r, matriz_p, tamano,
            cv2.CV_32FC1)
        self._tamano_calibrado = tamano

        self.destroy_subscription(self._suscripcion_info)
        self.get_logger().info(
            f'Calibración cargada ({tamano[0]}x{tamano[1]}). '
            'Corrigiendo imágenes.')

    def _imagen_callback(self, mensaje: Image) -> None:
        """
        Corrige la distorsión de una imagen y publica el resultado.

        Parameters
        ----------
        mensaje : Image
            Imagen sin corregir publicada por la cámara.

        """
        if self._mapa_x is None or self._mapa_y is None:
            self.get_logger().warn(
                'Imagen recibida antes que la calibración: se descarta.',
                throttle_duration_sec=PERIODO_AVISO_S)
            return

        if (mensaje.width, mensaje.height) != self._tamano_calibrado:
            self.get_logger().error(
                f'La imagen es {mensaje.width}x{mensaje.height} pero la '
                f'calibración es para {self._tamano_calibrado}: no se puede '
                'aplicar.',
                throttle_duration_sec=PERIODO_AVISO_S)
            return

        try:
            imagen: np.ndarray = self._bridge.imgmsg_to_cv2(
                mensaje, desired_encoding=CODIFICACION_OPENCV)
        except CvBridgeError as error:
            self.get_logger().error(f'No se pudo convertir la imagen: {error}')
            return

        # Interpolación bilineal: los mapas apuntan a posiciones no enteras
        # de la imagen original y hay que estimar el color entre píxeles.
        corregida: np.ndarray = cv2.remap(
            imagen, self._mapa_x, self._mapa_y, cv2.INTER_LINEAR)

        salida: Image = self._bridge.cv2_to_imgmsg(
            corregida, encoding=CODIFICACION_OPENCV)
        # Se conserva la cabecera original (instante de captura y frame).
        salida.header = mensaje.header
        self._publicador.publish(salida)


def main(args: list[str] | None = None) -> None:
    """Ejecuta el nodo corrector hasta recibir Ctrl+C."""
    rclpy.init(args=args)
    corrector = CorrectorImagen()
    try:
        rclpy.spin(corrector)
    except KeyboardInterrupt:
        pass
    finally:
        corrector.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
