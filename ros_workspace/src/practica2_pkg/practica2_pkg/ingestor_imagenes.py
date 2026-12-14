"""
Nodo suscriptor que ingiere y almacena imágenes distintas de la cámara.

Se suscribe al topic de imagen publicado por ``usb_cam`` y guarda en disco
las primeras ``num_imagenes`` imágenes (10 por defecto) que sean diferentes
entre sí. Una imagen recibida solo se guarda si se diferencia lo suficiente
de **todas** las ya guardadas; si no, se descarta y se espera a la
siguiente. Al completar el número pedido el nodo termina.
"""

from pathlib import Path

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# Codificación de las imágenes de OpenCV (cv2.imwrite espera BGR).
CODIFICACION_OPENCV: str = 'bgr8'

# Tamaño reducido (ancho, alto) al que se escalan las imágenes para
# compararlas. Al reducir se promedian píxeles vecinos, lo que atenúa el
# ruido del sensor y hace la comparación mucho más barata.
TAMANO_COMPARACION: tuple[int, int] = (160, 120)


class IngestorImagenes(Node):
    """
    Suscriptor que almacena un número fijo de imágenes distintas entre sí.

    Parámetros ROS
    --------------
    topic_imagen : str
        Topic ``sensor_msgs/Image`` del que se reciben las imágenes.
    num_imagenes : int
        Número de imágenes diferentes a almacenar.
    directorio_salida : str
        Carpeta donde se guardan las imágenes (se crea si no existe).
    umbral_diferencia : float
        Diferencia absoluta media mínima (niveles de gris, 0-255) que debe
        haber entre una imagen nueva y cada una de las guardadas. Con la
        escena quieta el ruido de la webcam ronda 1, así que el valor por
        defecto (10) solo se supera si algo cambia realmente en la escena.

    """

    def __init__(self) -> None:
        """Lee los parámetros, prepara la carpeta de salida y se suscribe."""
        super().__init__('ingestor_imagenes')

        self._topic_imagen: str = self.declare_parameter(
            'topic_imagen', '/image_raw').value
        self._num_imagenes: int = self.declare_parameter(
            'num_imagenes', 10).value
        self._umbral_diferencia: float = self.declare_parameter(
            'umbral_diferencia', 10.0).value
        directorio: str = self.declare_parameter(
            'directorio_salida', 'imagenes_capturadas').value

        self._directorio_salida: Path = Path(directorio).expanduser().resolve()
        self._directorio_salida.mkdir(parents=True, exist_ok=True)

        self._bridge: CvBridge = CvBridge()
        # Versiones reducidas en gris de las imágenes ya guardadas, usadas
        # únicamente para comparar con las nuevas.
        self._firmas_guardadas: list[np.ndarray] = []
        self.ingesta_completada: bool = False

        # QoS "sensor data": si el procesamiento va más lento que la cámara
        # se descartan fotogramas antiguos en lugar de acumularlos.
        self.create_subscription(
            Image,
            self._topic_imagen,
            self._imagen_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Esperando {self._num_imagenes} imágenes distintas en '
            f'"{self._topic_imagen}" -> {self._directorio_salida}')

    def _imagen_callback(self, mensaje: Image) -> None:
        """
        Procesa cada imagen recibida y la guarda si es nueva.

        Parameters
        ----------
        mensaje : Image
            Imagen publicada por la cámara.

        """
        if self.ingesta_completada:
            return

        try:
            imagen: np.ndarray = self._bridge.imgmsg_to_cv2(
                mensaje, desired_encoding=CODIFICACION_OPENCV)
        except CvBridgeError as error:
            self.get_logger().error(f'No se pudo convertir la imagen: {error}')
            return

        firma: np.ndarray = self._calcular_firma(imagen)
        if not self._es_diferente(firma):
            return

        self._guardar_imagen(imagen, firma)

        if len(self._firmas_guardadas) >= self._num_imagenes:
            self.ingesta_completada = True
            self.get_logger().info(
                f'Ingesta completada: {self._num_imagenes} imágenes en '
                f'{self._directorio_salida}')

    @staticmethod
    def _calcular_firma(imagen: np.ndarray) -> np.ndarray:
        """
        Obtiene una versión reducida en gris de la imagen para compararla.

        Se usa ``float32`` para que la resta posterior admita valores
        negativos (con ``uint8`` la resta desbordaría).

        Parameters
        ----------
        imagen : np.ndarray
            Imagen BGR a tamaño completo.

        Returns
        -------
        np.ndarray
            Imagen en gris de tamaño ``TAMANO_COMPARACION``.

        """
        reducida: np.ndarray = cv2.resize(
            imagen, TAMANO_COMPARACION, interpolation=cv2.INTER_AREA)
        gris: np.ndarray = cv2.cvtColor(reducida, cv2.COLOR_BGR2GRAY)
        return gris.astype(np.float32)

    def _es_diferente(self, firma: np.ndarray) -> bool:
        """
        Comprueba si la imagen difiere de todas las guardadas.

        Parameters
        ----------
        firma : np.ndarray
            Firma de la imagen candidata.

        Returns
        -------
        bool
            True si su diferencia con cada imagen guardada supera el umbral.

        """
        return all(
            float(np.mean(np.abs(firma - guardada))) > self._umbral_diferencia
            for guardada in self._firmas_guardadas
        )

    def _guardar_imagen(self, imagen: np.ndarray, firma: np.ndarray) -> None:
        """
        Escribe la imagen en disco y registra su firma.

        Parameters
        ----------
        imagen : np.ndarray
            Imagen BGR a guardar.
        firma : np.ndarray
            Firma asociada, para comparar con las imágenes futuras.

        """
        indice: int = len(self._firmas_guardadas) + 1
        ruta: Path = self._directorio_salida / f'imagen_{indice:02d}.png'
        if not cv2.imwrite(str(ruta), imagen):
            self.get_logger().error(f'No se pudo escribir {ruta}')
            return

        self._firmas_guardadas.append(firma)
        self.get_logger().info(
            f'[{indice}/{self._num_imagenes}] Guardada {ruta.name}')


def main(args: list[str] | None = None) -> None:
    """Ejecuta el ingestor hasta completar la captura o recibir Ctrl+C."""
    rclpy.init(args=args)
    ingestor = IngestorImagenes()
    try:
        # spin_once en bucle (en lugar de spin) para terminar el nodo por sí
        # solo en cuanto se han guardado todas las imágenes.
        while rclpy.ok() and not ingestor.ingesta_completada:
            rclpy.spin_once(ingestor)
    except KeyboardInterrupt:
        pass
    finally:
        ingestor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
