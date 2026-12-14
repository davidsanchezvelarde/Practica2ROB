# practica2_pkg

Ingesta, calibración y procesamiento de imágenes con ROS 2 Jazzy, `usb_cam`, `camera_calibration` y OpenCV.

## Requisitos

```bash
sudo apt install -y ros-jazzy-camera-calibration
```

En el contenedor del laboratorio las ventanas gráficas se ven en noVNC: http://localhost:6081/vnc.html

## Compilar

```bash
cd ~/ros_workspace
colcon build --packages-select practica2_pkg
source install/setup.bash
```

## 1. Publicador y ingesta de imágenes

```bash
ros2 launch practica2_pkg publicador_camara.launch.py   # video_device:=/dev/videoX para otra cámara
```

Lanza tres nodos:

- `usb_cam`: publica la cámara en `/image_raw` y la calibración de `config/ost.yaml` en `/camera_info`. Su configuración (resolución, `camera_info_url`) está en `config/usb_cam_params.yaml`.
- `ingestor_imagenes`: guarda en `imagenes_capturadas/` 10 imágenes distintas entre sí y termina. Una imagen solo se guarda si su diferencia media (en gris, 0-255) con todas las ya guardadas supera `umbral_diferencia`.
- `corrector_imagen`: corrige la distorsión de `/image_raw` con la calibración de `/camera_info` y publica `/image_rect` (ver apartado 3).

Parámetros del ingestor: `topic_imagen` (`/image_raw`), `num_imagenes` (`10`), `umbral_diferencia` (`10.0`), `directorio_salida` (`imagenes_capturadas`).

## 2. Calibración

Tablero: [`recursos/tablero_calibracion_8x6_25mm.pdf`](recursos/tablero_calibracion_8x6_25mm.pdf) (8x6 esquinas interiores, cuadrado de 25 mm), impreso al 100 % sobre superficie rígida.

```bash
# Terminal 1
ros2 run usb_cam usb_cam_node_exe

# Terminal 2
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --ros-args -r image:=/image_raw -r camera/set_camera_info:=/usb_cam/set_camera_info
```

| Argumento | Significado |
|---|---|
| `--size 8x6` | Esquinas interiores del tablero (no cuadrados) |
| `--square 0.025` | Lado del cuadrado en metros |
| `-r image:=/image_raw` | Topic de imagen que escucha el calibrador |
| `-r camera/set_camera_info:=...` | Servicio de la cámara (en ROS 2 se remapea el nombre completo) |

En la ventana: mover el tablero despacio por toda la imagen (bordes, cerca/lejos, inclinado) hasta llenar las barras X, Y, Size y Skew → **CALIBRATE** → **SAVE**. El resultado queda en `/tmp/calibrationdata.tar.gz`; su `ost.yaml` se copia a `config/ost.yaml`.

```bash
tar -xzf /tmp/calibrationdata.tar.gz -C /tmp ost.yaml && cp /tmp/ost.yaml src/practica2_pkg/config/
```

## 3. Aplicación de la calibración

El nodo `corrector_imagen` se lanza junto con la cámara (necesita `usb_cam` con la calibración cargada):

```bash
ros2 launch practica2_pkg publicador_camara.launch.py
```

O por separado, con la cámara ya lanzada:

```bash
ros2 run practica2_pkg corrector_imagen
```

Funcionamiento:

1. Lee K, D, R y P del primer mensaje de `/camera_info` y precalcula los mapas de corrección con `cv2.initUndistortRectifyMap`.
2. Por cada imagen de `/image_raw`: la convierte con `cv_bridge`, aplica los mapas con `cv2.remap` y publica el resultado en `/image_rect`.

Precalcular los mapas evita repetir el cálculo en cada imagen (`remap` ≈ 0,5 ms frente a ≈ 6 ms de `cv2.undistort`). La imagen corregida tiene como matriz de cámara la `P` de `/camera_info`.

Para ver la imagen original y la corregida:

```bash
ros2 run rqt_image_view rqt_image_view /image_raw
ros2 run rqt_image_view rqt_image_view /image_rect
```

Parámetros: `topic_imagen` (`/image_raw`), `topic_info` (`/camera_info`), `topic_salida` (`/image_rect`).
