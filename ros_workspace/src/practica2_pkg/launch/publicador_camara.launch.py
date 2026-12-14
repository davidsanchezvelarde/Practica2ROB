"""
Launch de la cámara, la ingesta y la corrección (Parte 1, puntos 1, 2 y 4).

Arranca tres nodos:

* ``usb_cam_node_exe`` (paquete ``usb_cam``): abre la webcam con V4L2 y
  publica cada fotograma como ``sensor_msgs/Image`` en ``/image_raw`` y la
  calibración de ``config/ost.yaml`` en ``/camera_info``. Su configuración
  está en ``config/usb_cam_params.yaml``.
* ``ingestor_imagenes`` (este paquete): se suscribe a ``/image_raw`` y guarda
  10 imágenes distintas entre sí. Al terminar se cierra, pero la cámara sigue
  publicando.
* ``corrector_imagen`` (este paquete): corrige la distorsión de
  ``/image_raw`` con la calibración de ``/camera_info`` y publica el
  resultado en ``/image_rect``.

Uso::

    ros2 launch practica2_pkg publicador_camara.launch.py
    ros2 launch practica2_pkg publicador_camara.launch.py \
        video_device:=/dev/video2
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PAQUETE: str = 'practica2_pkg'


def generate_launch_description() -> LaunchDescription:
    """
    Construye la descripción del launch con la cámara y los nodos propios.

    Returns
    -------
    LaunchDescription
        Argumento del dispositivo y nodos a lanzar.

    """
    # El dispositivo se deja como argumento (y no fijo) porque el índice
    # /dev/videoX cambia según el equipo y las cámaras conectadas.
    video_device_arg = DeclareLaunchArgument(
        'video_device',
        default_value='/dev/video0',
        description='Dispositivo V4L2 de la cámara.',
    )

    parametros_camara: str = os.path.join(
        get_package_share_directory(PAQUETE), 'config', 'usb_cam_params.yaml')

    # El orden importa: los parámetros posteriores sobrescriben a los
    # anteriores, así que video_device del argumento manda sobre el YAML.
    camara_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[
            parametros_camara,
            {'video_device': LaunchConfiguration('video_device')},
        ],
    )

    ingestor_node = Node(
        package=PAQUETE,
        executable='ingestor_imagenes',
        name='ingestor_imagenes',
        output='screen',
    )

    corrector_node = Node(
        package=PAQUETE,
        executable='corrector_imagen',
        name='corrector_imagen',
        output='screen',
    )

    return LaunchDescription([
        video_device_arg,
        camara_node,
        ingestor_node,
        corrector_node,
    ])
