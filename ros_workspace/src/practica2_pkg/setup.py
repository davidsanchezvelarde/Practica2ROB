from glob import glob

from setuptools import find_packages, setup

package_name = 'practica2_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='laboratorio',
    maintainer_email='gorkaruiz2004@gmail.com',
    description=(
        'Práctica 2 de ROS 2: ingesta, calibración y procesamiento de '
        'imágenes con usb_cam, camera_calibration y OpenCV.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ingestor_imagenes = practica2_pkg.ingestor_imagenes:main',
            'corrector_imagen = practica2_pkg.corrector_imagen:main',
        ],
    },
)
