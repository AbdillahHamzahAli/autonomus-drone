from glob import glob

from setuptools import find_packages, setup

setup(
    name='drone_racing',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/drone_racing']),
        ('share/drone_racing', ['package.xml']),
        ('share/drone_racing/launch', glob('launch/*.launch.py')),
        ('share/drone_racing/config', glob('config/*.yaml')),
        ('share/drone_racing/config/openvins', glob('config/openvins/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anno',
    maintainer_email='user@example.com',
    description='Drone balap otomatis dengan PX4, Gazebo, dan YOLO-pose',
    license='MIT',
    entry_points={'console_scripts': [
        'racer = drone_racing.racer:main',
        'known_gates = drone_racing.known_gates:main',
        'referee = drone_racing.referee:main',
        'gate_detector = drone_racing.gate_detector:main',
        'gate_mapper = drone_racing.gate_mapper:main',
        'vio_bridge = drone_racing.vio_bridge:main',
        'make_world = drone_racing.make_world:main',
        'capture_dataset = drone_racing.capture_dataset:main',
    ]},
)
