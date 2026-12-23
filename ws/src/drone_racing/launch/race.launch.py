"""Lomba: pengendali + sumber posisi gate (kamera atau file) + wasit."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_racing.track import load_track

PROJECT = os.environ.get('PROJECT_DIR', '/project')


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('drone_racing'))
    track_file = str(share / 'config' / f'track_{arg("track")}.yaml')
    laps = int(arg('laps'))
    sim_time = {'use_sim_time': True}
    actions = [
        Node(package='drone_racing', executable='racer', output='screen', parameters=[sim_time, {
            'speed': float(arg('speed')), 'max_accel': float(arg('max_accel')), 'laps': laps,
            'gate_count': len(load_track(track_file).gates)}]),
        Node(package='drone_racing', executable='referee', output='screen', parameters=[sim_time, {
            'track': track_file, 'laps': laps, 'report': arg('report')}]),
    ]
    if arg('vision').lower() in ('true', '1'):
        camera = str(share / 'config/camera.yaml')
        actions += [
            # Python venv khusus YOLO
            ExecuteProcess(output='screen', cmd=[
                '/opt/yolo/bin/python', '-m', 'drone_racing.gate_detector', '--ros-args',
                '-p', 'use_sim_time:=true', '-p', f'camera:={camera}', '-p', f'weights:={arg("weights")}']),
            Node(package='drone_racing', executable='gate_mapper', output='screen',
                 parameters=[sim_time, {'camera': camera}]),
        ]
    else:
        actions.append(Node(package='drone_racing', executable='known_gates', output='screen',
                            parameters=[{'track': track_file}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='oval'),
        DeclareLaunchArgument('vision', default_value='true', description='false = posisi gate dari file'),
        DeclareLaunchArgument('speed', default_value='5.0', description='m/s'),
        DeclareLaunchArgument('max_accel', default_value='6.0', description='m/s^2'),
        DeclareLaunchArgument('laps', default_value='1'),
        DeclareLaunchArgument('weights', default_value=f'{PROJECT}/models/gate_pose.pt'),
        DeclareLaunchArgument('report', default_value='', description='simpan hasil wasit ke file JSON'),
        OpaqueFunction(function=setup),
    ])
