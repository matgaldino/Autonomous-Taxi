"""One-command Vazy launch: demo on Nitro or real vehicle on Raspberry Pi.

Examples:
  ros2 launch taxi_bringup vazy.launch.py demo_mode:=true
  ros2 launch taxi_bringup vazy.launch.py demo_mode:=false \
      map_file:=/absolute/path/real_map.yaml \
      stops_file:=/absolute/path/real_stops.yaml \
      enable_vehicle_motion:=true
"""

import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _validate(context, *args, **kwargs):
    demo = LaunchConfiguration('demo_mode').perform(context).lower() in ('true', '1')
    moving = LaunchConfiguration('enable_vehicle_motion').perform(context).lower() in ('true', '1')
    if demo and moving:
        raise RuntimeError('Cannot enable physical vehicle motion in demo_mode')
    if not demo and moving:
        map_file = LaunchConfiguration('map_file').perform(context)
        stops_file = LaunchConfiguration('stops_file').perform(context)
        if not (os.path.isfile(map_file) and os.path.isfile(stops_file)):
            raise RuntimeError('Real map and stops YAML files are required for vehicle motion')
        if os.path.basename(map_file) in ('road_network.yaml', 'road_network_test.yaml'):
            raise RuntimeError('Simulated road network cannot drive the physical vehicle')
        if os.path.basename(stops_file) == 'demo_stops.yaml':
            raise RuntimeError('Demo stop mapping cannot drive the physical vehicle')
    return []


def generate_launch_description():
    nav_share = FindPackageShare('taxi_navigation')
    bringup_share = FindPackageShare('taxi_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('demo_mode', default_value='true'),
        DeclareLaunchArgument('enable_vehicle_motion', default_value='false'),
        DeclareLaunchArgument('map_file', default_value=PathJoinSubstitution([
            nav_share, 'config', 'road_network.yaml'])),
        DeclareLaunchArgument('stops_file', default_value=PathJoinSubstitution([
            nav_share, 'config', 'demo_stops.yaml'])),
        OpaqueFunction(function=_validate),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                bringup_share, 'launch', 'vehicle.launch.py'])),
            launch_arguments={'enable_static_path': 'false'}.items(),
            condition=UnlessCondition(LaunchConfiguration('demo_mode')),
        ),
        Node(
            package='taxi_mqtt_bridge', executable='mqtt_bridge',
            name='mqtt_bridge', output='screen',
        ),
        Node(
            package='taxi_navigation', executable='ride_manager',
            name='ride_manager', output='screen',
            parameters=[{
                'map_file': LaunchConfiguration('map_file'),
                'stops_file': LaunchConfiguration('stops_file'),
                'demo_mode': ParameterValue(LaunchConfiguration('demo_mode'), value_type=bool),
                'enable_vehicle_motion': ParameterValue(
                    LaunchConfiguration('enable_vehicle_motion'), value_type=bool),
            }],
        ),
    ])
