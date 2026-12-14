from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'enable_static_path',
            default_value='true'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('taxi_teleop'),
                    'launch',
                    'gamepad_teleop.launch.py'
                ])
            )
        ),
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('taxi_localization'),
                    'launch',
                    'localization.launch.py'
                ])
            )
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('sllidar_ros2'),
                    'launch',
                    'sllidar_a2m8_launch.py'
                ])
            ),
            launch_arguments={
                'serial_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_1f7b6139abdc10429fc108fe248d1f1d-if00-port0',
                'serial_baudrate': '115200',
                'frame_id': 'laser'
            }.items()
        ),

        Node(
            package='taxi_serial_bridge',
            executable='serial_bridge',
            output='screen'
        ),

        Node(
            package='taxi_odometry',
            executable='wheel_odometry',
            output='screen',
            parameters=[{'publish_tf': False}]
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_transform',
            arguments=[
                '--x', '0.2918',
                '--y', '0.0',
                '--z', '0.0727',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '2.42',
                '--frame-id', 'base_link',
                '--child-frame-id', 'laser'
            ]
        ),

        Node(
            package='nmea_navsat_driver',
            executable='nmea_serial_driver',
            namespace='gps',
            parameters=[{
                'port': '/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0',
                'baud': 4800,
                'frame_id': 'gps_link'
            }],
            output='screen'
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gps_transform',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '0.0',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'gps_link'
            ],
        ),

        Node(
            package='taxi_navigation',
            executable='control_mux',
            name='control_mux',
            output='screen'
        ),

        # A* route planner
        Node(
            package='taxi_navigation',
            executable='path_publisher',
            condition=IfCondition(LaunchConfiguration('enable_static_path')),
            parameters=[{
                'map_file': PathJoinSubstitution([
                        FindPackageShare('taxi_navigation'),
                        'config',
                        'road_network_test.yaml'
                    ]),
                    'start': 'inicio',
                    'goal': 'fim'
            }],
            output='screen'
        ),

        # Pure Pursuit
        Node(
            package='taxi_navigation',
            executable='path_follower',
            parameters=[{
                'goal_tolerance': 0.35,
                'lookahead': 1.0,
            }],
            remappings=[
                ('/navigation/test_odom', '/odometry/filtered')
            ],
            output='screen'
        ),

        Node(
            package='taxi_navigation',
            executable='filtered_path',
            output='screen'
        )
    ])