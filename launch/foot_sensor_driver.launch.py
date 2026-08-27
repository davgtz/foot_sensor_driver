from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    left_port = LaunchConfiguration('left_port')
    right_port = LaunchConfiguration('right_port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'left_port', default_value='/dev/foot_sensor_left',
            description='Stable serial device path for the left-foot ESP32'),
        DeclareLaunchArgument(
            'right_port', default_value='/dev/foot_sensor_right',
            description='Stable serial device path for the right-foot ESP32'),
        Node(
            package='foot_sensor_driver',
            executable='foot_sensor_driver',
            namespace='left',
            name='foot_sensor_driver',
            output='screen',
            parameters=[{
                'port': left_port,
                'topic': 'foot_sensors/data',
                'frame_id': 'left_foot_sensors',
            }],
        ),
        Node(
            package='foot_sensor_driver',
            executable='foot_sensor_driver',
            namespace='right',
            name='foot_sensor_driver',
            output='screen',
            parameters=[{
                'port': right_port,
                'topic': 'foot_sensors/data',
                'frame_id': 'right_foot_sensors',
            }],
        ),
    ])
