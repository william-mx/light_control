from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='light_control', executable='switch_lights_on', output='screen'),
    ])
