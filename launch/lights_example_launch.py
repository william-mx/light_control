from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
             arguments=['serial', '-b', '921600', '--dev', '/dev/stm32_nucleo'], output='screen'),
        TimerAction(period=10.0, actions=[
            Node(package='light_control', executable='switch_lights_on', output='screen'),
        ]),
    ])
