from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _wait_for_micro(context):
    if getattr(context.locals, 'micro_startup', {}).get('ready', False):
        return [TimerAction(period=10.0, actions=[Node(package='light_control', executable='switch_lights_on', output='screen')])]
    return [TimerAction(period=0.2, actions=[OpaqueFunction(function=_wait_for_micro)])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('reset_micro', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([FindPackageShare('vehicle_control'), '/launch/micro_launch.py']),
            launch_arguments={'reset_micro': LaunchConfiguration('reset_micro')}.items(),
        ),
        OpaqueFunction(function=_wait_for_micro),
    ])
