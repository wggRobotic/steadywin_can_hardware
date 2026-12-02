from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    common_launch = PathJoinSubstitution([
        FindPackageShare('steadywin_can_hardware'),
        'launch',
        'test_motor.launch.py',
    ])
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(common_launch),
            launch_arguments={'control_mode': 'velocity'}.items(),
        )
    ])
