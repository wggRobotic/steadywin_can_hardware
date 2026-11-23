import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, FindExecutable


def generate_launch_description():
    urdf_file = os.path.expanduser(
        '~/workspace/quadruped_ws/src/steadywin_can_hardware/config/test_robot.urdf'
    )
    controller_file = os.path.expanduser(
        '~/workspace/quadruped_ws/src/steadywin_can_hardware/config/test_controllers.yaml'
    )

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_file]),
        value_type=str
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            controller_file,
            {
                'controller_manager': {
                    'ros__parameters': {
                        'forward_position_controller': {
                            'type': 'position_controllers/JointGroupPositionController'
                        }
                    }
                }
            },
        ],
        remappings=[('/robot_description', '/robot_description')],
        output='screen'
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    position_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'forward_position_controller',
            '--controller-manager', '/controller_manager',
            '-p', controller_file,
        ],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher_node,
        control_node,
        joint_state_broadcaster_spawner,
        position_controller_spawner
    ])