from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    EqualsSubstitution,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    control_mode = LaunchConfiguration('control_mode')
    package_share = FindPackageShare('steadywin_can_hardware')
    robot_file = PathJoinSubstitution(
        [package_share, 'config', 'test_robot.urdf']
    )
    controller_file = PathJoinSubstitution(
        [package_share, 'config', 'test_controllers.yaml']
    )

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            robot_file,
            ' control_mode:=',
            control_mode,
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controller_file],
        remappings=[('/robot_description', '/robot_description')],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
        ],
        output='screen',
    )

    position_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'forward_position_controller',
            '--controller-manager',
            '/controller_manager',
        ],
        condition=IfCondition(
            EqualsSubstitution(control_mode, 'position')
        ),
        output='screen',
    )

    velocity_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'forward_velocity_controller',
            '--controller-manager',
            '/controller_manager',
        ],
        condition=IfCondition(
            EqualsSubstitution(control_mode, 'velocity')
        ),
        output='screen',
    )

    mit_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'mit_forward_controller',
            '--controller-manager',
            '/controller_manager',
        ],
        condition=IfCondition(
            EqualsSubstitution(control_mode, 'mit')
        ),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'control_mode',
            default_value='position',
            description='CAN control mode: position, velocity, or mit',
        ),
        robot_state_publisher,
        control_node,
        joint_state_spawner,
        position_spawner,
        velocity_spawner,
        mit_spawner,
    ])
