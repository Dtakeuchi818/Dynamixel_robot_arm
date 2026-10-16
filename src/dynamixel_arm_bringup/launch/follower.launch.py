"""フォロワー実機、制御権管理、ros2_controlをまとめて起動する。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config_file = LaunchConfiguration("config_file")
    use_fake = LaunchConfiguration("use_fake_transport")
    initial_mode = LaunchConfiguration("initial_mode")
    description_file = PathJoinSubstitution(
        [FindPackageShare("dynamixel_arm_description"), "urdf", "arm.urdf.xacro"]
    )
    controller_file = PathJoinSubstitution(
        [FindPackageShare("dynamixel_arm_description"), "config", "controllers.yaml"]
    )
    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ", description_file,
                " use_ros2_control:=true",
                " command_topic:=/follower/commands/ros2_control",
                " state_topic:=/follower/hardware/joint_states",
            ]),
            value_type=str,
        )
    }

    nodes = [
        Node(
            package="dynamixel_arm_driver",
            executable="motor_io_node",
            namespace="follower",
            output="screen",
            parameters=[{
                "config_file": config_file,
                "use_fake_transport": ParameterValue(use_fake, value_type=bool),
            }],
        ),
        Node(
            package="dynamixel_arm_control",
            executable="mode_manager",
            namespace="follower",
            output="screen",
            parameters=[{"initial_mode": initial_mode}],
        ),
        Node(
            package="dynamixel_arm_control",
            executable="command_router",
            namespace="follower",
            output="screen",
            parameters=[{
                "state_topic": "hardware/joint_states",
                "output_topic": "hardware/joint_commands",
            }],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace="follower",
            output="screen",
            parameters=[robot_description, controller_file],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="follower",
            output="screen",
            parameters=[robot_description],
            remappings=[("joint_states", "/follower/joint_states")],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "--controller-manager", "/follower/controller_manager"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["arm_controller", "--controller-manager", "/follower/controller_manager"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["gripper_controller", "--controller-manager", "/follower/controller_manager"],
        ),
    ]
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("dynamixel_arm_bringup"), "config", "follower.example.yaml"
            ]),
            description="校正済みフォロワー設定ファイル",
        ),
        DeclareLaunchArgument("use_fake_transport", default_value="false"),
        DeclareLaunchArgument("initial_mode", default_value="HOLD"),
        *nodes,
    ])
