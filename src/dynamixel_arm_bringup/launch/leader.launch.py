"""Torque OFF・読取専用のリーダーアームを起動する。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config_file = LaunchConfiguration("config_file")
    use_fake = LaunchConfiguration("use_fake_transport")
    publish_tf = LaunchConfiguration("publish_tf")
    description_file = PathJoinSubstitution(
        [FindPackageShare("dynamixel_arm_description"), "urdf", "arm.urdf.xacro"]
    )
    leader_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", description_file, " use_ros2_control:=false prefix:=leader_"]),
            value_type=str,
        )
    }
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("dynamixel_arm_bringup"), "config", "leader.example.yaml"
            ]),
        ),
        DeclareLaunchArgument("use_fake_transport", default_value="false"),
        DeclareLaunchArgument("publish_tf", default_value="false"),
        Node(
            package="dynamixel_arm_driver",
            executable="motor_io_node",
            namespace="leader",
            output="screen",
            parameters=[{
                "config_file": config_file,
                "state_topic": "joint_states",
                "use_fake_transport": ParameterValue(use_fake, value_type=bool),
            }],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="leader",
            parameters=[leader_description],
            condition=IfCondition(publish_tf),
        ),
    ])
