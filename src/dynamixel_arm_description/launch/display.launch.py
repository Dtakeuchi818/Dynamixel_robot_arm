"""関節状態からTFを生成してRViz2へ表示する。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_rviz = LaunchConfiguration("use_rviz")
    joint_states_topic = LaunchConfiguration("joint_states_topic")
    use_joint_state_publisher = LaunchConfiguration("use_joint_state_publisher")
    description_file = PathJoinSubstitution(
        [FindPackageShare("dynamixel_arm_description"), "urdf", "arm.urdf.xacro"]
    )
    rviz_file = PathJoinSubstitution(
        [FindPackageShare("dynamixel_arm_description"), "rviz", "follower.rviz"]
    )
    robot_description = {
        "robot_description": Command([
            "xacro ", description_file, " use_ros2_control:=false"
        ])
    }
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("joint_states_topic", default_value="/follower/joint_states"),
        DeclareLaunchArgument(
            "use_joint_state_publisher",
            default_value="false",
            description="Publish zero joint positions for a standalone model preview",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            parameters=[robot_description],
            remappings=[("/joint_states", joint_states_topic)],
            condition=IfCondition(use_joint_state_publisher),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[robot_description],
            remappings=[("/joint_states", joint_states_topic)],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_file],
            remappings=[("/follower/robot_description", "/robot_description")],
            condition=IfCondition(use_rviz),
            output="screen",
        ),
    ])

