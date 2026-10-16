"""リーダーを手で動かし、フォロワーへリアルタイム追従させる。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    bringup_share = FindPackageShare("dynamixel_arm_bringup")
    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_share, "launch", "follower.launch.py"])
        ),
        launch_arguments={
            "config_file": LaunchConfiguration("follower_config"),
            "initial_mode": "LEADER_FOLLOWER",
        }.items(),
    )
    leader = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_share, "launch", "leader.launch.py"])
        ),
        launch_arguments={"config_file": LaunchConfiguration("leader_config")}.items(),
    )
    mapper = Node(
        package="dynamixel_arm_control",
        executable="leader_follower_mapper",
        output="screen",
        parameters=[{
            "mapping_file": LaunchConfiguration("mapping_file"),
            # デッドマンなしは机上確認専用。通常はtrueのまま使用する。
            "require_deadman": ParameterValue(
                LaunchConfiguration("require_deadman"), value_type=bool
            ),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "follower_config",
            default_value=PathJoinSubstitution([bringup_share, "config", "follower.example.yaml"]),
        ),
        DeclareLaunchArgument(
            "leader_config",
            default_value=PathJoinSubstitution([bringup_share, "config", "leader.example.yaml"]),
        ),
        DeclareLaunchArgument(
            "mapping_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("dynamixel_arm_control"),
                "config", "leader_to_follower.example.yaml",
            ]),
        ),
        DeclareLaunchArgument("require_deadman", default_value="true"),
        follower,
        leader,
        mapper,
    ])
