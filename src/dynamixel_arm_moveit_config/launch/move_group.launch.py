"""MoveItの計画実行サーバーだけを起動するlaunchファイル。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    """ハードウェア起動とは分離してmove_groupを構成する。"""

    description_share = Path(get_package_share_directory("dynamixel_arm_description"))
    moveit_config = (
        MoveItConfigsBuilder("dynamixel_arm", package_name="dynamixel_arm_moveit_config")
        .robot_description(file_path=str(description_share / "urdf" / "arm.urdf.xacro"))
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": False}],
        remappings=[("joint_states", "/follower/joint_states")],
    )
    return LaunchDescription([move_group])
