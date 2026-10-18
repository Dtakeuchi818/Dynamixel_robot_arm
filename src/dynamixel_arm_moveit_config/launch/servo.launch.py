"""MoveIt Servoノードを起動するlaunchファイル。"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _load_yaml(path: Path) -> dict:
    """Servo設定をROSパラメータ辞書として読み込む。"""

    with path.open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def generate_launch_description() -> LaunchDescription:
    """Servo本体を起動する。move_groupとros2_controlは別途起動する。"""

    description_share = Path(get_package_share_directory("dynamixel_arm_description"))
    this_share = Path(get_package_share_directory("dynamixel_arm_moveit_config"))
    moveit_config = (
        MoveItConfigsBuilder("dynamixel_arm", package_name="dynamixel_arm_moveit_config")
        .robot_description(file_path=str(description_share / "urdf" / "arm.urdf.xacro"))
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    servo_parameters = _load_yaml(this_share / "config" / "servo.yaml")
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=[moveit_config.to_dict(), servo_parameters, {
            "moveit_servo.command_out_topic": LaunchConfiguration("command_out_topic"),
        }],
        remappings=[("joint_states", "/follower/joint_states")],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "command_out_topic",
            default_value=servo_parameters["moveit_servo"]["command_out_topic"],
            description="Servo軌道の出力先。実機へ送らない診断時は別トピックを指定する。",
        ),
        servo_node,
    ])
