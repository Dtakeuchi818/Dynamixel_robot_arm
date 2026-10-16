"""LeRobotから観測・操作するため、リーダーとフォロワーを独立起動する。"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    share = FindPackageShare("dynamixel_arm_bringup")
    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "follower.launch.py"])),
        launch_arguments={"initial_mode": "HOLD"}.items(),
    )
    # LeRobot側がleaderの観測とfollowerへのactionを同じ時刻で収録する。
    leader = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "leader.launch.py"]))
    )
    return LaunchDescription([follower, leader])
