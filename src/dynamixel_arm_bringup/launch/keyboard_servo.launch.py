"""フォロワー、MoveIt Servo、キーボード入力をまとめて起動する。"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("dynamixel_arm_bringup"), "launch", "follower.launch.py"
        ])),
        launch_arguments={"initial_mode": "MOVEIT_SERVO"}.items(),
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("dynamixel_arm_moveit_config"), "launch", "move_group.launch.py"
        ]))
    )
    servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("dynamixel_arm_moveit_config"), "launch", "servo.launch.py"
        ]))
    )
    keyboard_config = PathJoinSubstitution([
        FindPackageShare("dynamixel_arm_teleop"), "config", "keyboard.yaml"
    ])
    keyboard = Node(
        package="dynamixel_arm_teleop",
        executable="keyboard_servo",
        output="screen",
        emulate_tty=True,
        parameters=[keyboard_config],
    )
    return LaunchDescription([follower, move_group, servo, keyboard])
