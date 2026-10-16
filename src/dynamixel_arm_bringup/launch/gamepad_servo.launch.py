"""フォロワー、MoveIt Servo、DualShock 4入力をまとめて起動する。"""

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
    gamepad_config = PathJoinSubstitution([
        FindPackageShare("dynamixel_arm_teleop"), "config", "dualshock4.yaml"
    ])
    joy = Node(package="joy", executable="joy_node", output="screen")
    gamepad = Node(
        package="dynamixel_arm_teleop",
        executable="gamepad_servo",
        output="screen",
        parameters=[gamepad_config],
    )
    return LaunchDescription([follower, move_group, servo, joy, gamepad])
