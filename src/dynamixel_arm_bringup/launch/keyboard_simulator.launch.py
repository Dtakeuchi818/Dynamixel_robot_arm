"""実機なしでキーボード指令をRViz2へ可視化する。"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config_file = LaunchConfiguration("config_file")
    use_rviz = LaunchConfiguration("use_rviz")
    start_keyboard = LaunchConfiguration("start_keyboard")
    auto_start_servo = LaunchConfiguration("auto_start_servo")
    simulator_config_file = LaunchConfiguration("simulator_config_file")
    simulator_speed_scale = LaunchConfiguration("simulator_speed_scale")
    bringup_share = FindPackageShare("dynamixel_arm_bringup")

    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_share, "launch", "follower.launch.py"])
        ),
        launch_arguments={
            "config_file": config_file,
            "use_simulator": "true",
            "simulator_config_file": simulator_config_file,
            "simulator_speed_scale": simulator_speed_scale,
            "initial_mode": "MOVEIT_SERVO",
        }.items(),
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("dynamixel_arm_moveit_config"),
            "launch",
            "move_group.launch.py",
        ]))
    )
    servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("dynamixel_arm_moveit_config"),
            "launch",
            "servo.launch.py",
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
        condition=IfCondition(start_keyboard),
    )
    visualizer = Node(
        package="dynamixel_arm_tools",
        executable="simulation_visualizer",
        output="screen",
    )

    rviz_config = PathJoinSubstitution([
        FindPackageShare("dynamixel_arm_description"),
        "rviz",
        "keyboard_simulator.rviz",
    ])
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(use_rviz),
    )

    # Jazzy版MoveIt Servoはサービスで入力形式を選択する（1: Twist）。
    # 少し待ってからROS CLIを起動し、サービスが現れるまでCLI側に待機させる。
    start_servo = TimerAction(
        period=3.0,
        actions=[ExecuteProcess(
            cmd=[
                "ros2", "service", "call",
                "/servo_node/switch_command_type",
                "moveit_msgs/srv/ServoCommandType",
                "{command_type: 1}",
            ],
            output="screen",
            condition=IfCondition(auto_start_servo),
        )],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                bringup_share, "config", "follower.example.yaml"
            ]),
            description="関節名、可動域、速度上限を読むフォロワー設定",
        ),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "start_keyboard",
            default_value="true",
            description="launch内でキーボード入力ノードも起動する",
        ),
        DeclareLaunchArgument(
            "auto_start_servo",
            default_value="true",
            description="MoveIt Servoの入力形式を自動的にTwistへ切り替える",
        ),
        DeclareLaunchArgument(
            "simulator_config_file",
            default_value=PathJoinSubstitution([
                bringup_share, "config", "simulator.yaml"
            ]),
            description="初期姿勢、更新周期などを記載したROSパラメータYAML",
        ),
        DeclareLaunchArgument(
            "simulator_speed_scale",
            default_value="1.0",
            description="設定ファイルの速度上限に掛けるシミュレーション倍率",
        ),
        follower,
        move_group,
        servo,
        keyboard,
        visualizer,
        rviz,
        start_servo,
    ])
