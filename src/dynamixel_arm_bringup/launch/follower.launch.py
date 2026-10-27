"""フォロワー実機または簡易シミュレータと制御系をまとめて起動する。"""

from dynamixel_arm_driver.position_recorder import default_position_csv_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config_file = LaunchConfiguration("config_file")
    use_fake = LaunchConfiguration("use_fake_transport")
    use_simulator = LaunchConfiguration("use_simulator")
    simulator_config_file = LaunchConfiguration("simulator_config_file")
    simulator_speed_scale = LaunchConfiguration("simulator_speed_scale")
    initial_mode = LaunchConfiguration("initial_mode")
    use_rviz = LaunchConfiguration("use_rviz")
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

    preview_description = ParameterValue(
        Command(["xacro ", description_file,
                 " use_ros2_control:=false visual_color:='0.2 0.6 1.0 0.45'"]),
        value_type=str,
    )

    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="preview_robot_state_publisher", namespace="follower/preview",
             parameters=[{"robot_description": preview_description, "frame_prefix": "preview/"}],
             remappings=[("joint_states", "/follower/preview/joint_states")]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="preview_base_transform",
             arguments=["--frame-id", "base_link", "--child-frame-id", "preview/base_link"]),
        Node(package="dynamixel_arm_control", executable="trajectory_server", namespace="follower",
             output="screen", parameters=[{"config_file": config_file,
                 "use_simulator": ParameterValue(use_simulator, value_type=bool)}]),
        Node(package="dynamixel_arm_tools", executable="trajectory_visualizer", namespace="follower",
             parameters=[robot_description]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution([
             FindPackageShare("dynamixel_arm_description"), "rviz", "follower.rviz"])],
             condition=IfCondition(use_rviz), output="screen"),
        Node(
            package="dynamixel_arm_driver",
            executable="motor_io_node",
            namespace="follower",
            output="screen",
            parameters=[robot_description, {
                "config_file": config_file,
                "use_fake_transport": ParameterValue(use_fake, value_type=bool),
                "log_raw_states": ParameterValue(LaunchConfiguration("log_raw_states"), value_type=bool),
                "record_positions": ParameterValue(LaunchConfiguration("record_positions"), value_type=bool),
                "plot_positions": ParameterValue(LaunchConfiguration("plot_positions"), value_type=bool),
                "position_csv_directory": ParameterValue(LaunchConfiguration("position_csv_directory"), value_type=str),
                "log_raw_commands": ParameterValue(LaunchConfiguration("log_raw_commands"), value_type=bool),
            }],
            condition=UnlessCondition(use_simulator),
        ),
        Node(
            package="dynamixel_arm_driver",
            executable="joint_command_simulator",
            namespace="follower",
            output="screen",
            parameters=[
                simulator_config_file,
                {
                    "config_file": config_file,
                    "speed_scale": ParameterValue(simulator_speed_scale, value_type=float),
                },
            ],
            condition=IfCondition(use_simulator),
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
            # JazzyではURDFをrobot_state_publisherのrobot_descriptionトピックから受信する。
            parameters=[controller_file],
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
            arguments=["joint_state_broadcaster", "--controller-manager", "/follower/controller_manager",
                       "--param-file", controller_file],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["arm_controller", "--controller-manager", "/follower/controller_manager",
                       "--param-file", controller_file],
        ),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("record_positions", default_value="false"),
        DeclareLaunchArgument("plot_positions", default_value="true"),
        DeclareLaunchArgument("position_csv_directory", default_value=default_position_csv_directory()),
        DeclareLaunchArgument("log_raw_states", default_value="false",
                              description="受信したPresent Positionの生値を標準出力へ表示する"),
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("dynamixel_arm_bringup"), "config", "follower.example.yaml"
            ]),
            description="校正済みフォロワー設定ファイル",
        ),
        DeclareLaunchArgument("use_fake_transport", default_value="false"),
        DeclareLaunchArgument("log_raw_commands", default_value="false",
                              description="送信したGoal Positionの生値を標準出力へ表示する"),
        DeclareLaunchArgument(
            "use_simulator",
            default_value="false",
            description="Dynamixelへ接続せず簡易関節シミュレータを使用する",
        ),
        DeclareLaunchArgument(
            "simulator_config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("dynamixel_arm_bringup"), "config", "simulator.yaml"
            ]),
            description="簡易シミュレータのROSパラメータ設定",
        ),
        DeclareLaunchArgument(
            "simulator_speed_scale",
            default_value="1.0",
            description="簡易シミュレータの速度倍率",
        ),
        DeclareLaunchArgument("initial_mode", default_value="HOLD"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        *nodes,
    ])
