"""直接教示。自重補償は明示指定時のみ使用する。"""
from dynamixel_arm_driver.position_recorder import default_position_csv_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    description = ParameterValue(Command(["xacro ", PathJoinSubstitution([
        FindPackageShare("dynamixel_arm_description"), "urdf", "arm.urdf.xacro"]),
        " use_ros2_control:=false"]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("gripper_mode", default_value="manual", description="補償OFF時 manual:全軸トルクOFF / keyboard:グリッパのみON"),
        DeclareLaunchArgument("gravity_compensation", default_value="false", description="自重補償を起動時にON"),
        DeclareLaunchArgument("gravity_config_file", default_value="", description="校正済みURDFと補償電流設定のYAML"),
        DeclareLaunchArgument("record_positions", default_value="false"),
        DeclareLaunchArgument("plot_positions", default_value="true"),
        DeclareLaunchArgument("position_csv_directory", default_value=default_position_csv_directory()),
        DeclareLaunchArgument("log_raw_states", default_value="false",
                              description="受信したPresent Positionの生値を標準出力へ表示する"),
        DeclareLaunchArgument("update_rate_hz", default_value="50.0",
                              description="状態取得・教示制御の周期[Hz]。自重補償時は20Hz以上"),
        DeclareLaunchArgument("config_file"),
        DeclareLaunchArgument("namespace", default_value="leader"),
        Node(package="dynamixel_arm_driver", executable="motor_io_node",
             namespace=LaunchConfiguration("namespace"), output="screen",
             parameters=[{"config_file": LaunchConfiguration("config_file"),
                          "robot_description": description,
                          "update_rate_hz": ParameterValue(LaunchConfiguration("update_rate_hz"), value_type=float),
                          "gravity_compensation": ParameterValue(LaunchConfiguration("gravity_compensation"), value_type=bool),
                          "gravity_config_file": LaunchConfiguration("gravity_config_file"),
                          "log_raw_states": ParameterValue(LaunchConfiguration("log_raw_states"), value_type=bool),
                          "record_positions": ParameterValue(LaunchConfiguration("record_positions"), value_type=bool),
                          "plot_positions": ParameterValue(LaunchConfiguration("plot_positions"), value_type=bool),
                          "position_csv_directory": ParameterValue(LaunchConfiguration("position_csv_directory"), value_type=str),
                          "teaching_mode": LaunchConfiguration("gripper_mode"), "state_topic": "joint_states"}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=LaunchConfiguration("namespace"), parameters=[{"robot_description":description}]),
    ])
