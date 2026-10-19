"""校正済みread_only設定でリーダーまたはフォロワーを直接教示する。"""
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
        DeclareLaunchArgument("config_file"),
        DeclareLaunchArgument("namespace", default_value="leader"),
        Node(package="dynamixel_arm_driver", executable="motor_io_node",
             namespace=LaunchConfiguration("namespace"), output="screen",
             parameters=[{"config_file": LaunchConfiguration("config_file"),
                          "require_read_only": True, "state_topic": "joint_states"}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=LaunchConfiguration("namespace"), parameters=[{"robot_description":description}]),
    ])
