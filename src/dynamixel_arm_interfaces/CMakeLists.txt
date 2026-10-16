cmake_minimum_required(VERSION 3.8)
project(dynamixel_arm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmStatus.msg"
  "srv/SetControlMode.srv"
  "srv/AcquireControl.srv"
  "srv/ReleaseControl.srv"
  "srv/Stop.srv"
  "srv/Recover.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

