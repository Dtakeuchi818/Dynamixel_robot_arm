# Topic Based Ros2 Control

Description: This is a ROS 2 package for integrating the ros2_control with any system that uses topics to command the robot and publish its state.

[![Build and Test](https://github.com/PickNikRobotics/topic_based_ros2_control/actions/workflows/build_and_test.yaml/badge.svg)](https://github.com/PickNikRobotics/topic_based_ros2_control/actions/workflows/build_and_test.yaml)

## Documentation

- [Installation](doc/installation.md)
- [User Guide](doc/user.md)
- [Developers Guide](doc/developer.md)

The optional hardware parameter `joint_commands_reliability` accepts
`best_effort` to publish periodic commands without reliable retransmission.
The default is `reliable`. Command subscribers must request compatible QoS;
use best effort subscribers when selecting `best_effort`.
