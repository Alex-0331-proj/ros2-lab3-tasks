#!/usr/bin/env bash
# Execute in a separate terminal after installing ros2_control_demos and starting:
# ros2 launch ros2_control_demo_example_1 rrbot.launch.py gui:=false
set -e
ros2 control list_controllers
ros2 control list_hardware_interfaces
# The demo typically starts forward_position_controller as active.
ros2 control set_controller_state forward_position_controller inactive
ros2 control set_controller_state joint_trajectory_position_controller active
ros2 control list_controllers
ros2 control set_controller_state joint_trajectory_position_controller inactive
ros2 control set_controller_state forward_position_controller active
ros2 control list_controllers
