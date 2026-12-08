#!/bin/bash
# Window 1: starts Gazebo + the robot.  Keep this window open.
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
ros2 launch ./sim.launch.py
