#!/bin/bash
# Window 1 for the self-driving demo: Gazebo with rooms + pose bridge. Then run avoid.py in window 2.
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
ros2 launch ./sim_avoid.launch.py
