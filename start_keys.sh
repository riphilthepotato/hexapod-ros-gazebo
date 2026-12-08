#!/bin/bash
# Window 2: keyboard control.  Start start_sim.sh first.
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
python3 teleop.py
