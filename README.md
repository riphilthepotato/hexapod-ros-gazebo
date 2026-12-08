# Hexapod in ROS 2 Jazzy + Gazebo Harmonic

See HANDOFF.md for the full story. Quick start (inside WSL Ubuntu 24.04):

Window 1:   cd ~/hexapod_sim && ./start_sim.sh        (Gazebo opens; keep it running)
Window 2:   cd ~/hexapod_sim && ./start_keys.sh       (keyboard control)

Keys: W/S forward/back, A/D sidestep left/right, SPACE on/off, +/- speed, Q quit.
Demo walk without keyboard: python3 walk.py   (walk.py stand = just stand)
