#!/usr/bin/env bash
cd ~/excavator_simulator_mujoco
source /opt/ros/jazzy/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
sudo pkill -9 -f "joy_teleop|operator_studio" 2>/dev/null
sudo -E env "PATH=$PATH" "PYTHONPATH=$PYTHONPATH" "LD_LIBRARY_PATH=$LD_LIBRARY_PATH" "AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH" "FASTDDS_BUILTIN_TRANSPORTS=UDPv4" python3 joy_teleop.py &
python3 operator_studio.py
