#!/usr/bin/env bash
set -e

git tag -a v1.0-phase1 -m "Clean Phase 1 kinematic excavator baseline" 2>/dev/null || true
git checkout -b phase2-ros2 v1.0-phase1 2>/dev/null || git checkout phase2-ros2
echo "Active Git branch: $(git branch --show-current)"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  python3 -c "import rclpy, mujoco; print('ROS 2 Jazzy + MuJoCo OK:', mujoco.__version__)"
else
  echo "ROS 2 Jazzy not found at /opt/ros/jazzy. Installed distros:"
  ls -la /opt/ros/ 2>/dev/null || echo "None"
fi
