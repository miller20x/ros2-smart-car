#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
if [ -f "${WS_DIR}/install/setup.bash" ]; then
  source "${WS_DIR}/install/setup.bash"
fi
echo "Starting TD3 training (make sure rl_training.launch.py is running in another terminal)..."
ros2 run rl_navigation_pkg train_td3.py "$@"
