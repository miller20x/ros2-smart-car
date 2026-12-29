#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
if [ -f "${WS_DIR}/install/setup.bash" ]; then
  source "${WS_DIR}/install/setup.bash"
fi
echo "Starting TD3 testing (make sure rl_testing.launch.py is running in another terminal)..."
ros2 run rl_navigation_pkg test_td3.py "$@"
