#!/usr/bin/env bash
# Helper to run the headless profiler with the Isaac Sim env configured.
# Usage: AUSPEX_PROFILE_SCENARIO=full ./run_profile.sh
set -euo pipefail

source /home/qnc/Desktop/pip_isaacsim/env_isaacsim/bin/activate
export ISAAC_SIM_PATH="$HOME/Desktop/pip_isaacsim/env_isaacsim/lib/python3.11/site-packages/isaacsim"
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export AMENT_PREFIX_PATH="$ISAAC_SIM_PATH/exts/isaacsim.ros2.bridge/humble"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$ISAAC_SIM_PATH/exts/isaacsim.ros2.bridge/humble/lib"

cd "$(dirname "$0")/.."
exec python profiler/auspex_headless_profile.py
