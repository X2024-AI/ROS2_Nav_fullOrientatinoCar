#!/usr/bin/env bash
# Launch dry-run of mapping.launch.py and navigation.launch.py on a fake MCU
# (no lidar, no RViz, no teleop), asserting the parameters that really landed.
#
#   bash scripts/run_launch_check.sh
#
# Needs a built workspace: bash scripts/build.sh --no-tests
set -eo pipefail   # (no -u: the ROS setup scripts use unbound variables)

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$PROJECT/ros2_ws/install/setup.bash" ]; then
    WS="$PROJECT/ros2_ws"
else
    WS="${OMNICAR_WS:-$HOME/data/Codes/Ros2/omnicar_ws}"
    [ -d "$WS" ] || WS="$HOME/omnicar_ws"
fi
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "workspace $WS is not built: run  bash scripts/build.sh --no-tests" >&2
    exit 2
fi

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

# A fresh domain per run keeps leftovers of an interrupted run from interfering.
export ROS_DOMAIN_ID="${OMNICAR_TEST_DOMAIN:-$((60 + RANDOM % 40))}"
export ROS_LOCALHOST_ONLY=1
export PYTHONDONTWRITEBYTECODE=1

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=1 workspace=$WS"
python3 -u "$PROJECT/scripts/launch_check.py" "$@"
