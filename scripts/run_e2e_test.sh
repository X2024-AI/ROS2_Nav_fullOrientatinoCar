#!/usr/bin/env bash
# End-to-end test of the base driver without the car:
#   fake_mcu (pty) <-> serial_bridge <-> base_controller + static lidar TF
# started through the real launch file on an isolated ROS domain (77).
#
#   bash scripts/run_e2e_test.sh            # ~25 s
#   bash scripts/run_e2e_test.sh --soak 120 # with a 2 minute idle-link soak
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

# Isolate the test from anything else running on this machine.
# A fresh domain per run keeps leftovers of an interrupted run from interfering.
export ROS_DOMAIN_ID="${OMNICAR_TEST_DOMAIN:-$((60 + RANDOM % 40))}"
export ROS_LOCALHOST_ONLY=1
export PYTHONDONTWRITEBYTECODE=1

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=1 workspace=$WS"
python3 -u "$PROJECT/scripts/e2e_test.py" "$@"
