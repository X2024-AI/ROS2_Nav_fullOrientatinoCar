#!/usr/bin/env bash
# Reset the SLAM mapping run: optionally save the map currently in memory, stop
# the mapping stack, and start a fresh one (odometry back to 0, empty
# slam_toolbox map).  The SLAM map lives only in slam_toolbox's RAM; nothing on
# disk is touched except an optional saved map.
#
#   bash scripts/reset_mapping.sh              # reset only
#   SAVE_MAP=1 bash scripts/reset_mapping.sh   # save current map to maps/map_<time>.* first
#
# Keyboard teleop and the RViz windows are separate processes: they are NOT
# restarted.  The new twist_mux subscribes to /cmd_vel_teleop again, so the
# running teleop keeps working after the reset.
set -eo pipefail

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="${PORT:-/dev/ttyACM0}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-66}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=1

# Environment: ROS 2 Humble + Mid-360 driver workspace + this project + the
# user-space twist_mux copy (~/.cache/ros_extra) used on this NUC.
source /opt/ros/humble/setup.bash
source "$HOME/mid360_ws/install/setup.bash"
source "$PROJECT/ros2_ws/install/setup.bash"
if [ -d "$HOME/.cache/ros_extra/opt/ros/humble" ]; then
  export AMENT_PREFIX_PATH="$HOME/.cache/ros_extra/opt/ros/humble${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export LD_LIBRARY_PATH="/opt/ros/humble/lib:$HOME/.cache/ros_extra/opt/ros/humble/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

# 1) optionally save the map that is currently in memory
if [ "${SAVE_MAP:-0}" = "1" ]; then
  mkdir -p "$PROJECT/maps"
  NAME="$PROJECT/maps/map_$(date +%Y%m%d_%H%M%S)"
  echo "==> saving current map to ${NAME}.{pgm,yaml}"
  ros2 run omnicar_bringup save_map -o "$NAME" || echo "   (save_map failed - continuing)"
fi

# 2) stop the running mapping stack (SIGINT lets ros2 launch stop its children)
PATTERN="ros2 launch omnicar_bringup mapping.launch.py"
if pgrep -f "$PATTERN" >/dev/null; then
  echo "==> stopping the mapping stack"
  pkill -INT -f "$PATTERN" || true
  for _ in $(seq 1 16); do
    sleep 0.5
    pgrep -f "$PATTERN" >/dev/null || break
  done
  if pgrep -f "$PATTERN" >/dev/null; then
    echo "   (no exit on SIGINT; sending SIGKILL)"
    pkill -KILL -f "$PATTERN" || true
    sleep 1
  fi
fi
sleep 1

# 3) start a fresh mapping stack
echo "==> starting a fresh mapping stack (odom reset, new map)"
LOG=/tmp/slam_mapping.log
: > "$LOG"
setsid ros2 launch omnicar_bringup mapping.launch.py \
  use_serial:=true use_lidar:=true port:="$PORT" imu_topic:=/livox/imu \
  teleop:=false rviz:=false holonomic:=true > "$LOG" 2>&1 < /dev/null &

# wait until the link, lidar and slam_toolbox report up (usually ~5-10 s)
for _ in $(seq 1 40); do
  sleep 0.5
  if grep -q "connected to" "$LOG" && grep -q "Init lds lidar success" "$LOG" \
     && grep -q "Registering sensor" "$LOG"; then
    break
  fi
done

if grep -q "connected to" "$LOG" && grep -q "Registering sensor" "$LOG"; then
  echo "ready: fresh map + odom reset (teleop and RViz untouched)."
else
  echo "warning: stack started but was not ready after 20 s - check $LOG"
fi
echo "log: $LOG"
