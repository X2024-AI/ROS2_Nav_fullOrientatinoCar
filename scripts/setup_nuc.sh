#!/usr/bin/env bash
# One-time provisioning of the Intel NUC (Ubuntu 22.04, ROS 2 Humble assumed installed).
#
#   bash scripts/setup_nuc.sh                      # everything
#   bash scripts/setup_nuc.sh --no-apt             # skip apt (already done)
#   bash scripts/setup_nuc.sh --net-iface eno1     # also configure the Mid-360 link
#   bash scripts/setup_nuc.sh --no-build           # do not build at the end
#
# Idempotent: safe to re-run. Steps that need root call sudo individually.
set -eo pipefail   # (no -u: the ROS setup scripts use unbound variables)

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEPS="${OMNICAR_DEPS:-$HOME/omnicar_deps}"
NET_IFACE=""
DO_APT=1
DO_BUILD=1
while [ $# -gt 0 ]; do
    case "$1" in
        --no-apt) DO_APT=0 ;;
        --no-build) DO_BUILD=0 ;;
        --net-iface) NET_IFACE="${2:-}"; shift ;;
        --net-iface=*) NET_IFACE="${1#--net-iface=}" ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
    shift
done

step() { printf '\n==> %s\n' "$*"; }

if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "ROS 2 Humble is not installed in /opt/ros/humble. Install it first (docs/nuc_setup.md)." >&2
    exit 2
fi

if [ "$DO_APT" = "1" ]; then
    step "[1/7] apt packages"
    sudo apt-get update
    sudo apt-get install -y \
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
        ros-humble-pointcloud-to-laserscan ros-humble-teleop-twist-keyboard \
        ros-humble-twist-mux ros-humble-rviz2 ros-humble-pcl-ros ros-humble-pcl-conversions \
        python3-serial python3-numpy python3-yaml git cmake build-essential
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

livox_driver_prefix() { ros2 pkg prefix livox_ros_driver2 2>/dev/null; }

step "[2/7] Livox-SDK2 + [3/7] livox_ros_driver2"
LIVOX_WS="$DEPS/ws_livox"
if [ -n "$(livox_driver_prefix)" ]; then
    # Already available on this machine (an existing workspace sourced from ~/.bashrc).
    echo "livox_ros_driver2 is already available: $(livox_driver_prefix)"
    echo "-> nothing to build, the existing installation is used."
    LIVOX_WS=""
else
    if ! ls /usr/local/lib/liblivox_sdk_shared.so /usr/local/lib/liblivox_lidar_sdk_shared.so >/dev/null 2>&1; then
        echo "-- Livox-SDK2 is missing (no liblivox_sdk_shared.so / liblivox_lidar_sdk_shared.so in /usr/local/lib)"
        mkdir -p "$DEPS"
        if [ ! -d "$DEPS/Livox-SDK2" ]; then
            git clone https://github.com/Livox-SDK/Livox-SDK2.git "$DEPS/Livox-SDK2"
        fi
        cmake -S "$DEPS/Livox-SDK2" -B "$DEPS/Livox-SDK2/build" -DCMAKE_BUILD_TYPE=Release
        cmake --build "$DEPS/Livox-SDK2/build" -j"$(nproc)"
        sudo cmake --install "$DEPS/Livox-SDK2/build"
        sudo ldconfig
    else
        echo "-- Livox-SDK2 shared library already installed"
    fi
    if [ ! -f "$LIVOX_WS/install/setup.bash" ]; then
        mkdir -p "$LIVOX_WS/src"
        if [ ! -d "$LIVOX_WS/src/livox_ros_driver2" ]; then
            git clone https://github.com/Livox-SDK/livox_ros_driver2.git "$LIVOX_WS/src/livox_ros_driver2"
        fi
        (cd "$LIVOX_WS/src/livox_ros_driver2" && ./build.sh humble)
    else
        echo "-- livox_ros_driver2 already built in $LIVOX_WS"
    fi
fi

step "[4/7] serial port permissions and udev rule (/dev/omnicar)"
sudo usermod -aG dialout "$USER" 2>/dev/null || true
sudo cp "$PROJECT/udev/99-omnicar.rules" /etc/udev/rules.d/99-omnicar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty 2>/dev/null || true
if systemctl is-enabled --quiet ModemManager 2>/dev/null; then
    sudo systemctl disable --now ModemManager || true
fi

step "[5/7] network for the Mid-360"
if ip -4 -o addr show | grep -q " 192\.168\.1\.50/"; then
    echo "already configured: an interface has 192.168.1.50/24 ($(ip -4 -o addr show | grep ' 192\.168\.1\.50/' | awk '{print $2}' | tr '\n' ' ')). Nothing to do."
elif [ -n "$NET_IFACE" ]; then
    sudo nmcli connection delete omnicar-lidar 2>/dev/null || true
    sudo nmcli connection add type ethernet ifname "$NET_IFACE" con-name omnicar-lidar ipv4.method manual \
        ipv4.addresses 192.168.1.50/24 ipv4.never-default yes ipv6.method disabled connection.autoconnect yes
    sudo nmcli connection up omnicar-lidar || true
    echo "static 192.168.1.50/24 on $NET_IFACE (the lidar must be 192.168.1.100, see config/livox/MID360_config.json)"
else
    echo "skipped (run with --net-iface <name>, e.g. eno1; find it with 'ip link')"
fi

step "[6/7] environment file"
ENV_FILE="$HOME/.omnicar_env.sh"
{
    echo "# source this file (or add it to ~/.bashrc) to work with the omnicar:"
    echo "source /opt/ros/humble/setup.bash"
    [ -n "$LIVOX_WS" ] && echo "source $LIVOX_WS/install/setup.bash"
    echo "source $PROJECT/ros2_ws/install/setup.bash"
    echo 'export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib'
    echo 'export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}'
    echo 'export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}'
} > "$ENV_FILE"
grep -q "omnicar_env.sh" "$HOME/.bashrc" 2>/dev/null || echo "[ -f $ENV_FILE ] && source $ENV_FILE" >> "$HOME/.bashrc"
echo "wrote $ENV_FILE (ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1 unless already set)"

step "[7/7] build the ROS 2 workspace in place"
if [ "$DO_BUILD" = "1" ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    [ -n "$LIVOX_WS" ] && source "$LIVOX_WS/install/setup.bash"
    (cd "$PROJECT/ros2_ws" && colcon build --symlink-install)
else
    echo "skipped"
fi

cat <<EOF

Done. Next (see docs/bringup.md):
    source ~/.omnicar_env.sh
    ls -l /dev/omnicar                       # base controller connected and enumerated
    ros2 run omnicar_bringup save_map --help # sanity: packages found
    ros2 launch omnicar_bringup teleop.launch.py
EOF
