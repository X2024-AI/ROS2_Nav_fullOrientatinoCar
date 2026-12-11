#!/usr/bin/env bash
# Build (and optionally test) the ROS 2 packages of this project (ROS 2 Humble).
#
#   bash scripts/build.sh                 # build + unit tests + parameter check
#   bash scripts/build.sh --no-tests      # build only
#   bash scripts/build.sh --full          # ... plus fake-MCU end-to-end test and the
#                                         # full-stack launch check (mapping -> nav, ~4 min)
#   OMNICAR_WS=/some/dir bash scripts/build.sh
#   extra options are passed to colcon, e.g.  bash scripts/build.sh --packages-select omnicar_base
#
# Why a separate workspace: this project may live on an NTFS volume, which
# cannot hold the colcon build tree (no symlinks / POSIX modes). The packages
# are then symlinked into OMNICAR_WS (default: ~/data/Codes/Ros2/omnicar_ws when
# that directory exists, otherwise ~/omnicar_ws) and built there. On a Linux
# file system (e.g. the NUC) you can also build in place:
#   cd <project>/ros2_ws && colcon build --symlink-install
set -eo pipefail   # (no -u: the ROS setup scripts use unbound variables)

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$PROJECT/ros2_ws/src"
DEFAULT_WS="$HOME/data/Codes/Ros2/omnicar_ws"
[ -d "$HOME/data/Codes/Ros2" ] || DEFAULT_WS="$HOME/omnicar_ws"
WS="${OMNICAR_WS:-$DEFAULT_WS}"
RUN_TESTS=1
RUN_FULL=0
COLCON_ARGS=()
for arg in "$@"; do
    case "$arg" in
        --no-tests) RUN_TESTS=0 ;;
        --full) RUN_TESTS=1; RUN_FULL=1 ;;
        *) COLCON_ARGS+=("$arg") ;;
    esac
done

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [ -e "$PROJECT/ros2_ws/build" ] && [ -f "$PROJECT/ros2_ws/build/omnicar_base/colcon_build.rc" ]; then
    WS="$PROJECT/ros2_ws"          # already built in place before
elif [ ! -e "$WS/src" ] || [ -z "$(ls -A "$WS/src" 2>/dev/null)" ]; then
    mkdir -p "$WS/src"
    for pkg in "$SRC"/*/; do
        name="$(basename "$pkg")"
        if [ ! -e "$WS/src/$name" ]; then
            ln -s "$(readlink -f "$pkg")" "$WS/src/$name"
            echo "linked $WS/src/$name -> $(readlink -f "$pkg")"
        fi
    done
fi

cd "$WS"
echo "==> colcon build --symlink-install ${COLCON_ARGS[*]:-}   (workspace: $WS)"
colcon build --symlink-install "${COLCON_ARGS[@]}"

if [ "$RUN_TESTS" = "1" ] && [ ${#COLCON_ARGS[@]} -eq 0 ]; then
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
    echo "==> firmware protocol test (host gcc)"
    make -s -C "$PROJECT/firmware/omnicar_f4/tests/host" run
    echo "==> nav2 parameter names vs installed binaries"
    python3 "$PROJECT/scripts/check_nav2_params.py" "$SRC/omnicar_bringup/config/nav2_params.yaml"
    echo "==> unit tests (pytest)"
    # With --symlink-install colcon's test step does not see the test/ folder
    # (only the python package is linked into build/), so pytest is run
    # directly on the sources. PYTHONDONTWRITEBYTECODE keeps the tree clean.
    PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$SRC/omnicar_base" \
        python3 -m pytest -q -p no:cacheprovider "$SRC/omnicar_base/test"
fi
if [ "$RUN_FULL" = "1" ] && [ ${#COLCON_ARGS[@]} -eq 0 ]; then
    if [ -x "$HOME/.cache/arm-none-eabi-ubuntu/usr/bin/arm-none-eabi-gcc" ] || command -v arm-none-eabi-gcc >/dev/null 2>&1; then
        echo "==> firmware ARM build (gcc check build)"
        make -s -C "$PROJECT/firmware/omnicar_f4/gcc" -j"$(nproc)" 2>&1 | grep -E "error|warning: |FLASH:|RAM:" | head -20
        make -s -C "$PROJECT/firmware/omnicar_f4/gcc" size 2>&1 | tail -1
        rm -rf "$PROJECT/firmware/omnicar_f4/gcc/build"
    else
        echo "==> firmware ARM build skipped (no arm-none-eabi-gcc; see firmware/omnicar_f4/README.md)"
    fi
    echo "==> fake MCU end-to-end test"
    bash "$PROJECT/scripts/run_e2e_test.sh" | tail -4
    echo "==> full-stack launch check (mapping + navigation)"
    bash "$PROJECT/scripts/run_launch_check.sh" | tail -6
fi
echo
echo "done. use:  source $WS/install/setup.bash"
