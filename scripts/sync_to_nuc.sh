#!/usr/bin/env bash
# Copy this project to the NUC over SSH (rsync) and optionally build it there.
#
#   NUC_HOST=robot@192.168.1.20 bash scripts/sync_to_nuc.sh            # copy only
#   DEST=qx_ws NUC_HOST=user@host bash scripts/sync_to_nuc.sh          # into ~/qx_ws instead of ~/SchoolRobotCompePrac2
#   NUC_HOST=robot@192.168.1.20 bash scripts/sync_to_nuc.sh --build    # + colcon build
#   NUC_HOST=... bash scripts/sync_to_nuc.sh --dry-run
#
# The destination is ~/SchoolRobotCompePrac2 on the NUC (override with DEST).
set -eo pipefail   # (no -u: consistent with the other scripts)

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="${DEST:-SchoolRobotCompePrac2}"
DO_BUILD=0
DRY=""
for arg in "$@"; do
    case "$arg" in
        --build) DO_BUILD=1 ;;
        --dry-run) DRY="--dry-run" ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done
if [ -z "$NUC_HOST" ]; then
    echo "set NUC_HOST, e.g.:  NUC_HOST=robot@192.168.1.20 bash scripts/sync_to_nuc.sh" >&2
    exit 2
fi
# NUC_SSH_OPTS: extra ssh options, e.g. when the remote is reached by IP but its host key
# is stored under a name:  NUC_SSH_OPTS="-o HostKeyAlias=columbina.local"
SSH_CMD="ssh $NUC_SSH_OPTS"

echo "==> rsync $PROJECT/ -> $NUC_HOST:~/$DEST/"
rsync -az --delete --info=stats1 $DRY -e "$SSH_CMD" \
    --exclude='/firmware/omnicar_f4/gcc/build/' \
    --exclude='/firmware/omnicar_f4/tests/host/test_protocol' \
    --exclude='/ros2_ws/build/' --exclude='/ros2_ws/install/' --exclude='/ros2_ws/log/' \
    --exclude='__pycache__/' --exclude='.pytest_cache/' --exclude='*.egg-info/' \
    --exclude='.git/' \
    "$PROJECT/" "$NUC_HOST:~/$DEST/"

if [ "$DO_BUILD" = "1" ] && [ -z "$DRY" ]; then
    echo "==> building on the NUC"
    $SSH_CMD "$NUC_HOST" "source /opt/ros/humble/setup.bash && cd ~/$DEST/ros2_ws && colcon build --symlink-install && echo BUILD_OK"
fi
echo "done."
