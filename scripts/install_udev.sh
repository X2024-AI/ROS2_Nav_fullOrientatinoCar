#!/usr/bin/env bash
# Install the udev rule that names the base controller /dev/omnicar (needs sudo).
#   bash scripts/install_udev.sh
set -eo pipefail   # (no -u: consistent with the other scripts)

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RULE="$PROJECT/udev/99-omnicar.rules"

sudo cp "$RULE" /etc/udev/rules.d/99-omnicar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
sudo usermod -aG dialout "$USER" 2>/dev/null || true

echo "rule installed. Re-plug the USB cable (or log out/in for the dialout group), then check:"
echo "  ls -l /dev/omnicar && udevadm info /dev/omnicar | grep -E 'ID_MM_DEVICE_IGNORE|ID_SERIAL_SHORT'"
