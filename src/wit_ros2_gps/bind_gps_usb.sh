#!/bin/bash
set -e

RULE_SRC="$(dirname "$0")/gps_usb.rules"
RULE_DST="/etc/udev/rules.d/99-gps-usb.rules"

if [ ! -f "$RULE_SRC" ]; then
  echo "Cannot find gps_usb.rules next to this script."
  exit 1
fi

echo "Installing udev rule to $RULE_DST"
sudo cp "$RULE_SRC" "$RULE_DST"
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "Done. Unplug/replug GPS USB. Then check: ls -l /dev/gps_usb"
