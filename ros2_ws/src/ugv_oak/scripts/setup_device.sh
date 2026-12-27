#!/usr/bin/env bash
# Run on the Jetson with sudo. Restrict access to the USB VPU and plugdev.
set -euo pipefail
if (( EUID != 0 )); then
    echo "Run with sudo bash $0" >&2
    exit 1
fi
getent group plugdev >/dev/null
echo 'SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="03e7", GROUP="plugdev", MODE="0660"' > /etc/udev/rules.d/80-ugv-oak.rules
udevadm control --reload-rules
udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=03e7
udevadm settle
# Refresh the ROS index independently if the Jetson has stale Packages files.
ros_list=/etc/apt/sources.list.d/ros-fish.list
opts=()
if [[ -f "$ros_list" ]]; then
    lists=$(mktemp -d /var/tmp/ugv-oak-apt.XXXXXXXX)
    trap 'rm -rf -- "$lists"' EXIT
    chmod 755 "$lists"
    opts=(-o "Dir::State::lists=$lists" -o "Dir::Etc::sourcelist=$ros_list" -o Dir::Etc::sourceparts=-)
fi
apt-get "${opts[@]}" update
apt-get "${opts[@]}" install --no-install-recommends --no-remove ros-humble-depthai-ros-driver
