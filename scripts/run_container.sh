#!/usr/bin/env bash
set -euo pipefail

# --network host: VRPN (UDP) and ROS's multicast/multi-port setup don't
#   survive Docker's bridge network, so host networking is required.
# --privileged: demo-phase shortcut for serial device permissions (spec 3.3).
#   Tighten to `--group-add dialout` + explicit --device flags once this is
#   confirmed working in the field.
#
# Telemetry devices are passed through via the fixed udev symlinks installed
# by scripts/udev/99-swarm-telemetry.rules (see README) rather than raw
# /dev/ttyUSBx, since those can swap between MAV1/MAV2 on reconnect/reboot.
# This dev machine has no follower telemetry attached yet, so these will
# fail to pass through here until the udev rule is installed and the radios
# are plugged in on the field laptop.
DEVICE_ARGS="--device=/dev/mav1_telem --device=/dev/mav2_telem"

docker run -it --rm \
    --network host \
    --privileged \
    ${DEVICE_ARGS} \
    --name swarm_demo \
    swarm_demo:noetic
