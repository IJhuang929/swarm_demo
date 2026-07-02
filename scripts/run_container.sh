#!/usr/bin/env bash
set -euo pipefail

# --network host: VRPN (UDP) and ROS's multicast/multi-port setup don't
#   survive Docker's bridge network, so host networking is required.
# --privileged: demo-phase shortcut for serial device permissions (spec 3.3).
#   Tighten to `--group-add dialout` + explicit --device flags once the
#   telemetry devices' udev-fixed paths are known.
#
# This dev machine has no follower telemetry attached yet, so the
# --device flags below are commented out. Uncomment and adjust once
# /dev/ttyUSB0 (MAV1) and /dev/ttyUSB1 (MAV2) — or their udev-fixed
# equivalents — are confirmed on the field laptop.

# Uncomment and pass these once telemetry devices are attached:
#   DEVICE_ARGS="--device=/dev/ttyUSB0 --device=/dev/ttyUSB1"
DEVICE_ARGS=""

docker run -it --rm \
    --network host \
    --privileged \
    ${DEVICE_ARGS} \
    --name swarm_demo \
    swarm_demo:noetic
