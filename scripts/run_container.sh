#!/usr/bin/env bash
set -euo pipefail

# Distributed architecture: this script now only runs the GROUND STATION
# (roscore + vrpn_client_ros + leader_pose keyboard panel). Each follower's
# onboard computer (Jetson, native install, no Docker — see
# scripts/setup_onboard_native.sh) talks to its own FCU directly and never
# needs this container, so no --device passthrough is needed here at all:
# the ground station doesn't connect to any FCU anymore.
#
# --network host: VRPN (UDP) and ROS's multicast/multi-port setup don't
#   survive Docker's bridge network, so host networking is required.
# --privileged: demo-phase shortcut, kept for now even though this container
#   no longer passes through any serial device — revisit whether it's still
#   needed once this is confirmed working in the field without it.
#
# formation_cbf.launch (single-computer/SITL path, see its header comment)
# still needs both telemetry devices passed through when used for bench
# testing without the distributed onboard computers; if you're running that
# path, pass your own --device flags manually instead of via this script.

docker run -it --rm \
    --network host \
    --privileged \
    --name swarm_demo \
    swarm_demo:noetic
