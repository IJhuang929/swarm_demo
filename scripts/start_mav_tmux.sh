#!/usr/bin/env bash
set -euo pipefail

# Distributed architecture: run this NATIVELY (no Docker, see
# scripts/setup_onboard_native.sh) on a FOLLOWER's own onboard computer.
# Starts that follower's mavros + topic_tool + formation +
# velocity_cbf_generator via mav_onboard.launch, connecting over WiFi to the
# ground station's ROS Master + VRPN pose topics, and over a direct wired
# connection to this machine's own FCU.
#
# No tmux multiplexing is strictly needed here (no keyboard-input node runs
# on the onboard computer), but kept for log-visibility consistency with the
# ground station's tmux session when watched over SSH.
#
# Usage (run once per onboard computer, with its own uav_id/mav_name/fcu_url):
#   ./start_mav_tmux.sh uav_id:=1 mav_name:=MAV1 fcu_url:=/dev/ttyTHS1:921600
#   ./start_mav_tmux.sh uav_id:=2 mav_name:=MAV2 fcu_url:=/dev/ttyTHS1:921600
#
# Before running, confirm on this machine:
#   echo $ROS_MASTER_URI   # must point at the ground station, not this machine
#   echo $ROS_IP           # must be this machine's own WiFi IP
# (set by scripts/setup_onboard_native.sh; re-check after any WiFi change,
# see check_consensus.md item 3/4)

SESSION="swarm_mav"

tmux kill-session -t "$SESSION" 2>/dev/null || true

tmux new-session -d -s "$SESSION" -n mav \
    "roslaunch flight_control mav_onboard.launch $*; exec bash"

tmux attach -t "$SESSION"
