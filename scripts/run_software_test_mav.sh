#!/usr/bin/env bash
set -euo pipefail

# Software-only (no hardware) test role: a FOLLOWER onboard computer. Runs
# on any ordinary machine -- no Jetson, no real FCU needed. Starts
# mav_onboard_test.launch (real topic_tool/formation/velocity_cbf_generator,
# fake mavros via test_fake_mavros.py instead of real mavros/px4.launch).
#
# Usage (run once per follower, with its own uav_id/mav_name):
#   ./run_software_test_mav.sh uav_id:=1 mav_name:=MAV1
#   ./run_software_test_mav.sh uav_id:=2 mav_name:=MAV2
#
# Before running, confirm on this machine (same as the real deployment):
#   echo $ROS_MASTER_URI   # must point at the ground-station-role machine
#   echo $ROS_IP           # must be this machine's own address
#
# Switching this test path to the real deployment is just running
# mav_onboard.launch (via scripts/start_mav_tmux.sh) instead of this script
# -- the control-logic node chain underneath never changes.

SESSION="swarm_sw_test_mav"

tmux kill-session -t "$SESSION" 2>/dev/null || true

tmux new-session -d -s "$SESSION" -n test \
    "roslaunch flight_control mav_onboard_test.launch $*; exec bash"

tmux attach -t "$SESSION"
