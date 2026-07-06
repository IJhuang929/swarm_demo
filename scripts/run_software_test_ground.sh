#!/usr/bin/env bash
set -euo pipefail

# Software-only (no hardware) test role: GROUND STATION. Runs on any
# ordinary machine -- no Jetson, no real FCU, no Motive needed. Starts
# ground_station_test.launch (fake LEADER/MAV1/MAV2 pose publishers instead
# of real vrpn_client_ros) + leader_pose (real, interactive keyboard panel,
# same as the real deployment) + formation_menu.sh.
#
# For scripted (non-interactive) staleness/failsafe/resume testing, use
# `rosrun flight_control test_fake_uav_control_pub.py start|kill|resume|land`
# from another terminal instead of pressing keys in the leader_pose pane.
#
# Pair with run_software_test_mav.sh running on one or more other machines
# (same ROS_MASTER_URI) for uav_id:=1/2 mav_name:=MAV1/MAV2 respectively.

SESSION="swarm_sw_test_ground"
FORMATION_MENU="$(rospack find flight_control)/scripts/formation_menu.sh"

tmux kill-session -t "$SESSION" 2>/dev/null || true

tmux new-session -d -s "$SESSION" -n test \
    "roslaunch flight_control ground_station_test.launch $*; exec bash"

tmux split-window -t "$SESSION:test" -h \
    "until rostopic list >/dev/null 2>&1; do sleep 1; done; rosrun flight_control leader_pose; exec bash"

tmux split-window -t "$SESSION:test" -v \
    "bash $FORMATION_MENU; exec bash"

tmux select-layout -t "$SESSION:test" tiled
tmux attach -t "$SESSION"
