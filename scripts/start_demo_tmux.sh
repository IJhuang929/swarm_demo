#!/usr/bin/env bash
set -euo pipefail

# One-shot launcher for the formation demo. Runs *inside* the container
# (copied to ~/catkin_ws/start_demo_tmux.sh at image build time, after
# `bash scripts/run_container.sh`). Splits work across tmux panes because
# leader_pose_node reads the keyboard via getch() and needs to own a TTY --
# it cannot live inside the same process as roslaunch, or it never sees
# keypresses.
#
# Extra args are forwarded to roslaunch, e.g. for field deployment:
#   ./start_demo_tmux.sh vrpn_server:=192.168.1.50 \
#     mav1_fcu_url:=/dev/mav1_telem:57600 mav2_fcu_url:=/dev/mav2_telem:57600
#
# Set MONITOR_PANE=1 to also open a fourth pane echoing mavros/state for
# both followers.

SESSION="swarm_demo"
FORMATION_MENU=/root/catkin_ws/src/ncrl_formation/scripts/formation_menu.sh

tmux kill-session -t "$SESSION" 2>/dev/null || true

tmux new-session -d -s "$SESSION" -n demo \
    "roslaunch flight_control formation_cbf.launch $*; exec bash"

tmux split-window -t "$SESSION:demo" -h \
    "until rostopic list >/dev/null 2>&1; do sleep 1; done; rosrun flight_control leader_pose; exec bash"

# formation switching (spec 4.3): interactive menu, separate pane so it
# doesn't fight leader_pose's getch() for stdin
tmux split-window -t "$SESSION:demo" -v \
    "bash $FORMATION_MENU; exec bash"

if [ "${MONITOR_PANE:-0}" = "1" ]; then
    tmux split-window -t "$SESSION:demo" -v \
        "until rostopic list >/dev/null 2>&1; do sleep 1; done; rostopic echo -c /MAV1/mavros/state & rostopic echo -c /MAV2/mavros/state & wait"
fi

tmux select-layout -t "$SESSION:demo" tiled
tmux attach -t "$SESSION"
