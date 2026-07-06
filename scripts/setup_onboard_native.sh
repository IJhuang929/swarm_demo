#!/usr/bin/env bash
set -euo pipefail

# One-time native (no Docker) setup for a FOLLOWER's onboard computer
# (assumed Jetson-class ARM64 running Ubuntu/JetPack — confirm this against
# check_consensus.md item 1/2 before running). Distributed architecture:
# each follower's own onboard computer runs mavros + topic_tool + formation
# + velocity_cbf_generator natively, talking over WiFi to the ground
# station's ROS Master + VRPN pose topics, and over a direct wired
# connection to its own FCU.
#
# Mirrors the same steps as the ground-station Dockerfile (repo root), minus
# vrpn_client_ros (not needed on a follower) and keyboard_panel/leader_pose
# build deps (ground-station-only nodes) — plus geographiclib and
# osqp/osqp-eigen exactly as there, since they're architecture-agnostic
# source builds.
#
# Run this ON the onboard computer itself, as the user that will run
# roslaunch. Not run as part of any automated flow; read it and run it
# manually the first time, since first-run apt/build issues on an
# unfamiliar arm64 board should be diagnosed by hand.

if ! command -v rosversion >/dev/null 2>&1 || [ "$(rosversion -d 2>/dev/null || true)" != "noetic" ]; then
    echo "== Installing ROS Noetic base (assumes Ubuntu 20.04 apt repos are reachable) =="
    sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
    curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
    sudo apt-get update
    sudo apt-get install -y --no-install-recommends ros-noetic-ros-base
fi

echo "== Installing mavros/mavros-extras + build deps =="
sudo apt-get install -y --no-install-recommends \
    ros-noetic-mavros \
    ros-noetic-mavros-extras \
    ros-noetic-tf \
    build-essential \
    cmake \
    git \
    libeigen3-dev \
    python3-rosdep \
    python3-catkin-tools

echo "== mavros geographiclib datasets =="
wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh \
    -O /tmp/install_geographiclib_datasets.sh
bash /tmp/install_geographiclib_datasets.sh
rm /tmp/install_geographiclib_datasets.sh

if [ ! -d /tmp/osqp ]; then
    echo "== Building osqp (v0.6.3, must precede osqp-eigen) =="
    git clone --recursive -b release-0.6.3 https://github.com/oxfordcontrol/osqp.git /tmp/osqp
    (cd /tmp/osqp && mkdir -p build && cd build && cmake -G "Unix Makefiles" .. && sudo cmake --build . --target install)
    rm -rf /tmp/osqp
fi

if [ ! -d /tmp/osqp-eigen ]; then
    echo "== Building osqp-eigen =="
    git clone https://github.com/robotology/osqp-eigen.git /tmp/osqp-eigen
    (cd /tmp/osqp-eigen && mkdir -p build && cd build && cmake .. && sudo cmake --build . --target install)
    rm -rf /tmp/osqp-eigen
    sudo ldconfig
fi

CATKIN_WS="${CATKIN_WS:-$HOME/catkin_ws}"
if [ ! -d "${CATKIN_WS}/src/ncrl_formation" ]; then
    echo "!! ${CATKIN_WS}/src/ncrl_formation not found."
    echo "!! Copy this repo's catkin_ws/src/ncrl_formation onto this machine first"
    echo "!! (e.g. scp/rsync from the dev machine, or git clone this repo directly)."
    exit 1
fi

echo "== catkin_make =="
source /opt/ros/noetic/setup.bash
(cd "${CATKIN_WS}" && catkin_make)

if ! grep -q "source /opt/ros/noetic/setup.bash" ~/.bashrc 2>/dev/null; then
    echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
fi
if ! grep -q "source ${CATKIN_WS}/devel/setup.bash" ~/.bashrc 2>/dev/null; then
    echo "source ${CATKIN_WS}/devel/setup.bash" >> ~/.bashrc
fi

# ROS_MASTER_URI/ROS_IP: point this onboard computer at the ground station's
# ROS Master, and advertise this machine's own WiFi address to it. Edit
# GROUND_STATION_IP to the actual ground-station WiFi IP before sourcing.
# These must NOT persist silently wrong across a WiFi network change —
# re-check ROS_IP after connecting to the field WiFi (see check_consensus.md
# item 3/4).
GROUND_STATION_IP="192.168.1.100"  # TODO: 現場地面站實際 WiFi IP，placeholder
ONBOARD_ROS_IP_CMD='ip -4 addr show wlan0 | grep -oP "(?<=inet\s)\d+(\.\d+){3}"'
if ! grep -q "ROS_MASTER_URI=http://${GROUND_STATION_IP}:11311" ~/.bashrc 2>/dev/null; then
    {
        echo "export ROS_MASTER_URI=http://${GROUND_STATION_IP}:11311"
        echo "export ROS_IP=\$(${ONBOARD_ROS_IP_CMD})"
    } >> ~/.bashrc
fi

echo "== Done. Open a new shell (or 'source ~/.bashrc') and verify: =="
echo "     echo \$ROS_MASTER_URI   # should point at the ground station"
echo "     echo \$ROS_IP           # should be this machine's own WiFi IP, not 127.0.0.1"
echo "     rostopic list          # should show ground-station topics once ground_station.launch is up"
