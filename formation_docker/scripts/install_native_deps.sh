#!/bin/bash
# Run this ONCE per machine (each drone's Pi, and the ground station PC),
# natively on Ubuntu 22.04 with ROS2 Humble already installed as in the
# team's existing PX4+ROS2+Pixhawk+OptiTrack doc (steps 0.1-0.4).
#
# After this script finishes, formation_cbf_core / formation_cbf_ros2 /
# qos_relay build exactly like any other package:
#   cd ~/ws_formation && colcon build --symlink-install
#
# Safe to re-run: skips steps whose target already exists.
set -euo pipefail

echo "=== [1/5] apt packages ==="
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
    build-essential cmake git \
    python3-pip python3-setuptools python3-packaging \
    libeigen3-dev \
    ros-humble-vrpn-mocap

echo "=== [2/5] python toolchain (known PX4 colcon-build pin) ==="
# See team doc: canonicalize_version() TypeError if setuptools/packaging
# versions drift. Keep empy/pyros-genmsg pinned via --user.
pip3 install --user "empy==3.3.4" pyros-genmsg
python3 -c "import em; print('em', em.__version__)"
python3 -c "import setuptools; print('setuptools', setuptools.__version__)"

echo "=== [3/5] osqp / osqp-eigen ==="
# IMPORTANT: pinned to a verified-compatible pair (tested 2026-07-06).
# osqp's `main` branch is now a v1.x rewrite with a different internal API
# that osqp-eigen's `main` does NOT build against (fails with
# "fatal error: auxil.h: No such file or directory"). v0.6.3 + v0.9.0
# clone/build/link/run cleanly together -- don't bump either casually
# without re-testing the pair.
OSQP_TAG="v0.6.3"
OSQP_EIGEN_TAG="v0.9.0"

BUILD_DIR="${HOME}/opt_src"
mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}"

if ! ldconfig -p | grep -q libosqp; then
    [ -d osqp ] || git clone --recursive -b "${OSQP_TAG}" https://github.com/osqp/osqp.git
    cd osqp && mkdir -p build && cd build
    cmake -DCMAKE_BUILD_TYPE=Release ..
    make -j"$(nproc)"
    sudo make install
    sudo ldconfig
    cd "${BUILD_DIR}"
else
    echo "osqp already installed, skipping"
fi

if ! ldconfig -p | grep -q libOsqpEigen; then
    [ -d osqp-eigen ] || git clone -b "${OSQP_EIGEN_TAG}" https://github.com/robotology/osqp-eigen.git
    cd osqp-eigen && mkdir -p build && cd build
    cmake -DCMAKE_BUILD_TYPE=Release ..
    make -j"$(nproc)"
    sudo make install
    sudo ldconfig
    cd "${BUILD_DIR}"
else
    echo "osqp-eigen already installed, skipping"
fi

echo "=== [4/5] Micro-XRCE-DDS-Agent ==="
if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
    [ -d Micro-XRCE-DDS-Agent ] || \
        git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
    cd Micro-XRCE-DDS-Agent
    # known issue: the 2.12.x branch was deleted upstream, use the v2.12.2 tag
    sed -i 's/set(_fastdds_tag 2.12.x)/set(_fastdds_tag v2.12.2)/' CMakeLists.txt
    mkdir -p build && cd build
    cmake ..
    make -j"$(nproc)"
    sudo make install
    sudo ldconfig /usr/local/lib/
    cd "${BUILD_DIR}"
else
    echo "MicroXRCEAgent already installed, skipping"
fi

echo "=== [5/5] px4_msgs into your workspace ==="
WS="${1:-${HOME}/ws_formation}"
mkdir -p "${WS}/src"
cd "${WS}/src"
if [ ! -d px4_msgs ]; then
    echo "TODO: pin this to match your Pix32 v6 firmware version, e.g.:"
    echo "  git clone -b release/1.14 https://github.com/PX4/px4_msgs.git"
    git clone -b v1.14.0 https://github.com/PX4/px4_msgs.git
else
    echo "px4_msgs already present in ${WS}/src, skipping (delete it first to re-pin the version)"
fi

echo ""
echo "=== Done. Now: ==="
echo "  1) copy formation_cbf_core/, formation_cbf_ros2/, qos_relay/ into ${WS}/src/"
echo "  2) cd ${WS} && source /opt/ros/humble/setup.bash && colcon build --symlink-install"
echo "  3) source ${WS}/install/setup.bash"
