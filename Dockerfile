FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-mavros \
    ros-noetic-mavros-extras \
    ros-noetic-vrpn-client-ros \
    ros-noetic-tf \
    build-essential \
    cmake \
    git \
    libeigen3-dev \
    && rm -rf /var/lib/apt/lists/*

# mavros needs its geographiclib datasets even without GPS, otherwise it
# fails to start.
RUN wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh \
    -O /tmp/install_geographiclib_datasets.sh \
    && bash /tmp/install_geographiclib_datasets.sh \
    && rm /tmp/install_geographiclib_datasets.sh

# osqp (must be built before osqp-eigen, which links against it)
RUN git clone --recursive -b release-0.6.3 https://github.com/oxfordcontrol/osqp.git /tmp/osqp \
    && cd /tmp/osqp && mkdir build && cd build \
    && cmake -G "Unix Makefiles" .. \
    && cmake --build . --target install \
    && rm -rf /tmp/osqp

# osqp-eigen
RUN git clone https://github.com/robotology/osqp-eigen.git /tmp/osqp-eigen \
    && cd /tmp/osqp-eigen && mkdir build && cd build \
    && cmake .. \
    && cmake --build . --target install \
    && rm -rf /tmp/osqp-eigen \
    && ldconfig

ENV CATKIN_WS=/root/catkin_ws
COPY catkin_ws/src ${CATKIN_WS}/src

RUN /bin/bash -c "source /opt/ros/noetic/setup.bash \
    && cd ${CATKIN_WS} \
    && catkin_make"

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc \
    && echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc

WORKDIR ${CATKIN_WS}
CMD ["bash"]
