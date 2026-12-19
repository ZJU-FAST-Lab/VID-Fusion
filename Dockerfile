# VID-Fusion (ICRA 2021) — Visual-Inertial-Dynamics odometry with external force estimation.
# ROS 1 Melodic (Ubuntu 18.04, OpenCV 3.2, Ceres 1.13) catkin workspace; CPU only, headless.
#
# Build:
#   docker build -t vid-fusion .
#
# Demo (needs the authors' rope-flight bag line.bag, 2.0 GB, from the "vid-experiment-dataset"
# share linked in README.md, folder line_with_force_gt/; the share password is printed in README.md):
#   docker run --rm -v <data>:/data:ro vid-fusion
#     -> plays /data/line.bag through dynamic_model + feature_tracker + vid_estimator (no RViz),
#        records the estimated external force, converts the bundled force-sensor ground truth
#        exactly like benchmark_publisher (cur_kind=1) and prints the force RMSE
#        [norm, x, y, z] (paper Fig. 4: [0.998, 0.488, 0.751, 0.442] m/s^2) and
#        "[demo] RESULT: PASS|FAIL".
#   Options (environment): BAG=/data/line.bag RATE=1.0 OUT_DIR=<dir> (default: a temp dir)
#                          USE_VID=1 (0 = plain VINS-Mono for comparison)
#
# Odometry check on the payload flight (traj8_with_gt/traj8_weight.bag, 2.8 GB, same share):
#   docker run --rm -e SEQ=traj8 -v <data>:/data:ro vid-fusion
#     -> translation RMSE vs the bundled mocap ground truth (paper Tab. I, "w/ loads" rows).
#
# Without the bag, the image still checks the build:
#   docker run --rm vid-fusion /catkin_ws/src/VID-Fusion/docker/run_demo.sh --check

FROM ros:melodic-perception

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

# The image's apt source (snapshots.ros.org/melodic/final) now answers 403 for the
# package index; packages.ros.org still serves Melodic for bionic.
ADD https://raw.githubusercontent.com/ros/rosdistro/master/ros.key /tmp/ros.key
RUN gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.key \
    && rm /tmp/ros.key \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
        > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -f /etc/apt/sources.list.d/ros1-snapshots.list

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git \
        libceres-dev libeigen3-dev libsuitesparse-dev libgoogle-glog-dev \
        ros-melodic-cmake-modules ros-melodic-tf ros-melodic-cv-bridge \
        ros-melodic-image-transport ros-melodic-rosbag \
        python-numpy python-yaml \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/VID-Fusion
WORKDIR /catkin_ws

# README: pre-build the message packages, then the whole workspace (3 parallel jobs).
# Note: dynamic_model and system_identification compile with -march=native (upstream flags).
RUN . /opt/ros/melodic/setup.sh \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES="catkin_simple;mav_msgs;quadrotor_msgs" \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES=""

RUN useradd -m -u 1000 vid && chown -R vid:vid /catkin_ws
USER vid
ENV HOME=/home/vid

CMD ["/catkin_ws/src/VID-Fusion/docker/run_demo.sh"]
