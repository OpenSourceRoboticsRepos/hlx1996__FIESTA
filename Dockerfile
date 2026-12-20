# FIESTA (IROS 2019) -- incremental ESDF mapping, ROS 1 Noetic catkin package, CPU only.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hlx1996__fiesta:demo .
#
# Demo (headless): FIESTA on the first ~41 s of the Cow-and-Lady bag (README dataset). The bag
# (first 1.5 GB of the 4.8 GB data.bag, HTTP range) is downloaded, re-indexed and decompressed
# into /data if missing -- mount a host dir there to cache it (the voxblox replication's cache
# can be reused). Prints the per-frame raycast time, per-update ESDF time and the accuracy of
# the incremental ESDF against a brute-force exact EDT, then "[demo] RESULT: PASS|FAIL":
#   docker run --rm --name osrr_fiesta -e ROS_MASTER_PORT=11471 \
#       -v /path/to/cache:/data -v /path/to/out:/out osrr/hlx1996__fiesta:demo
#   (env: PLAY_SECONDS=0 (=whole partial bag), PLAY_RATE=1.0, UPDATE_ESDF_SEC=0.1)
#
# Interactive shell:  docker run --rm -it osrr/hlx1996__fiesta:demo bash
# (the upstream launch/cow_and_lady.launch also starts rviz; docker/cow_and_lady_headless.launch
#  is the same parameter set without rviz.)

FROM ros:noetic-ros-base-focal

# snapshots.ros.org (the apt source of this EOL ROS base image) answers 403 Forbidden since
# Dec 2026: drop it and use packages.ros.org with the current ROS signing key.
RUN for f in $(grep -rl 'snapshots.ros.org' /etc/apt/sources.list.d/ || true); do rm -f "$f"; done \
    && apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros-latest.list \
    && rm -rf /var/lib/apt/lists/*
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# gcc 9 (focal) already supports C++17 (README asks for gcc >= 7); PCL 1.10, OpenCV 4.2.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential curl ca-certificates python3-catkin-tools \
        libeigen3-dev libpcl-dev libopencv-dev \
        ros-noetic-pcl-conversions ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-tf \
        ros-noetic-nav-msgs ros-noetic-visualization-msgs ros-noetic-rosbag ros-noetic-rostopic \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
COPY . /catkin_ws/src/fiesta
# Add the replication evaluation node to the package (image copy only).
RUN cat /catkin_ws/src/fiesta/docker/CMakeLists.eval.txt >> /catkin_ws/src/fiesta/CMakeLists.txt
RUN source /opt/ros/noetic/setup.bash \
    && catkin init && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status -j2 fiesta 2>&1 | tail -n 40 \
    && ls -la /catkin_ws/devel/lib/fiesta/

RUN chmod +x /catkin_ws/src/fiesta/docker/*.sh
ENTRYPOINT ["/catkin_ws/src/fiesta/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/fiesta/docker/run_demo.sh"]
