# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

FIESTA (IROS 2019, Han et al.): Fast Incremental Euclidean Distance Fields for online motion planning
of aerial robots. A single ROS 1 catkin package (`fiesta`) that fuses depth (PointCloud2 or depth
image) + pose into a probabilistic occupancy grid by raycasting, and maintains a global (or local)
ESDF incrementally with two BFS queues (insert / delete obstacles), a closest-obstacle index per
voxel and doubly linked lists of voxels per obstacle.

## Build

C++17 (gcc >= 7), Eigen3, PCL >= 1.7, OpenCV, ROS (roscpp, tf, cv_bridge, pcl_conversions).

```bash
cd ~/catkin_ws/src && git clone https://github.com/hlx1996/FIESTA fiesta && cd .. && catkin_make
roslaunch fiesta cow_and_lady.launch    # node + rviz
rosbag play data.bag                    # Cow-and-Lady (ETH ASL, now on ETH Research Collection)
```

The only executable is `test_fiesta` (`test/test_fiesta.cpp`: `Fiesta<PointCloud2, TransformStamped>`).
Other input types (sensor_msgs/Image, PoseStamped, Odometry) are selected by changing the template
arguments there.

## Architecture

- `include/Fiesta.h` (header-only template node): subscribes `~depth` and `~transform`, synchronizes
  them (`SynchronizationAndProcess`), optional depth-image conversion and consistency filter
  (`DepthConversion`), raycasting into the map (`RaycastProcess`, optional threads), and a ROS timer
  (`update_esdf_every_n_sec`) that calls `UpdateOccupancy` + `UpdateESDF` and prints the timing table
  (`UpdateESDF`, `raycasting`). Visualization: `ESDFMap/occ_pc`, `ESDFMap/slice`.
- `src/ESDFMap.cpp` / `include/ESDFMap.h`: the map. Array storage (default) or hash table
  (`HASH_TABLE`, with `BLOCK`), probabilistic occupancy (`PROBABILISTIC`) or deterministic,
  `CheckConsistency` / `CheckWithGroundTruth` (k-d tree exact EDT) under `DEBUG`.
- Compile-time switches are `#define`s at the top of `include/parameters.h`
  (PROBABILISTIC, HASH_TABLE, BLOCK, BITWISE, DEBUG, SIGNED_NEEDED).
- `src/parameters.cpp`: ROS params; the Cow-and-Lady camera extrinsic `T_D_B_` is hard-coded
  (EuRoC values are commented out).
- `src/raycast.cpp`: voxel traversal. `src/timing.cc`: voxblox-style timers.

## Docker (replication)

- `Dockerfile` (ros:noetic-ros-base-focal): builds the package plus `fiesta_eval`
  (`docker/fiesta_eval.cpp`, appended to CMakeLists only inside the image). `fiesta_eval` is
  `test_fiesta` that, on SIGINT, runs a final ESDF update, prints timings and compares the ESDF with a
  brute-force exact EDT.
- `docker/run_demo.sh` (default CMD): prepares the first 1.5 GB of the Cow-and-Lady bag in `/data`
  (download, re-index, decompress), runs `docker/cow_and_lady_headless.launch` (the upstream
  parameters without rviz), plays the bag at 1x and prints `[demo] RESULT: PASS|FAIL`.
- `docker/voxblox_compare/`: Voxblox esdf_server on the same bag at the same ESDF rate, plus
  `voxblox_esdf_eval` (same accuracy metric on the saved TSDF/ESDF layers). Image layered on the
  voxblox replication image `osrr/ethz-asl__voxblox:demo`.

```bash
docker build --progress=plain -t osrr/hlx1996__fiesta:demo .
docker run --rm --name osrr_fiesta -e ROS_MASTER_PORT=11471 -v <cache>:/data -v <out>:/out osrr/hlx1996__fiesta:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hlx1996__fiesta:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hlx1996__fiesta:demo osrr/hlx1996__fiesta:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
