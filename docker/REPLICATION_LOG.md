---
venue: IROS
year: 2019
repo: hlx1996__FIESTA
url: https://github.com/hlx1996/FIESTA
commit: d01ce1b
paper: "FIESTA: Fast Incremental Euclidean Distance Fields for Online Motion Planning of Aerial Robots"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/entrypoint.sh, docker/fiesta_eval.cpp, docker/CMakeLists.eval.txt, docker/cow_and_lady_headless.launch, docker/unindex_bag.py, docker/voxblox_compare/ (Dockerfile.voxblox, run_voxblox_compare.sh, voxblox_esdf.launch, voxblox_esdf_eval/)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded first 1.5 GB (HTTP range) of the 4.8 GB Cow-and-Lady data.bag (41.4 s, 906 clouds), re-indexed + decompressed (8.9 GB); reused the voxblox replication cache
demo: FIESTA node (upstream cow_and_lady.launch parameters, no rviz) on 41 s of Cow-and-Lady at 1x, ESDF every 0.1 s, then per-frame/per-update timings and ESDF error vs brute-force exact EDT; same run with Voxblox esdf_server for comparison
run_command: docker build --progress=plain -t osrr/hlx1996__fiesta:demo . && docker run --rm --name osrr_fiesta -e ROS_MASTER_PORT=11471 -v <cache>:/data -v <out>:/out osrr/hlx1996__fiesta:demo
result: success
result_detail: "Cow-and-Lady 41 s at 1x (CPU, host load ~5): 903/906 clouds raycast (17.2 ms/frame), 406 ESDF updates at 9.5 ms mean (max 42 ms) vs Voxblox 65.7 ms mean (374 updates, same 0.1 s rate); ESDF error vs exact EDT: FIESTA RMS 8.0 mm (99.25% voxels exact, max 0.37 m) vs Voxblox RMS 71.9 mm (4.3% exact)"
fixes: none in upstream code (builds as-is with gcc 9 / PCL 1.10 / OpenCV 4.2 on Noetic); headless launch without rviz; evaluation node (test_fiesta + final ESDF update + timing summary + brute-force EDT check) added via an image-only CMakeLists append; Cow-and-Lady bag moved to ETH Research Collection (partial download, reindex, decompress as in the voxblox replication)
image_size: 3.95 GB (+ 4.14 GB voxblox comparison image)
build_minutes: 5
work_minutes: 30
date: "2026-12-06"
---

## Summary

FIESTA builds as-is in a ROS 1 Noetic container. gcc 9 already provides the C++17 that the README
asks for. I ran it headless on the README's dataset (Cow-and-Lady, first 41 s / 906 RGB-D clouds),
using the upstream `cow_and_lady.launch` parameters: 5 cm voxels, a 20x20x4 m array map,
probabilistic occupancy and a global ESDF update every 0.1 s. The run was CPU only; the GPU is not
used or needed.

FIESTA raycast 903 of the 906 clouds, at 17 ms per frame. It ran 406 incremental ESDF updates,
averaging **9.5 ms** (max 42 ms). A brute-force exact EDT (k-d tree to the nearest occupied voxel)
on the final occupancy grid agrees exactly for **99.25 %** of the 873k ESDF voxels (RMS error
8 mm, max 0.37 m; errors are only overestimates). I also ran Voxblox `esdf_server`
(the 2017 replication image, rebuilt) on the same bag at the same 0.1 s ESDF rate and under similar
host load. It needed **65.7 ms** per ESDF update and integrated only 546 of 906 clouds, because
its queue size is 1 and clouds are dropped while it updates. Its ESDF error against the same kind
of brute-force EDT was RMS 72 mm, with 4.3 % of voxels exact. This qualitatively confirms the
paper's main claim: FIESTA is faster and more accurate than Voxblox.

## Repository

- A single catkin package `fiesta`. The node template is in `include/Fiesta.h` (synchronization,
  depth conversion/filter, raycasting, ESDF timer). The incremental ESDF is in `src/ESDFMap.cpp`
  (insert/delete BFS queues, closest-obstacle index and doubly linked lists, debug
  `CheckWithGroundTruth`). Parameters are in `src/parameters.cpp`, which hard-codes the
  Cow-and-Lady extrinsics. Compile-time switches are at the top of `include/parameters.h`.
- The only executable is `test_fiesta`. `launch/cow_and_lady.launch` also starts rviz.
- No Dockerfile, tests or evaluation scripts upstream.

## Steps

1. Read the README, CMakeLists, the launch files, `Fiesta.h` and `ESDFMap.cpp`, and wrote `CLAUDE.md`.
2. Wrote a `Dockerfile` (ros:noetic-ros-base-focal + PCL/OpenCV/cv_bridge/tf, `catkin build -j2`).
   The first build succeeded; the package compiled in 19 s with warnings only.
3. Evaluation node `docker/fiesta_eval.cpp`. It is the same as `test/test_fiesta.cpp`, but it
   includes `Fiesta.h` with `#define private public` so that it can reach the map. It is added to
   the package only inside the image, by appending `docker/CMakeLists.eval.txt`. On SIGINT it runs
   a final ESDF update, prints the FIESTA timing table, and compares every finite ESDF voxel with a
   k-d-tree exact EDT over the occupied voxels. This is the same idea as the upstream
   `CheckWithGroundTruth`, with a compact summary.
4. Data: I reused the prepared Cow-and-Lady portion from the voxblox replication
   (`/data/ecervera/replication_scratch/ethz-asl__voxblox/data/work/cow_partial.bag`, mounted
   read-only). `run_demo.sh` can download and prepare it itself: HTTP range download, `unindex_bag.py`,
   `rosbag reindex`, `rosbag decompress`.
5. First run: PASS, but only 691 of 906 clouds were synchronized/raycast (ESDF 11.2 ms mean,
   RMS 9.4 mm). This was probably a cold page cache on the 8.9 GB bag making playback stutter; the
   node's raycast time (18 ms) is below the 33 ms frame period. The second run received 903/906
   (below).
6. Voxblox comparison (`docker/voxblox_compare/`). I rebuilt `osrr/ethz-asl__voxblox:demo` from
   the 2017 replication Dockerfile, with catkin capped at -j3 through a scratch copy of that
   Dockerfile. On top of it I layered `osrr/hlx1996__fiesta:voxblox`, which adds the
   `voxblox_esdf_eval` package. The run uses the voxblox replication launch with the ESDF rate
   changed to 0.1 s (to match FIESTA) and slices off. It saves the map with `save_map` and
   evaluates the TSDF+ESDF layers. For the accuracy metric, I counted observed TSDF voxels with
   |d| <= voxel size as surface voxels, and evaluated free observed ESDF voxels with
   d_gt <= 2 m (Voxblox clamps the ESDF at 2 m).

## Result

FIESTA (`demo_run2.log`, host load 5.4 before / 4.1 after on 16 cores):
```
duration:    41.4s
topics:      /camera/depth_registered/points            906 msgs    : sensor_msgs/PointCloud2
             /kinect/vrpn_client/estimated_transform   4138 msgs    : geometry_msgs/TransformStamped
[demo] step 2/2: FIESTA on the bag (PLAY_SECONDS=0 (0=all), rate 1.0, ESDF update every 0.1 s, 5 cm voxels)
[demo] host load before run: 5.36 6.39 15.35  (nproc 16)
  last raycasting	    903	15.501843	(00.017167 +- 00.000372)	[00.006558,00.052571]
  last UpdateESDF	    406	03.864684	(00.009519 +- 00.003240)	[00.001034,00.041536]
[eval] grid 400 400  80 voxels=12800000 occupied=101853 resolution=0.05
[eval] ACCURACY FIESTA vs brute-force EDT: voxels=873206 exact=99.25% over=6573 under=0 mean_abs=0.0005 m rms=0.0080 m max=0.3659 m
[eval] FIESTA 0.25m < d_gt <= 2m: voxels=486273 mean_abs=0.0008 m rms=0.0105 m max=0.3659 m
[demo] RESULT: PASS
```

Voxblox on the same bag (`voxblox_run1.log`, host load 8.5 before / 6.7 after):
```
[voxblox] pointclouds integrated: 546
esdf                   	    374	24.577308	(00.065715 +- 00.020863)	[00.000001,00.388915]
esdf/raise_esdf        	    374	06.229969	(00.016658 +- 00.006213)	[00.000000,00.077293]
esdf/update_esdf       	    374	17.613742	(00.047096 +- 00.014220)	[00.000000,00.315120]
integrate/fast         	    546	06.230487	(00.011411 +- 00.000862)	[00.004863,00.019636]
[voxblox-eval] voxel_size=0.050 tsdf_blocks=514 surface_voxels=51127
[voxblox-eval] ACCURACY Voxblox vs brute-force EDT (d_gt<=2.0m, free observed voxels): voxels=757430 exact=4.27% over=655984 under=69106 mean_abs=0.0489 m rms=0.0719 m max=1.3486 m
[voxblox-eval] beyond TSDF band (0.25m < d_gt <= 2.0m): voxels=491682 mean_abs=0.0606 m rms=0.0854 m max=1.3486 m
[voxblox] RESULT: PASS
```

| 41 s Cow-and-Lady, 5 cm, ESDF every 0.1 s | FIESTA | Voxblox |
|---|---|---|
| clouds processed / 906 | 903 | 546 (queue 1, drops during ESDF) |
| per-frame integration | 17.2 ms (raycast) | 11.4 ms (+4.8 ms preprocess) |
| ESDF update mean (max) | 9.5 ms (42 ms) | 65.7 ms (389 ms) |
| ESDF RMS error vs exact EDT | 8.0 mm (99.25 % exact) | 71.9 mm (4.3 % exact) |
| RMS error, 0.25 < d_gt <= 2 m | 10.5 mm | 85.4 mm |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hlx1996__FIESTA.git
cd hlx1996__FIESTA
docker build --progress=plain -t osrr/hlx1996__fiesta:demo .
docker run --rm --name osrr_fiesta -e ROS_MASTER_PORT=11471 \
  -v /data/ecervera/replication_scratch/ethz-asl__voxblox/data:/data:ro \
  -v /data/ecervera/replication_scratch/hlx1996__FIESTA/out:/out osrr/hlx1996__fiesta:demo
# (an empty writable /data downloads and prepares the 1.5 GB bag portion first)

# Voxblox comparison (needs osrr/ethz-asl__voxblox:demo from the 2017 replication):
docker build --progress=plain -t osrr/hlx1996__fiesta:voxblox -f docker/voxblox_compare/Dockerfile.voxblox docker/voxblox_compare
docker run --rm --name osrr_fiesta_vbx -e ROS_MASTER_PORT=11472 \
  -v /data/ecervera/replication_scratch/ethz-asl__voxblox/data:/data:ro \
  -v /data/ecervera/replication_scratch/hlx1996__FIESTA/out:/out osrr/hlx1996__fiesta:voxblox
```
Build logs and run logs are in `/data/ecervera/replication_scratch/hlx1996__FIESTA/`.

## Limitations / notes

- Only the first 41 s of the ~4 min Cow-and-Lady sequence (1.5 GB of the 4.8 GB bag) was used.
  EuRoC was not run, and neither was the paper's local-update or hash-table configuration (the
  array + global update default was used).
- The accuracy references are not identical between methods. Each ESDF is compared with an exact
  EDT on its own occupancy: FIESTA's probabilistic voxels for FIESTA, and TSDF surface voxels
  (|d| <= 5 cm) for Voxblox. Voxblox near-surface voxels carry projective TSDF values rather than
  voxel-centre distances, which inflates its "exact" mismatch count. Beyond the TSDF band
  (d_gt > 0.25 m), the gap (10.5 vs 85.4 mm RMS) reflects Voxblox's quasi-Euclidean propagation,
  as the paper argues.
- The timings were measured on a shared 16-core host with load average about 4-8. The runs were
  sequential, not simultaneous; one bag playback was done per method. The run-to-run spread on
  FIESTA was 9.5 vs 11.2 ms. The first FIESTA run received only 691/906 clouds, likely because of
  cold-cache bag playback.
- `fiesta_eval` reaches private members with `#define private public`. This is a test-only hack;
  the upstream sources are compiled unchanged.
- The rviz visualization from the README was not run (headless).

## Maintenance (2026-12-20)

- The GHCR image build (GitHub Actions, osrr-docker.yml) failed at the first `apt-get update`: the base image's ROS apt source, http://snapshots.ros.org/noetic/final/ubuntu, now answers 403 Forbidden. The Dockerfile now removes that source right after `FROM` and uses http://packages.ros.org/ros/ubuntu (focal) with the current ROS signing key (ros/rosdistro `ros.key`). Nothing else changed; the result above is unchanged.
- CI result: GitHub Actions run 50678791123 succeeded; image pushed to ghcr.io/opensourceroboticsrepos/hlx1996__fiesta:demo.
