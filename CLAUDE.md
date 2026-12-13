# CLAUDE.md

## What this is

LLOL (Qu, Shivakumar, Liu, Taylor, "LLOL: Low-Latency Odometry for Spinning Lidars", ICRA 2022): lidar(-inertial)
odometry that processes a spinning lidar's sweep in **sub-scans** (column chunks, e.g. 1/8 of a sweep) as soon as they
arrive, instead of waiting for a full sweep. Each sub-scan is added to a rolling sweep, reduced to a grid of
low-curvature cells, matched against a gravity-aligned depth **panorama** (the local map, re-rendered when the
sensor moves away), and the per-column trajectory (IMU-propagated, then GICP-corrected) is used to undistort the
sweep. ROS 1 (Noetic) C++17, single node `sv_node_llol`. Open-source version; some features from the paper are
missing (README).

## Layout

- `sv/util/` - timer/stats manager (`manager`), math (`MeanCovar`, Deg2Rad), OpenCV helpers, Gauss-Newton solver
  (`nlls`). `sv/llol/` - the method: `lidar` (range-image model), `scan` (sub-scan, `ScanPixel` = x,y,z float +
  uint16 range/intensity), `sweep`, `grid` (curvature/variance cell selection, NMS), `pano` (depth panorama add /
  render / match), `traj` + `imu` (IMU preintegration, per-column poses), `cost` + `gicp` (GICP solver).
  `*_test.cpp` are gtest unit tests. `sv/node/` - ROS node (`llol_node.cpp` callbacks, `llol_pub.cpp` outputs,
  `conv.cpp` ROS<->internal conversion, `viz`, `pcl`).
- `config/llol.yaml` (imuq/traj/grid/gicp/pano params), `launch/llol.launch` (`tbb`, `log`, `vis`, `rigid` args),
  `launch/llol.rviz`. `cmake/CMakeHelpers.cmake` - Bazel-like `cc_library/cc_test/cc_bench`.

## Input contract (normally produced by KumarRobotics/ouster_decoder)

- `/os_node/image` 32FC4, *staggered* (column = measurement id) sub-scan, pixel = x,y,z (lidar frame) + packed
  uint16 range*scale / signal; `/os_node/camera_info`: `width/height` = full sweep, `K[0]` = dt per column,
  `R[0]` = range scale (512), `roi.x_offset/width` = sub-scan columns, `binning_x` = sub-scan index (0 starts a
  sweep). Header stamp = time of the last column.
- `/os_node/imu` (sensor_msgs/Imu, m/s^2, rad/s) and a TF between the IMU frame and the lidar frame.
- Outputs (ns `/os_node/llol_odom`): `pose` (lidar in `odom`), `path`, `traj`, `pose_cov`, `runtime`
  (sensor_msgs/Range carrying per-sub-scan timing), TF `odom -> pano`, clouds/pano images on demand.

## Build / run (upstream)

Dependencies as in `.github/workflows/build.yaml`: ROS Noetic, glog 0.6.0, fmt 8.1.0, Abseil 20220623.0,
Sophus 785fef3, TBB, OpenCV, Eigen. `catkin build -DCMAKE_BUILD_TYPE=Release`, then
`roslaunch ouster_decoder driver.launch`, `roslaunch ouster_decoder decoder.launch`, `roslaunch llol llol.launch`
and play a raw-packet bag. The README's sample bag (Dropbox) has been deleted.

## Docker (replication)

- `Dockerfile` (`ros:noetic-ros-base-focal`): source-builds the pinned deps, `catkin build` of llol in Release with
  `-DBUILD_TESTING=ON`; `docker/cmake/find_benchmark.cmake` is injected with `-DCMAKE_PROJECT_llol_INCLUDE` because
  the upstream tests link `benchmark::benchmark` but `find_package(benchmark)` only runs with `BUILD_BENCHMARK=ON`
  (whose bench binaries do not link). Runs as non-root user `llol`. CPU only.
- `docker/demo/run_demo.bash` (default CMD): downloads the public Ouster OS1-128 "Urban Drive" sample
  (data.ouster.io, 217 MB zip: 12 s pcap with lidar + IMU packets, LEGACY format, 2048x10), and runs
  `docker/demo/llol_demo.launch` = upstream `llol.launch` + `llol_demo.py`, a pcap player that replaces the
  ouster driver/decoder pair (`ouster_pcap.py` reassembles IP fragments and decodes packets with numpy exactly as
  ouster_decoder does), publishes 8 sub-scans per sweep + IMU + static TFs in real time, records `pose`/`runtime`
  and prints a trajectory summary and `[demo] RESULT: PASS|FAIL` (PASS: >80 % of sub-scans produce a pose, finite
  trajectory > 10 m, z span < 10 % of length). Env: `LLOL_DATA`, `LLOL_DIVIDE`, `LLOL_RATE`, `LLOL_TBB`,
  `LLOL_OUTPUT_DIR` (gets `llol_poses.txt`).
- `docker/demo/run_tests.bash`: `ctest` over the 12 upstream gtest binaries.

```bash
docker build --progress=plain -t osrr/versatran01__llol:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/versatran01__llol:demo
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/versatran01__llol:demo /opt/llol/docker/demo/run_tests.bash
```
