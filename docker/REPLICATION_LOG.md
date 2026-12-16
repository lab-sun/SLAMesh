---
venue: ICRA
year: 2023
repo: lab-sun__SLAMesh
url: https://github.com/lab-sun/SLAMesh
commit: 86138a2
paper: "SLAMesh: Real-time LiDAR Simultaneous Localization and Meshing"
languages: C++
ros: ROS 1 Noetic (upstream also Melodic)
upstream_docker: Dockerfile broken (lvr2 master needs CMake >= 3.16, Ubuntu 18.04 base has 3.10)
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/fetch_kitti04.sh, docker/demo/slamesh_kitti_demo.launch, docker/demo/eval_kitti.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded KITTI odometry seq 04 (271 Velodyne scans from raw drive 2011_09_30_drive_0016_sync, 1.13 GB zip, + GT poses 1.3 MB, public KITTI S3 mirror)
demo: SLAMesh with the upstream kitti_odometry.yaml on KITTI seq 04 (offline .bin reader, headless, node exits after the last scan), then KITTI devkit translation/rotation error of 04_pred.txt; optional CONFIG=kitti_meshing writes the mesh map PLY
run_command: docker build -f docker/Dockerfile.demo -t osrr/lab-sun__slamesh:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=30 -v <data>:/data osrr/lab-sun__slamesh:demo
result: partial
result_detail: "KITTI seq 04 (271 scans, 393.6 m): translation error 0.567 % / rotation 0.0016 deg/m vs paper 0.504 % / 0.0013 deg/m, deterministic over 3 runs; meshing config: 903k-triangle PLY, 0.728 %; 120-225 ms/scan on 3 CPUs (paper ~25 ms, 40 Hz); other 10 KITTI sequences and Mai City mesh-quality evaluation not run"
fixes: upstream Dockerfile not used (fails at lvr2 configure); Noetic apt packages ros-noetic-lvr2 / mesh-msgs / mesh-msgs-conversions instead of building lvr2 and mesh_tools; Ceres 2.1.0 built from source; demo launch with required node and no RViz; no source changes
image_size: 4.33 GB
build_minutes: 19
work_minutes: 60
date: "2026-12-16"
---

## Summary

SLAMesh builds unmodified on ROS Noetic (Ubuntu 20.04) with the lvr2 and mesh_tools packages from the ROS
apt repository and Ceres 2.1.0 from source. The default container runs SLAMesh headless with the upstream
`config/kitti_odometry.yaml` on KITTI odometry sequence 04 (271 scans, 393.6 m), then evaluates the trajectory
it writes (`04_pred.txt`, KITTI camera frame) with a re-implementation of the KITTI devkit metric:
**0.567 % translation / 0.0016 deg/m rotation**, against 0.5044 % / 0.0013 deg/m reported for seq 04 in the
README's KITTI table (average over all 11 sequences: 0.6763 %). The run is deterministic (three identical
results). With `CONFIG=kitti_meshing` the upstream meshing settings write a 903,035-triangle mesh map PLY
(0.728 % translation error). Marked `partial` because only one of the 11 KITTI sequences was run, the
Mai City mesh-quality evaluation (TanksAndTemples metrics, 3.7 GB dataset) was not done, and the run time
per scan (120-225 ms with a 3-CPU quota on a loaded host) is far from the 40 Hz claimed for the paper's machine.
The upstream `docker/Dockerfile` (Melodic) fails: lvr2 master now needs CMake >= 3.16.

All containers ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`; all builds used at most 3 parallel
compile jobs (`ARG JOBS=3` -> `make -j3`, `catkin_make -j3`; the upstream Dockerfile's `make -j$(nproc)-2`
was run with the legacy builder and `--cpuset-cpus 0-2`, i.e. `-j1`). ROS_DOMAIN_ID=30 (ROS 1 ignores it;
each container has its own roscore on its own network namespace).

## Repository

- ROS 1 catkin package `slamesh`, one node (`src/slamesher_node.cpp`) plus the cell/GP map (`src/map.cpp`,
  `src/cell.cpp`) and Ceres factors (`src/factor/`). Dependencies: PCL (pcl_ros), Ceres 2.0/2.1, lvr2,
  mesh_tools (`mesh_msgs`, `mesh_msgs_conversions`).
- Offline mode (`read_offline_pcd: true`) reads `<data_path><seq>/velodyne/%06d.bin` (KITTI) and stops at the
  first missing file, then writes `<seq>_pred.txt` (KITTI format, converted to the camera frame with a
  hard-coded `Tr` per sequence), a `kitti_<time>_report.txt` with per-step timings and, with
  `save_mesh_map: true`, `<seq>_mesh.ply`.
- Launch files for KITTI odometry, KITTI meshing, Mai City and online/rosbag; the meshing ones also start RViz.
- Upstream Docker: `docker/Dockerfile` (osrf/ros:melodic-desktop-full, Ceres 2.1.0, lvr2 master from source,
  mesh_tools `noetic` branch, clones github.com/RuanJY/SLAMesh rather than using the checkout) and
  `docker/run_docker.sh`; a prebuilt VNC image `pleaserun/rjy_slam_work:slamesh_18.04` is mentioned (not used).

## Steps

1. Read README, CMakeLists, launch/config files and the node: the KITTI odometry launch is self-terminating
   once the sequence ends (`processNewScan` returns false -> `saveResult`), but `roslaunch` itself would keep
   running, and the KITTI path `data_path` is hard-coded to the author's home.
2. Upstream Dockerfile, built untouched (`DOCKER_BUILDKIT=0 docker build --cpuset-cpus 0-2`): apt,
   Ceres 2.1.0 (most of the ~70 min at `-j1`) and the lvr2 apt dependencies succeed, then
   ```
   Step 17/26 : RUN mkdir build && cd build && cmake .. && make ...
   CMake Error at CMakeLists.txt:1 (cmake_minimum_required):
     CMake 3.16 or higher is required.  You are running version 3.10.2
   ```
   (lvr2 is cloned from master without a tag). The failed build container and its intermediate images were
   removed afterwards.
3. Checked the ROS Noetic apt repository: `ros-noetic-lvr2` (20.11.3), `ros-noetic-mesh-msgs`,
   `ros-noetic-mesh-msgs-conversions` (1.1.0) and `ros-noetic-pcl-ros` are all available, so neither lvr2 nor
   mesh_tools has to be built. Wrote `docker/Dockerfile.demo` on `ros:noetic-ros-base-focal` with those packages,
   Ceres 2.1.0 from source (README: "version 2.0 or 2.1"; apt has 1.14) and `catkin_make` of the local checkout.
   Built first time (apt 356 MB at ~300 kB/s took 15 min, Ceres 2.3 min, SLAMesh 30 s); only compiler warnings
   (`no return statement in function returning non-void` in `tool.cpp`, `cell.h`), no source change needed.
4. Data: KITTI odometry seq 04 = raw drive 2011_09_30_drive_0016_sync frames 0-270. `docker/demo/fetch_kitti04.sh`
   downloads the raw zip (1.13 GB) and `data_odometry_poses.zip` from the public KITTI S3 mirror and renames the
   scans; both URLs checked (HTTP 200, 1,134,226,963 and 1,309,620 bytes). For the runs here the same files,
   already downloaded locally by an earlier replication, were reused.
5. Demo: `docker/demo/slamesh_kitti_demo.launch` = upstream `slamesh_kitti_odometry.launch` with the node
   `required="true"` (roslaunch exits with it), `data_path`/`result_path` arguments and a `config` argument;
   `docker/demo/eval_kitti.py` re-implements the devkit (segments 100-800 m every 10 frames, translation %,
   rotation deg/m); `run_demo.sh` prints the SLAMesh timing summary, the metric and the RESULT line (PASS if all
   scans were processed and translation error < 1.5 %). Non-root user `slamesh`, outputs in `mktemp -d` or
   `$RESULT_DIR`.
6. First run: 0.5671 % / 0.0016 deg/m, PASS. Second run identical. Added `CONFIG=kitti_meshing`: SLAMesh
   writes the PLY to `<RESULT_DIR>/04_mesh.ply` (the node strips the last 5 characters, `kitti`, of
   `file_loc_report` in place, so the mesh lands next to `04_pred.txt`, not in a `kitti/` folder); fixed the
   script's path accordingly and reran both modes on the final image.

## Result

Default run (final image, no result mount, non-root):

```
[fetch] KITTI 04 ready in /data
[demo] SLAMesh (kitti_odometry.yaml) on KITTI seq 04: 271 scans, results in /tmp/tmp.l4zGTC6OoL (CPUs visible: 16)
[slamesh] TIME ALL STEPS: 61.1847186 s
[slamesh] TRJ LENGTH    : 393.5886607
[slamesh] time_average       : 224.9438186
[slamesh] time_gp            : 108.8469911
[slamesh] time_compute_rt    : 24.2775323
[slamesh] time_update        : 17.8972974
[demo] SLAMesh processed 270 scan-to-map steps in 70 s wall time
[demo] trajectory: /tmp/tmp.l4zGTC6OoL/04_pred.txt (271 poses); report: /tmp/tmp.l4zGTC6OoL/kitti_2026-12-16-13:46:44_report.txt
[eval] poses 271/271, length 393.6 m, segments 43
[eval] translation error 0.5671 %, rotation error 0.0016 deg/m, ATE RMSE 2.150 m
[demo] RESULT: PASS (seq 04 translation error 0.5671 % < 1.5 %)
```

Meshing configuration (`-e CONFIG=kitti_meshing`):

```
[slamesh] time_average       : 190.4826512
[demo] mesh map: /results/04_mesh.ply (903035 triangles, 76M)
[eval] translation error 0.7283 %, rotation error 0.0036 deg/m, ATE RMSE 2.403 m
[demo] RESULT: PASS (seq 04 translation error 0.7283 % < 1.5 %)
```

| KITTI seq 04 | translation % | rotation deg/m | ms/scan |
| --- | --- | --- | --- |
| paper / README table | 0.5044 | 0.0013 | ~25 (40 Hz, all sequences) |
| this run, kitti_odometry.yaml (3 runs) | 0.5671 | 0.0016 | 120 / 136 / 225 |
| this run, kitti_meshing.yaml | 0.7283 | 0.0036 | 190 |

The README states that `kitti_odometry.yaml` is the configuration for the benchmark numbers and
`kitti_meshing.yaml` trades accuracy for a gap-free mesh, which matches the ordering seen here.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/lab-sun__SLAMesh.git
cd lab-sun__SLAMesh
docker build -f docker/Dockerfile.demo -t osrr/lab-sun__slamesh:demo .
# <data> must be writable for the first run (downloads ~1.14 GB, KITTI seq 04 + poses); later runs can use :ro
mkdir -p <data> && chmod 777 <data>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=30 -v <data>:/data osrr/lab-sun__slamesh:demo
# meshing settings, keep outputs (04_pred.txt, report, 04_mesh.ply) in <out>:
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e CONFIG=kitti_meshing \
  -v <data>:/data:ro -v <out>:/results -e RESULT_DIR=/results osrr/lab-sun__slamesh:demo
```

Other KITTI sequences: put `<data>/sequences/NN/velodyne/*.bin` and `<data>/poses/NN.txt` and add `-e SEQ=NN`.

## Limitations / notes

- Only KITTI seq 04 (the shortest, 43 evaluation segments) was run; the paper's average over 00-10 and the
  Mai City mesh-quality comparison (Mai City is a 3.7 GB tarball; TanksAndTemples-based evaluation fork) were
  not reproduced, nor the timing comparison with Puma.
- Run time: `num_thread: 8` in the yaml while the container is limited to 3 CPUs, and the host was shared with
  other builds (load 3-5), so 120-225 ms/scan is not comparable with the paper's 40 Hz.
- `nproc` inside the container reports 16 (the CPU limit is a quota), so OpenMP still starts 8 threads as
  configured.
- The node logs repeated `In dividePointsIntoCell, Num grid ... > reserved size` warnings (buffer growth, harmless).
- Visualisation (RViz with the mesh_tools plugin) was not tested; the image is headless. Topics are still
  published (`visualisation_type: 3`).
- Upstream `docker/Dockerfile` is left untouched; a fix would be pinning lvr2 to a tag that supports CMake 3.10
  or moving to Noetic with the apt packages as done here.

## Reviewer note (2026-12-16)

Partial confirmed. The repo builds unmodified on Noetic with apt lvr2 and mesh_tools; the upstream Dockerfile fails at lvr2 because it needs CMake >= 3.16 and the 18.04 base has 3.10. KITTI 04 gives 0.567 % / 0.0016 deg/m against the paper's 0.504 % / 0.0013, which is close but only 1 of 11 sequences. The metric is our re-implementation of the devkit. Mai City mesh quality and the 40 Hz timing claim were not reproduced: the host runs 3 CPUs while the yaml sets 8 threads.
