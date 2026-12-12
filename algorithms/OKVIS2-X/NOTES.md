# OKVIS2-X: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-OKVIS2-X`, pinned at `f5eede2`. This is the same commit as upstream `ethz-mrl/OKVIS2-X`; the
fork has no commits of its own.
- Pure CMake project (ROS 2 nodes optional, no ROS 1), built per the README on Ubuntu 20.04 with ROS Noetic for the
  benchmark harness. BSD-3.
- Submodules at the fork's pins: supereight2 `f98c564` (v0.28.0), Ceres, BRISK, DBoW2, OpenGV, googletest.
- Analysis and plan: `notes/36-okvis2x-plan.md` (git-ignored).

## Summary

OKVIS2-X ("Open Keyframe-based Visual-Inertial SLAM Configurable with Dense Depth or LiDAR, and GNSS", TUM / ETH,
T-RO 2025) is OKVIS2 with dense supereight2 submaps:
- **OKVIS2 core:** keyframe-based VI SLAM. BRISK features, a Ceres sliding window (5 keyframes + 3 IMU frames),
  DBoW2 loop closure into a pose graph, a full BA at the end. Multi-camera; mono is supported.
- **LiDAR:** every point is one measurement `(t, xyz)`, placed with the IMU-propagated pose at its own time (motion
  compensated per point, no separate deskew) and integrated into supereight2 occupancy submaps. The LiDAR enters the
  estimator through **submap alignment factors**: map-to-live (points of the live frames against the submap) and
  map-to-map (submap against submap). There is no separate LiDAR odometry: VIO is the backbone.
- The paper's LiDAR data: HILTI 2022 (Alphasense Core + Hesai XT32) and VBR (Ouster OS0-128).

It needs **no source patches**. The LVIO benchmark adds, without changing OKVIS2-X, a wrapper node (`lvio/`) that
writes the common bag in OKVIS2-X's dataset format, runs its synchronous app and converts its outputs.

## Setting

The shipped configs closest to each dataset, with only the sensor facts changed:

| | COCO | BUNKER |
|---|---|---|
| Estimator (`okvis2.yaml`) | `hilti22/okvis2-lidar.yaml`: the HILTI 2022 rig is an Alphasense Core, COCO's camera and IMU hardware (720×540 equidistant grey cameras, the same IMU) | `hilti22/okvis2-lidar.yaml` too: no shipped config has these sensors (`rsD455/okvis2.yaml` is for the D455's own IMU and depth camera, loop closure off) |
| Mapping (`se2.yaml`) | `vbr/se2-lidar-handheld.yaml`, unchanged: handheld Ouster OS0-128 outdoors; 51.2 m submaps at 0.1 m, near 0.4 m, far 30 m | `hilti22/se2-lidar.yaml`, unchanged: handheld indoors; 15.36 m submaps at 0.03 m, near 0.6 m, far 30 m |

Submaps are cubes centred on their keyframe (supereight2 `T_MW = dim/2`). The HILTI cube ends ±7.7 m from its
keyframe, which would cut most of the quad's walls (10–25 m away); reg-1 is indoor, like HILTI.

Kept as shipped: loop closures on, final BA on, online camera-extrinsics calibration on (outputs named
`okvis2-slam-calib*`), `use_cnn: false`, `enforce_realtime: false`, map-to-map and map-to-live factors on, all
points (`sensor_measurement_downsampling: 1`), HILTI's IMU noise values (also for the Livox IMU), `g 9.81007`, the
display flags. Changed: the camera list (one camera), `sync_cameras: [0]`, `deep_stereo_indices` removed (it names
camera 1 and is only used for stereo rectification), `image_delay`, `a0 = 0` (every shipped config has its own unit's
initial accelerometer bias), the `lidar` block.

## Inputs

| | COCO | BUNKER |
|---|---|---|
| Camera | `/alphasense_driver_ros/cam0/compressed`: raw cam0 fisheye, 720×540, 30 Hz, `pinhole` + `equidistant` (Kalibr intrinsics) | `/lvio/d455_rect/compressed`: D455F colour rectified by Step 1, 640×480, 15 Hz, `pinhole` + `radialtangential` with zero distortion; read as grey |
| IMU | `/alphasense_driver_ros/imu`, 200 Hz (the HILTI config's IMU, hardware-synced to cam0) | `/livox/imu`, 200 Hz, × 9.80665 by the converter (the format is m/s²) |
| LiDAR | `/lvio/points_xyzirt` (`os_sensor`, ~104k points per scan, zero returns removed) | `/lvio/points_xyzirt` (`livox_frame`, ~18.5k points per scan) |
| `T_SC` (camera pose in the IMU) | Kalibr `T_cam_imu` inverted (= MINS `T_imu_cam`) | `bunker_calibration.yaml` `T_lidar_camera` moved by `T_lidar_imu` (= MINS) |
| `T_SL` (LiDAR pose in the IMU) | = MINS `T_imu_lidar`, FAST-LIVO2 `extrinsic_R/T` | R = I, t = (−0.011, −0.02329, 0.04412) |
| `image_delay` (`t_corrected = t_cam − image_delay`) | −0.0018 (Kalibr: `t_imu = t_cam + 0.0018`) | +0.03 (camera stamp − 0.03 s = IMU time) |
| LiDAR `elevation / azimuth_resolution_angle` | 0.7 / 0.35 (OS0-128 × 1024: 90°/128, 360°/1024) | 1.0 / 1.0 (Mid-360 is non-repetitive: one 0.1 s scan covers 360°×59° with ~18.5k points, ≈ 1° spacing) |

Only `max(elevation, azimuth)` is used: it sets the integration scale (beam footprint against voxel size).

## Run model: offline

OKVIS2-X has no ROS 1 interface; its synchronous apps (the README: "as used for the paper results") read an
extended EuRoC folder. The benchmark runs `okvis2x_app_synchronous` in **offline mode** through a small catkin
package `lvio_okvis2x`, whose node `okvis2x_offline.sh` (launched `required="true"`):
1. `bag_to_okvis2x.py` writes the common bag to `/tmp/okvis2x_input/` in the container (removed at the end):
   - `cam0/data.csv` + `cam0/data/<t_ns>.jpg`: each CompressedImage's bytes unchanged (the app reads them with
     `cv::imread` in grey);
   - `imu0/data.csv`: `t, w, a` in rad/s and m/s²;
   - `lidar0/data.csv`: one point per line, `t_ns, x, y, z, intensity`, t = header stamp (scan start) + the point's
     `time`, in global time order. The app reads it in order up to each image time and **stops the whole stream at
     its end**, so it must be complete and sorted. All points are kept.
2. `OMP_NUM_THREADS=2 okvis2x_app_synchronous okvis2.yaml se2.yaml /tmp/okvis2x_input/ <out>/okvis2x/`. 2 is the
   value of the README ("never forget to set OMP_NUM_THREADS") and of its launch files. The output folder ends with
   `/`: the app appends `submaps.png` without a separator.
3. `okvis2x_outputs.py` converts the outputs (see Outputs).

`LVIO_NEEDS_DISPLAY=1`: the app shows the submap top view with `cv::imshow` whenever a submap exists, whatever the
`display_*` flags say. Headless runs (`LVIO_RVIZ=0`) get Xvfb; with a display, OKVIS2-X's own windows appear (there
is no RViz).

## Build (Dockerfile)

- ubuntu:20.04 (tested there per the README) + ROS Noetic `ros-base` (roslaunch, rosbag Python for the converter).
- The README's apt dependencies (glog, BLAS/LAPACK, Eigen, SuiteSparse, Boost, OpenCV, `libgeographic-dev`, PCL),
  `xvfb`.
- cmake 3.31 from pip: the README requires ≥ 3.17 on 20.04 for the bundled Ceres; 3.x because cmake 4 refuses the
  submodules' old `cmake_minimum_required`.
- The supereight2 submodule URL is SSH (`git@github.com:`); a git `insteadOf` rewrite fetches it over HTTPS.
- `-DCMAKE_BUILD_TYPE=Release -DBUILD_ROS2=OFF -DUSE_NN=OFF -DHAVE_LIBREALSENSE=OFF -DUSE_COLIDMAP=OFF`: no ROS 2, no
  LibTorch (the HILTI config uses no CNN), no RealSense; the README says the LiDAR path does not support colour
  fusion. No GPU.

## Outputs

In `<out>/okvis2x/` (the app's):
- `okvis2-slam-calib_trajectory.csv`: **causal**, the estimator's newest state after each optimisation, one per image;
- `okvis2-slam-calib-final_trajectory.csv`: all states after the run (loop-closed);
- `okvis2-slam-calib-final-ba_trajectory.csv`: after the final BA;
- `mesh_kfNNNNNN.ply`: one ASCII mesh per submap, saved at the end with the submap's final pose `T_WK` (world frame);
- `okvis2-slam-calib-final_map.csv` (landmarks), `submaps.png`.

The CSV rows are `t[ns], p_WS, q_WS (x y z w), v, b_g, b_a`: the IMU pose in W (gravity aligned, z up).
`okvis2x_outputs.py` writes in `<out>/`:
- `okvis2x_trajectory_tum.txt`, `okvis2x_final_trajectory_tum.txt`, `okvis2x_final_ba_trajectory_tum.txt` (TUM);
- `okvis2x_map.pcd`: the vertices of all submap meshes (each mesh's repeated vertices once), float32 x y z.

## Export (Step 4, `export.yaml`)

- Trajectory: the causal `okvis2x_trajectory_tum.txt` (the online estimate, as LVI-SAM / lviorf use their online
  odometry), body = Alphasense IMU (BUNKER: Livox IMU). Extras: `final` and `final_ba`.
- Map: `okvis2x_map.pcd`, OKVIS2-X's own submap meshes, `attribute: null` (occupancy surfaces have no intensity).
- `lidar_extrinsic` = `T_SL`.

The last frame is published twice (again after the final BA): the converter keeps the first, causal row.

Each run keeps the app's own outputs in `<out>/okvis2x/`; the ASCII submap meshes make that about 0.5 GB on
quad-easy and 1.5 GB on reg-1.

## Results

Runs of 2026-12-06, headless (Step 3 `--no-rviz`), as configured above. Not tuned; reported as is.

| Sequence | APE (RMSE) | max | RPE | Rot. RMSE | Coverage | Map (Step 8) |
| --- | --- | --- | --- | --- | --- | --- |
| quad-easy | **0.335 m** | 2.80 m | 2.07 % | 1.24° | 100 % | — (no reference) |
| reg-1 | **0.353 m** | 0.90 m | 0.95 % | 1.03° | 100 % | F 0.121 (P 0.112, R 0.131), Chamfer 0.399 m |

- **Runtime:** quad-easy 541 s in all (conversion 117 s, 198 M points / 11 GB; the app 392 s), reg-1 512 s
  (conversion 35 s, 60 M points / 3.4 GB; the app 401 s). Nothing is dropped (blocking reader); only reg-1's first
  image, which precedes the first IMU sample.
- **quad-easy:**
  - 33 loop closures, 10 submaps.
  - The APE max is the monocular start: jumps of up to 0.7 m in the first 5 s, then the causal estimate stays within
    0.56 m of the final-BA one (99th percentile).
  - Diagnostics (scratch, not the reported numbers): the loop-closed `final` trajectory 0.155 m, `final_ba` 0.153 m.
- **reg-1:**
  - 1 loop closure, at the very end (frame 5179 to keyframe 3, 5 matches); 33 submaps.
  - Diagnostics: `final` 0.593 m and `final_ba` 0.541 m, worse than the causal 0.353 m: the final graph, which
    also places the submap meshes, is bent on this sequence.
  - Map: the native submap meshes (placed with the final poses) score F 0.121; some walls are doubled where
    overlapping submaps disagree. Diagnostic: the common bag's scans placed with the causal trajectory (Step 4
    `reconstruct`, 0.6–30 m) score F 0.225.
- **Time shift:** Step 5's best shift is +0.08 s (quad-easy) and +0.16 s (reg-1) for the causal trajectory, but the
  curves are flat (quad-easy 0.335 → 0.336 m at +0.10 s; reg-1 0.353 → 0.338 m at +0.15 s). The final
  trajectories, with the same stamps, give −0.03 / −0.04 s: not a timing error.
