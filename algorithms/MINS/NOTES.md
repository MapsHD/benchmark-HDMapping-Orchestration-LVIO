# MINS: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-MINS`, pinned at `62e1b04` (2026-11-19). This is the same commit as upstream rpng/MINS
`master`; the fork has no commits of its own.
- Upstream is actively maintained, with CI for Melodic, Noetic, ROS 2 and ROS-free builds.
- ROS Noetic / Ubuntu 20.04, built as the fork's `Dockerfile_noetic_20_04`. GPL-3.
- Analysis and plan: `notes/32-mins-plan.md` (git-ignored).

## Summary

MINS ("Multisensor-aided Inertial Navigation System", RPNG, JFR 2025) is an OpenVINS-based MSCKF filter. It can
fuse IMU, wheel, cameras, GNSS and LiDARs. The authors' real data is the KAIST urban car: 2× VLP-16, a stereo
camera, IMU, wheel encoders and GPS.
- **IMU:** propagation, with stochastic clones at 20 Hz (`clone_freq`). A polynomial over the clones gives the
  pose at any sensor time, so asynchronous sensors can update.
- **Camera:** OpenVINS KLT front end, MSCKF features (no SLAM features in `kaist_LC`), online intrinsics.
- **LiDAR:** each scan is downsampled and matched point-to-plane against an ikd-tree map. The map is held in a
  cloned "map frame" and decays after 30 s / 30 m: a local map.
- No deskewing in any shipped config, and no loop closure.

Camera and LiDAR update the same filter state: tightly coupled LiDAR-inertial-visual.

It needs **no source patches**. The LVIO benchmark adds, without changing MINS:
- a launch-prefix that writes `trajectory_tum.txt`, the TUM columns of MINS's trajectory file, after the run;
- on BUNKER, a temporary input bag with the Livox acceleration scaled from g to m/s².

## Setting

MINS ships configs for KAIST (`kaist_LC`, `kaist_L`, `kaist_C`), EuRoC, TUM-VI and its simulator. Only
`kaist_LC` uses both camera and LiDAR, and it is the only real-data config with a LiDAR.

The authors' CI runs the paper's sensor subsets on KAIST in a fixed way: it takes the config the paper used and
switches the absent sensors off (`enabled: false`). We do the same, on both datasets:
- **`kaist_LC` with wheel and GNSS off:** there are no wheel encoders or GNSS in our data.
- **Mono:** `max_n` 1, `use_stereo` false. There is one camera; COCO's cam1 is not in the common bag.
- **One LiDAR:** `max_n` 1.
- **Sensor facts:** topics, intrinsics, distortion model, extrinsics, time offsets.
- **`imu_thresh`:** see Initialisation; the only non-sensor change.
- Everything else as shipped: IMU noise, gravity 9.81, LiDAR ranges and voxel sizes, map decay, tracker
  settings, `downsample` (half-resolution images), online camera intrinsics.

## Initialisation

With the wheel off, MINS initialises from the IMU alone (`I_Initializer`, OpenVINS's static initialiser). It needs:
- the acceleration std over the newest 2 s ≥ `imu_thresh` (a "jerk"), and
- the std over the 2 s before ≤ `imu_thresh` (still).

On KAIST the wheel initialises, so `kaist_LC`'s `imu_thresh` 0.1 is never used there. On our data it never
triggers: at rest, the COCO Alphasense IMU has std 0.15 m/s² and the Livox IMU 0.25 m/s² (×9.80665).

MINS's exact test over the whole bags (notes/32 §4) gives the first initialisation, from bag start:

| `imu_thresh` (shipped in) | quad-easy (GT from +0.16 s) | reg-1 (GT from +20.0 s) |
| --- | --- | --- |
| 0.1 (`kaist`) | never | never |
| 0.20 (`tum_vi`, handheld) | +4.0 s | never |
| 0.5 (`simulation`) | +4.0 s | +4.0 s |
| 1.5 (`euroc_mav`) | +12.3 s | +188 s |

Used:
- **COCO 0.20:** the authors' handheld (TUM-VI) value.
- **BUNKER 0.5:** the smallest shipped value above the Livox IMU's at-rest noise. No shipped real-data value
  initialises reg-1 before +188 s.

On quad-easy, any value from 0.20 to 0.5 initialises at the same moment from the same still window.

## Inputs

| | COCO | BUNKER |
| --- | --- | --- |
| IMU | `/alphasense_driver_ros/imu`, 200 Hz | `/livox/imu`, 200 Hz, × 9.80665 in a temporary bag (see Run model) |
| Camera | `/alphasense_driver_ros/cam0/compressed`: raw cam0 fisheye, 720×540, 30 Hz, `equidistant` | `/lvio/d455_rect/compressed`: D455F colour rectified, 640×480, 15 Hz, `radtan` with zero distortion |
| LiDAR | `/os_cloud_node/points`: the original Ouster cloud | `/lvio/points_xyzirt`: the Livox scans as PointCloud2 (`/livox/lidar` is a Livox CustomMsg) |

- **Camera model:** Kalibr's pinhole-equidistant (COCO cam0) is OpenVINS's `equidistant`, the model of MINS's
  TUM-VI config. The bag reader decodes `sensor_msgs/CompressedImage` itself (grayscale).
- **Extrinsics** (`notes/scripts/mins_extrinsics.py`):
  - `T_imu_cam` = the camera pose in the IMU (Kalibr `T_cam_imu` inverted on COCO; `T_lidar_camera` moved by
    `T_lidar_imu` on BUNKER).
  - `T_imu_lidar` = the LiDAR pose in the IMU. On COCO it equals FAST-LIVO2's `extrinsic_R/T`.
- **Time offsets:** MINS uses `t_imu = t_sensor + timeoffset`.
  - COCO camera: 0.0018 s (Kalibr `timeshift_cam_imu`).
  - BUNKER camera: −0.03 s (`bunker_calibration.yaml` `time_offset_s`).
  - LiDAR: 0, as shipped.

### LiDAR model

MINS reads only x, y, z, by field offset, so any PointCloud2 works; it has no ring or time model.
- **No deskew:** `raw_remove_motion_blur` is false in every shipped config. Its model also assumes a full
  organised grid (`v_angles` × `h_angles`) stamped at the scan end, which fits neither LiDAR.
- Each scan is used as one snapshot at `header.stamp + timeoffset`. Our clouds are stamped at scan start, so
  each scan's middle is 0.05 s after its stamp. Run as is.
- **Car settings, as shipped:** range 1–30 m, 2 m voxels for the scan, 0.5 m for the map, map decay 30 s / 30 m.
  reg-1 is indoor, so with 2 m voxels its scans keep few points.

## Run model: offline

The ROS 1 `subscribe` node does not work in this version. Since the ROS 2 port (6d825b6, 2024-08-07) its `main`
has only ROS 2 branches: built for ROS 1, it loads the config and exits without `ros::init`, subscribers or spin.
So MINS cannot run in play mode.

The ROS 1 `bag` node works. It is the README's "Directly reading the ros bag file" (`launch/rosbag.launch`): it
reads the bag in order, publishes for RViz and exits at the end of the bag.

The benchmark runs it in **offline mode** (like Coco-LIC, SE3-LIVOM, CLIC). The launch-prefix
`lvio/mins_offline.sh` (in `/opt/lvio`):
1. **BUNKER only:** `lvio/mins_input_bag.py` writes a temporary bag in the container (`/tmp/mins_input/`,
   removed at the end). It holds the topics MINS reads, with `/livox/imu` × 9.80665; everything else is copied
   unchanged. MINS assumes m/s² (`gravity_mag` 9.81), and the `bag` node reads the file itself, so a relay node
   could not do this.
2. Starts the node with `_sys_path_bag:=<bag>`. The ROS parameter `sys_<key>` overrides the yaml (ov_core
   `YamlParser`); the launch file sets `sys_path_trajectory` and `sys_path_timing` the same way.
3. After the node exits, writes `trajectory_tum.txt` (see Outputs).

RViz uses MINS's `launch/display.rviz`. The shipped launch file's ground-truth alignment node (ov_eval
`live_align_trajectory`) is not started.

The node runs faster than real time (MINS reports 17×): reg-1 took 32 s, quad-easy 100 s.

At exit it aborts (exit 134) with `class_loader::LibraryUnloadException` (`libcompressed_depth_image_transport.so`).
- This is image_transport's plugin unloading during static destruction, after the end of the bag.
- The trajectory is complete: every line is flushed, and the last pose is at the end of the bag.
- roslaunch still exits 0 and the run counts as ok (its result file is checked).
- The same abort also hides MINS's own exit messages if it stops early, because stdout is not flushed. Run the
  node by hand with `stdbuf -oL` to see them.

## Configuration

- `config/` is COCO and `config/bunker/` is BUNKER. Each holds `config.yaml` + `config_*.yaml`, copies of
  `config/kaist/kaist_LC/` with the changes of Setting. Every change is marked `LVIO benchmark`.
- Comments go on their own lines. OpenCV's YAML reader returns an empty value when an inline comment contains
  ": ". The first run failed that way ("invalid boolean type of []", "unable to parse all parameters").
- `config/mins.launch` and `config/bunker/mins.launch` are the shipped `launch/rosbag.launch` with our config,
  the paths, the launch-prefix and RViz.

## Build (Dockerfile)

As the fork's `Dockerfile_noetic_20_04`: ROS Noetic, perception packages, `python3-catkin-tools`, and
`catkin build` of the whole repository. Differences:
- ubuntu:20.04 + `ros-noetic-desktop-full` instead of the `ros:noetic-perception-focal` image, for RViz;
- the repository is cloned at the pinned commit. The submodule `mins_data/GroundTruths` (KAIST ground truth) is
  not fetched.

## Outputs

- `trajectory.txt`: MINS's own file, written at each new clone. Columns: `t px py pz qx qy qz qw` + 12 covariance
  entries.
  - Clones are scheduled at 20 Hz and placed on nearby measurement times. That gives 20 Hz on quad-easy and
    7.45 Hz on reg-1 (camera 15 Hz, LiDAR 10 Hz; spacing about 0.13 s, max 0.20 s).
  - The pose is the IMU state propagated to that IMU time, with all updates so far: the filter estimate.
  - q is OpenVINS's JPL q_GtoI, which is numerically the Hamilton q_ItoG. So the first 8 columns are TUM.
- `trajectory_tum.txt`: those 8 columns (`lvio/mins_offline.sh`).
- `logs/mins_timing.txt`: MINS's per-sensor timing.
- No map file: the ikd-tree map is only published (`/mins/lidar0/map`).

## Export (Step 4, `export.yaml`)

- **Trajectory:** `trajectory_tum.txt`. world = MINS's global frame (gravity-aligned at initialisation); body =
  the IMU (Alphasense / Livox IMU).
- **Map:** `reconstruct`. The common bag's `/lvio/points_xyzirt` is placed with the trajectory at each point's
  time, with the LiDAR extrinsic and range (1–30 m) of the config. Not an output of MINS: MINS itself uses each
  scan as one snapshot.
- **Extrinsics:** given as values. MINS's configs are OpenCV YAML (`%YAML:1.0`), which PyYAML does not read.

## Results

Official runs: RViz on, shipped `kaist_LC` with the changes above. 2026-12-05.

| Sequence | APE (RMSE) | max | RPE | Rot. RMSE | Coverage | Map (Step 8) |
| --- | --- | --- | --- | --- | --- | --- |
| reg-1 | **6.922 m** | 13.86 m | 22.12 % | 7.79° | 100 % (7.45 Hz) | P 0.020, R 0.120, **F 0.035**; Chamfer 1.623 m (map → FARO 2.336, FARO → map 0.911); Hausdorff 14.99 m |
| quad-easy | **1.654 m** | 2.80 m | 2.83 % | 4.44° | 98.0 % (starts 3.8 s after the GT: initialisation) | — |

- **Initialisation:** at bag +2.0 s on both, as predicted (the end of the still window).
- **Time shift:** the best shift is at the edge of the sweep (−0.20 s) on both, but the curves are flat
  (reg-1 6.90–6.94 m, quad-easy 1.64–1.68 m over ±0.2 s). The error is drift, not timing.
- **reg-1:**
  - Scale is overestimated: the path is 24 % longer than the GT at every sampling interval, so it is not jitter.
  - z wanders ±2 m on a flat floor (z RMSE 1.20 m).
  - The shipped car LiDAR settings (2 m voxels, 1–30 m) leave about 46 point-to-plane measurements per scan
    indoors.
- **quad-easy:**
  - Scale is fine: the path is 1 % short.
  - The error is mostly vertical: z RMSE 1.37 m, xy 0.92 m.
  - About 650 LiDAR measurements per scan.
- **Step 7:** fit mean 6.277 m, RMSE 6.922 m. The map is the reconstructed one (see Export).

### Diagnostics (scratch results, not the reported numbers)

Sensor switched off in the same configs (`enabled: false`). Configs restored afterwards (checksums verified).

| Variant | reg-1 | quad-easy |
| --- | --- | --- |
| shipped LVIO (reported) | 6.922 m, RPE 22.1 % | 1.654 m, RPE 2.83 % |
| camera off (LiDAR-inertial) | 8.829 m, RPE 29.2 % | 3.626 m, RPE 4.69 % |
| LiDAR off (visual-inertial) | 43.231 m, RPE 104 % | 2.463 m, RPE 11.5 % |

- The full system is better than either half on both sequences, so both our camera and our LiDAR inputs help.
- The LiDAR-inertial part is weak on its own: 3.6 m on quad-easy, where other algorithms reach about 0.07 m.
  That is MINS's LiDAR model with its shipped car settings: coarse voxels, no deskew, a decaying local map.
