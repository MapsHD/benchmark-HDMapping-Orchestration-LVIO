# CLIC: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-clic`, pinned at `ae5ce9d` (a fork of APRIL-ZJU/clic with no own commits; code uploaded
2023-02, frozen since 2024-05). ROS Melodic / Ubuntu 18.04, as its README says (upstream ships no Dockerfile).
Analysis and plan: `notes/23-clic-plan.md` (git-ignored).

Paper: Lv, Lang et al., "Continuous-Time Fixed-Lag Smoothing for LiDAR-Inertial-Camera SLAM", IEEE/ASME T-Mech
2023. GPL-3.

## Summary

CLIC is a continuous-time LiDAR-inertial(-camera) odometry from APRIL (ZJU), the predecessor of Coco-LIC:
- a **uniform** B-spline trajectory (knots every 30 ms), fixed-lag smoothing with marginalisation and analytic
  Jacobians;
- LIO-SAM / loam_livox LiDAR features (surfels; corners optional);
- a VINS-Mono visual front end (KLT, camodocal camera models): landmark reprojection factors on the spline;
- open_vins's static IMU initialisation (gravity-aligned start, yaw removed).

It runs in `odometry_mode: 1` (LICO: LiDAR + IMU + one camera) here. Upstream ships LICO only for the LVI-SAM
dataset; its Newer College, NTU-VIRAL and Livox configs are LIO.

**Offline mode** (`mode: 1`, every shipped config): `odometry_node` reads the bag file itself, writes its TUM file
and exits. Two of our inputs do not fit that reader, so a small adapter in the container converts the common bag
first (see Run model). Besides that it needs:
- **three small source patches** (Dockerfile):
  - the NTU-VIRAL lever arm, left on in the TUM writer;
  - the Coco-LIC Mid-360 tag `sed`, for BUNKER;
  - an empty-cloud guard in a debug check that aborted reg-1;
- **two build fixes, with no source change**: the message headers are generated before the rest, and the flann
  lz4 header workaround of `r2live_melodic` is applied.

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/lvio/points_xyzirt` (Velodyne layout: `ring` u16, `time` f32 from the scan start), `is_livox: false`, `N_SCAN 128`, `Horizon_SCAN 1024` | `/lvio/livox/lidar` (livox_ros_driver/CustomMsg), `is_livox: true`, `n_scan 4` |
| IMU | `/os_cloud_node/imu` (Ouster, 100 Hz, m/s²) | `/livox/imu` (200 Hz, g → ×9.80665 by the adapter) |
| Camera | `/alphasense_driver_ros/cam0/compressed` (raw fisheye, 30 Hz) → adapter → `/alphasense_driver_ros/cam0` mono8, `KANNALA_BRANDT` | `/lvio/d455_rect/compressed` (rectified, 15 Hz) → adapter → `/lvio/d455_rect` mono8, `PINHOLE` 640×480 |
| Rate | every frame (`freq: 0`, as the shipped Newer College camera config) | every frame (the same) |

Why these choices (user decisions, 2026-12-05, notes/23 §6):
- **COCO base: the shipped Newer College config** (`ct_odometry_ncd.yaml`, NC 2020: Ouster OS1-64, Ouster IMU,
  RealSense infra1). Only `odometry_mode` 0 → 1 and the sensor facts change. Its file already has the LICO keys
  (`image_weight`, `CameraExtrinsics`, `cam_ncd.yaml`).
- **IMU, COCO: the Ouster IMU**, as that config uses. CLIC takes a full 6-DoF LiDAR/camera → IMU extrinsic and any
  IMU orientation (static init from the mean acceleration), so the Alphasense IMU would also have worked.
- **Camera, COCO: the raw fisheye**, `KANNALA_BRANDT` (camodocal), as for R2LIVE. `fisheye: 0`: CLIC ships no
  mask for this camera, and cam0 images have no circular border.
- **BUNKER base: the shipped Livox config** (`ct_odometry_livox.yaml`, Avia), which has no camera keys. The LICO keys
  are taken from the Newer College config (whose camera is a RealSense pinhole, like the D455F): `image_weight 200`,
  `add_extra_timeoffset_s 0`, `CameraExtrinsics`, and `cam_ncd.yaml` as the camera template. Missing keys would
  silently read as 0 (`yaml::GetValue`), i.e. `image_weight 0` = no visual factor.

## Run model: offline, with an input adapter

`run.sh` → `common/docker_ros1_session.sh`, `LVIO_MODE=offline`. `config/clic.launch` (BUNKER:
`config/bunker/clic.launch`) starts `odometry_node` (`required="true"`) with the launch-prefix
`/opt/lvio/clic_offline.sh` (in the image, from `lvio/`):

1. `clic_input_bag.py` writes `/tmp/clic_input/<sequence>.bag` in the container with only the topics CLIC reads:
   - the LiDAR topic, copied unchanged;
   - the IMU, copied; on BUNKER the acceleration × 9.80665;
   - the image: JPEG → `sensor_msgs/Image` mono8, on the topic name without `/compressed`.
   Headers, stamps and bag times are kept.
2. The node runs with `_bag_path:=` that bag (CLIC prefers the `~bag_path` parameter over the yaml's).
3. The bag is deleted when the node exits.

Why the adapter (both are needed to run, not tuning):
- **Images:** offline `SpinBagOnce` instantiates only `sensor_msgs/Image` (`msg_manager.cpp:207-210`); the common
  bags hold only `CompressedImage`, which CLIC would skip without a message. In LICO mode `CheckMsgIsReady` then
  waits for an image forever and no trajectory is written. CLIC's tracker converts every image to MONO8 itself
  (`feature_tracker_node.cpp:108`), so mono8 changes nothing.
- **IMU units:** CLIC assumes m/s²: gravity is fixed at `(0, 0, gravity_mag)` and the static init sets
  `accel_bias = mean − R·g` (`inertial_initializer.cpp:33,130`). There is no normalisation (Coco-LIC added
  `if_normalized` later). The Livox IMU is in g.

Size and time: BUNKER reg-1 → 2.7 GB in a few seconds. A COCO quad → about 7 GB (mostly the LiDAR).

Paths: `config_path` inside each top-level yaml is `/lvio/out/config` (the run's copy of `config/`, mounted by the
session). The sub-yamls are read from there, and the TUM file goes to `parent(config_path)/data/` =
`<output>/data/` (`odometry_manager.cpp:125`). The working directory is `<output>/logs/clic/`, so CLIC's glog files
(`FLAGS_log_dir = "./log"`) land in `logs/clic/log/`. RViz uses the shipped `launch/clic.rviz`, optional and not
`required` (upstream's is).

## Configuration

Extrinsics are the **sensor pose in the IMU frame**, `Rot` row-major (`parameter_struct.h:126`); every `Extrinsics`
block needs `time_offset`, `Trans` and `Rot`, or it is silently left at identity. Camera time:
`t = stamp + CameraExtrinsics.time_offset` (`trajectory_manager.cpp:500`); the LiDAR is the time base.

COCO (`config/ct_odometry_coco.yaml`, `config/coco/{imu,cam,lidar}.yaml`), changes to the shipped NCD files:
- `odometry_mode: 1`; `config_path`, sub-yaml names, `bag_path` (paths).
- `imu_topic: /os_cloud_node/imu` (`imu_frequency 100` unchanged).
- LiDAR `/lvio/points_xyzirt`, `N_SCAN 128`. Extrinsic os_sensor in os_imu: rotation identity,
  `(-0.006253, 0.011775, -0.007645)` (Ouster metadata `imu_to_sensor_transform`).
- Camera: `KANNALA_BRANDT` 720×540 with the Kalibr cam0 values (`coco_calibration.yaml`).
  `CameraExtrinsics` = T_osimu_cam0 of R2LIVE / r3live. `time_offset 0.0018` (Kalibr, as Coco-LIC; shipped -0.060
  was the NC 2020 RealSense).
- Shipped and kept: IMU noise, `knot_distance 0.03`, `update_every_k_knot 4`, `lidar_weight 50`,
  `image_weight 200`, `global_velocity 50`, tracker (`max_cnt 150`, `min_dist 30`, `freq 0`, `F_threshold 1`,
  `fb_threshold 2`, `keyframe_parallax 20`), feature/map parameters, `min_distance 0.2`, `max_distance 80`,
  loop closure off.

BUNKER (`config/ct_odometry_bunker.yaml`, `config/bunker/{imu,cam,lidar}.yaml`), changes to the shipped Livox
files:
- `odometry_mode: 1`; paths; `imu_frequency 200` (was 100); LICO keys from the NCD config (above).
- LiDAR `/lvio/livox/lidar`, `n_scan 4`; extrinsic = LiDAR in the Livox IMU (`bunker_calibration.yaml`).
- Camera `PINHOLE` 640×480, rectified intrinsics, no distortion. `CameraExtrinsics` = D455F colour in the Livox
  IMU (as Coco-LIC), `time_offset −0.03`.
- Shipped and kept: `bag_start 1`, IMU noise, `global_velocity 0.2`, `lidar_weight 100`, the `Livox:` block,
  leaf sizes, keyframe/map parameters, loop closure off.
- **`use_corner_feature: true` → `false`**, needed to run (user decision, 2026-12-05). The shipped Livox config is
  the only one with corners on; the NCD, LVI and NTU configs, and our Coco-LIC BUNKER config, use `false`.
  - The Avia-tuned Livox extractor finds few corners on the Mid-360: a mean of 106 per scan, against ~10,000 surf
    points.
  - Around 117–118 s of reg-1 that drops to 2–4 corners per scan, and the 120 ms segment [117.87, 117.99] s has
    none.
  - `RTPointCloudToPosCloud` then asserts in `LidarOdometry::FeatureCloudHandler` (`lidar_odometry.cpp:128`;
    asserts are on in CLIC's Release build), and the run aborts at 118 s. `SetTargetMap` has more asserts on the
    same path (`lidar_odometry.cpp:475`).
  - With corners off, the corner path is never entered. It would need several source guards to keep it.

## Source patches (Dockerfile; the build fails if they do not apply)

1. **TUM writer** (`src/spline/trajectory.cpp:130`): `Trajectory::ToTUMTxt` adds
   `R·(−0.293656, −0.012288, −0.273095)` to every position: the NTU-VIRAL Leica prism lever arm. Its own comment
   says "uncomment this line for VIRAL dataset", but it is left on, so every saved position would be off by
   ~0.40 m in the body frame. Commented out; the file then holds the IMU pose. (Coco-LIC turned the same line into
   the `is_evo_viral` flag, which we set to false.)
2. **Livox tags** (`src/lidar_odometry/livox_feature_extraction.cpp:90,167`): only `tag & 0x30 == 0x10` (Avia
   "return 1") was kept; Mid-360 points mostly carry 0x00 (~95 % on reg-1), so both are accepted, as in Coco-LIC
   and R2LIVE. The Ouster path (COCO) is not affected.
3. **Empty cloud in a debug check** (`src/estimator/msg_manager.h:81-83`).
   - What it does: `NextMsgs::CheckData` only prints, but it calls `GetCloudMaxTime` on the surf, corner and raw
     clouds of the next 120 ms segment. That function asserts on an empty cloud.
   - Why it fires: a segment can end with a thin slice of a scan that has no surf points. reg-1 aborted at 118 s
     (SIGABRT; gdb: `CheckData` ← `ProcessLiDARData`, `odometry_manager.cpp:301`).
   - The patch: an empty cloud now counts as "max time = the segment's", so nothing is printed. The clouds
     themselves are not changed.

## Build (Dockerfile)

- Ubuntu 18.04, ROS Melodic desktop-full, Ceres 1.14.0 (README), yaml-cpp, glog. Livox-SDK v2.3.0 and
  `livox_ros_driver` v2.6.0 in the same workspace (README), as in `r2live_melodic`.
- `catkin_make` in two steps: `clic_generate_messages_cpp livox_ros_driver_generate_messages_cpp` first. CLIC's
  executables include `clic/feature_cloud.h` and `livox_ros_driver/CustomMsg.h` without a CMake dependency on
  them.
- flann's bundled `lz4.h` / `lz4hc.h` are replaced by links to the system headers, as in `r2live_melodic` (and
  upstream r2live's Dockerfile). Without it, the first build failed with `conflicting declaration LZ4_stream_t` in
  `recovery_vlp16_timestamp.cpp` (flann's and rosbag's lz4 in one translation unit).
- `package.xml` lists `ov_core` (open_vins), which CMake never looks for; `rosdep install` is not run.
- The adapter (`lvio/clic_input_bag.py`, `lvio/clic_offline.sh`) is copied to `/opt/lvio/`. It uses the image's
  Python 2.7 rosbag, OpenCV 3.2 and numpy.

## Outputs

| What | Where |
| --- | --- |
| Trajectory | TUM `<output>/data/<sequence>_LIC_30_4_odom_NNNN.txt` (NNNN = last 4 digits of the wall clock): the IMU pose every 10 ms along the spline, absolute stamps, positions and quaternions to 5 decimals |
| Map | not saved; only RViz topics |
| Logs | `logs/launch.log` (stdout), `logs/clic/log/` (glog) |

## Export (Step 4, `export.yaml`)

- Trajectory: `data/*_odom_*.txt` (`tum_file`). Body: Ouster IMU (COCO) / Livox IMU (BUNKER). World: gravity
  aligned, first yaw removed.
- Map: CLIC saves none, so Step 4 rebuilds one, as for Coco-LIC, and marks it `reconstructed`: every point of the
  common bag's `/lvio/points_xyzirt`, at header + `time`, placed with the interpolated trajectory and
  `lidar0.Extrinsics`; range filter `VLP16` / `Livox` `min_distance` – `max_distance`.

## Results

2026-12-05, one run per sequence with the configuration above, reported as is (not tuned). Step 5 errors, after
the SE(3) alignment:

| Sequence | APE RMSE [m] | RPE [%] | Rotation RMSE [°] | Coverage | Run time |
| --- | ---: | ---: | ---: | ---: | --- |
| quad-easy | 0.068 | 1.34 | 0.83 | 99.6 % | 174 s for 198 s of data |
| reg-1 | 35.56 | 36.85 | 61.0 | 99.9 % | 206 s for 345 s of data |

**quad-easy.** It is level with the best runs (COIN-LIO, RI-LIO and Coco-LIC also get 0.068 m), and has the
lowest rotation error of all algorithms. The visual factor is active for the whole run.

**reg-1: it diverges in the last 12 s.** Until about 333 s it is plausible but about 1 m off: cut at 333 s
(96 % of the ground truth; a diagnostic, not a result), APE is 0.975 m. Other algorithms get 0.05–0.54 m here,
except FAST-LIVO (1.05 m). Then, from the glog:
1. **314–322 s:** the visual factor uses 30–90 landmarks per update (run median 37).
2. **323–333 s:** this falls to 2–50, then 6–16, then 1–5. Over 331–333 s, the final cost of the LIO update rises
   from ~1e4 to 3.7e5 (run median 8.2e3). Similar dips had happened before and it recovered: at 305–311 s there
   were 1–46 landmarks per update and costs up to 9.5e4.
   - LiDAR correspondences stay at ~1,300 per scan, so the LiDAR input is fine.
   - The gyro z bias climbs to 0.1 rad/s.
3. **From 333.15 s:** no landmarks are used. The cost stays at 1–3e5.
4. **At 334.9 s:** the IMU-propagated pose leaves the map. There are 0 LiDAR correspondences ("input empty data",
   104 warnings), and from then on it is IMU only. The trajectory ends 280 m below the start.

The motion is ordinary at that point (ground truth: 0.8 m/s, turns of at most 18°/s).

**Diagnostic, LIO only** (`odometry_mode: 0`, everything else the same; run in scratch, not a result):
- APE 1.594 m, RPE 2.21 %, with no divergence.
- It drifts in z: −7.2 m by the end. The LICO run stays within ~0.5 m in z until 333 s.

So on reg-1 the visual factor helps for most of the run, and is implicated in the final blow-up.

**Map (reg-1, Steps 7–8).** The map rebuilt from the scans gets F-score 0.004 (precision 0.002, recall 0.007), with
Step 7 fit RMSE 35.5 m. The scans placed along the diverged end (about 260 m off) dominate it, so it says nothing
about the first 333 s.
