# R2LIVE: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-r2live`, pinned at `e719ca2` (a fork of hku-mars/r2live with no own commits; upstream
frozen since 2021). ROS Melodic / Ubuntu 18.04, following upstream's `docker/Dockerfile`.
Inspection and plan: `notes/21-r2live-plan.md` (git-ignored).

## Summary

R2LIVE is the predecessor of r3live: **FAST-LIO v1** (LiDAR-inertial ESIKF, ikd-tree) and **VINS-Mono**
(sliding-window VIO) in one process, sharing one state. Its LiDAR-IMU handling is the same as r3live's:
- the LiDAR→IMU offset is a compile-time constant, translation only;
- the IMU init assumes a z-up IMU.

It needs:
- **two small source patches**: the r3live `Lidar_offset_to_IMU` patch, and the Coco-LIC Mid-360 tag `sed` for
  BUNKER;
- **one build flag**, `SOPHUS_DISABLE_ENSURES`: without it, a numerical check in the bundled Sophus aborts the
  VIO (see Build).

Everything else is configuration.

How the camera enters the state (`estimator_node.cpp` `process()`):
1. The IMU is preintegrated from the last LIO update to the image time.
2. An ESIKF camera update is computed. It is then reverted (`g_lio_state = state_before_esikf`), so it only
   affects the covariance and `/r2live/odometry`.
3. VINS's sliding-window optimization runs, with LiDAR prior factors (`LiDAR_prior_factor_15`).
4. Its pose replaces the shared state when the two agree within 0.2 m / 2°. This starts `lidar_drag_cam_tim` =
   10 s after VINS has initialised.

Until VINS initialises (visual SfM), R2LIVE is plain FAST-LIO v1.

LiDAR and camera updates run strictly in time order: once images arrive, a scan waits for the image before
its end time.

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/os_cloud_node/points` → remapped onto the hard-coded `/os1_cloud_node/points`; `lidar_type 3` (OUST64), `N_SCANS 128` | `/lvio/livox/lidar` (livox_ros_driver/CustomMsg) → remapped onto `/livox/lidar`; `lidar_type 1`, `N_SCANS 4` |
| IMU | `/os_cloud_node/imu` (100 Hz, m/s²): `imu_topic` in camera.yaml + a remap of the LIO thread's hard-coded `/livox/imu`; `acc_mul_G 0` | `/livox/imu` (200 Hz, g): the hard-coded topic; `acc_mul_G 1` |
| Camera | `/alphasense_driver_ros/cam0/compressed` (30 Hz fisheye) → `image_transport republish` → `KANNALA_BRANDT` | `/lvio/d455_rect/compressed` (15 Hz, rectified) → republish → `PINHOLE` 640×480 |
| Rate | the feature tracker's own throttle, `freq: 10` (shipped) | the same |

Why these choices:
- **IMU, COCO: the Ouster IMU is forced**, for the same reasons as r3live. `Lidar_offset_to_IMU` has no rotation,
  and the Alphasense IMU is rotated about 180° from the LiDAR. Init fixes `gravity = (0,0,9.805)`, `rot_end = I`
  (`IMU_Processing.cpp:96-97`), which needs a z-up IMU, and the Alphasense IMU is z-down.
- **Camera, COCO: the raw fisheye** (user decision, 2026-12-05). VINS-Mono's camodocal models it natively
  (`KANNALA_BRANDT`, the same as our LVI-SAM COCO setup, which uses the same tracker code). Past the tracker the
  estimator only uses normalized coordinates. `fisheye: 0`: R2LIVE ships no `config/fisheye_mask.jpg`, and COCO images
  have no circular border.
- **Rate**: native rates in. The tracker publishes at `freq: 10` and handles the decimation itself.

## Source patches (Dockerfile; the build fails if they do not apply)

1. `lvio/patch_r2live.py` (`src/fast_lio/include/common_lib.h:58`): `Lidar_offset_to_IMU` (shipped: the Avia
   value `0.04165, 0.02326, -0.0284`) is read from `LVIO_LIDAR_OFFSET_TO_IMU`. Each launch file sets it on the
   `r2live` node; the default is the COCO value. It is the same patch as r3live's. Semantics:
   `p_imu = p_lidar + Lidar_offset_to_IMU`.
   - COCO: `-0.006253 0.011775 -0.007645` (os_sensor origin in os_imu, Ouster metadata).
   - BUNKER: `-0.011 -0.02329 0.04412` (LiDAR origin in the Livox IMU frame).
2. One `sed` line in `src/fast_lio/feature_extract.cpp` `horizon_handler`. It keeps
   `(tag & 0x30) == 0x10` **or `0x00`**.
   - Measured on reg-1 (50 scans): 99.5 % of the Mid-360 points carry `0x00`, so without the patch 0.5 % remain.
   - It is the same change as Coco-LIC's. The Ouster path is not affected.

## Build (Dockerfile)

- **livox_ros_driver v2.6.0 is built in its own workspace** (`/opt/livox_build/ws_livox`), as in upstream's
  Dockerfile, and the r2live workspace extends it. r2live's `package.xml` does not declare the driver, so in a
  shared workspace `catkin_make` configured r2live first and failed (`Could NOT find livox_ros_driver`).
- `catkin_make r2live_generate_messages_cpp` runs first. The executables include the generated
  `r2live/{Pose6D,States}.h` without a CMake dependency on them.
- **Build flag `-DSOPHUS_DISABLE_ENSURES`** (Sophus's own switch; no source change). It is needed to run.
  - R2LIVE's bundled Sophus (`src/tools/r2live_sophus`) keeps its checks on in release builds.
  - `SO3(const Matrix3d&)` aborts when `‖R·Rᵀ − I‖_F ≥ 1e-10`.
  - VINS's marginalization (`estimator_optimization.cpp:263-302`) builds `SO3` from products of accumulated
    rotation matrices, which drift past that tolerance. On reg-1, r2live aborted 3 s after the VIO started
    ("R is not orthogonal", entries off by 3e-11).
  - With the flag, the same rotation is used without the check. No upstream issue reports this.

## Configuration

- `config/lio_config.yaml`, `config/bunker/lio_config.yaml`: the shipped `lio_config.yaml`, changing only
  `lidar_type` and `N_SCANS`.
  - `blind 0.1` applies to the xy-range²: points within about 0.32 m horizontally are dropped.
  - Other shipped values: `point_step 3`, `using_raw_point 1`, filters 0.4 m, `max_iteration 4`.
- `config/camera.yaml`, `config/bunker/camera.yaml`: the shipped `filr_cam.yaml`, changing only `imu_topic`,
  the camera model and intrinsics, `extrinsicRotation/Translation` (imu^R_cam, imu^T_cam = the camera pose in
  the IMU frame) and, on BUNKER, `td`.
  - COCO: KANNALA_BRANDT, `mu 352.779 mv 354.609 u0 359.035 v0 260.546`, `k2..k5 = -0.04217 -0.00413 0.00179 -0.00063`.
    The extrinsic is T_osimu_cam0, identical to r3live's `camera_ext_R/t`; it was re-derived from LVI-SAM's chain
    and agrees to 1e-6.
    `td 0.0` as shipped: cam0 and the Ouster IMU differ by a few ms, less than one IMU sample, and
    `estimate_td: 1` (shipped) estimates the offset online.
  - BUNKER: PINHOLE `fx 381.93 fy 381.16 cx 325.59 cy 239.48`, no distortion. T_imu_camera is identical to r3live
    BUNKER's `camera_ext_R/t`. `td -0.03` (camera stamp − 0.03 s = IMU time).
  - Shipped and kept: `estimate_extrinsic 0`, `estimate_td 1`, `max_cnt 400`, `min_dist 40`, `freq 10`,
    `F_threshold 1.0`, `equalize 1`, IMU noise `0.1 / 0.01 / 0.001 / 2e-5`, `g_norm 9.805`.
- Launch files (`config/r2live.launch`, `config/bunker/r2live.launch`) are based on `demo.launch`.
  - Shipped and kept: `lidar_drag_cam_tim 10`, `if_lidar_start_first 1`, `if_write_to_bag 0`, `if_dump_log 0`.
  - `acc_mul_G` is set per dataset.
  - RViz uses the shipped `vins_rviz_config.rviz`.
- Shipped quirk, not changed: the yaml key `m_long_rang_pt_dis: 500` does not match the code's `long_rang_pt_dis`,
  so the effective value is the default, 50 m. `cube_side_length 1e9` means the map is never trimmed.

## Known limitation (shipped, kept)

**There is no motion compensation on COCO.** The Ouster handler (`oust64_handler`) reads the cloud into
`PointXYZINormal`, so the per-point time (`curvature`) stays 0 and the Ouster `t` field is ignored. The scan
is then treated as captured at its header stamp (scan start on NC). r3live's newer front end reads `t`;
R2LIVE's does not. User decision (2026-12-05): keep as shipped. The Livox handler uses `offset_time`, so
BUNKER is deskewed.

## Outputs

| What | Where |
| --- | --- |
| Trajectory | `/aft_mapped_to_init` (nav_msgs/Odometry): the IMU pose after each LiDAR update, stamped `ros::Time::now()` (`fast_lio.hpp:1496`) |
| Map | `/cloud_registered`: the dense scan (every 3rd raw point) in world, x y z intensity, stamped `lidar_end_time` |
| Diagnostic | `/r2live/odometry`: camera rate, image time; position after the camera ESIKF, orientation of the LIO state (mixed); recorded, not exported |

- Nothing is saved on shutdown, and no GUI window opens (`SHOW_UNDISTORTION 0`).
- `vins_result_no_loop.csv` is written to `/` in the container (`output_path` is not set). It holds VINS-frame
  positions with the LIO rotation: not a usable trajectory.
- `run.sh` sets `LVIO_SHUTDOWN_TIMEOUT=20`: the VIO thread is a `while(true)` with no exit.

## Results (2026-12-05; reg-1 and quad-easy, live with RViz; Steps 4–6, plus 7–8 on reg-1)

**Reported as is, not tuned** (user decision, 2026-12-05).

| Sequence | APE [m] | RPE [%] | Map P / R / F, Chamfer | VINS resets | LIO-only diagnostic APE / RPE |
| --- | ---: | ---: | --- | ---: | --- |
| reg-1 | 0.174 | 0.66 | 0.421 / 0.379 / 0.399, 0.212 m | 114 in 347 s, from 7 s on | 0.251 m / 0.74 % |
| quad-easy | **20.0** | **35.1** | – | 113 in 199 s, from ~50 s on | 0.303 m / 2.49 % |

- **Both runs are complete and real time.** Every scan is processed, with no dropped LiDAR frames.
  Publish lag: median 0.13 s on reg-1 and 0.26 s on quad-easy, stable, with no backlog.
- **LIO-only diagnostic.** The same image and config, but the camera topic is not played, so the VIO never
  starts. It is a diagnostic only, not a benchmark configuration. On quad-easy the LIO alone stays
  consistent (about 1.3 m/s, z within 3 m). With the VIO, the trajectory degrades from about 20–40 s on:
  speeds of 6–10 m/s, z down to −27 m, path 335 m instead of 267 m.
  **The VIO feedback into the shared state is what breaks quad-easy**, as with FAST-LIVO (notes/12), but much
  more strongly. On reg-1 the VIO helps somewhat, despite its resets: 0.174 m against 0.251 m without the camera.
  - The reg-1 diagnostic was exported from its own pairing of `/aft_mapped_to_init` and `/cloud_registered`
    (n-th pose with the n-th cloud stamp).
  - Step 4's check (odometry not stamped before its cloud) fails there by 4 ms. Without a camera the LIO is not
    held back, so `now()` can trail the scan stamp by `/clock` granularity (100 Hz).
  - This does not affect the real runs: there the camera queue delays the LIO, and the check passed.
- How the feedback reaches the LIO (`estimator_node.cpp`): 10 s after a VINS init, the shared state takes
  VINS's velocity and biases unconditionally (gyro bias always, accel bias if < 0.5), and its pose when it
  agrees within 0.2 m / 2°.
- **VINS keeps failing and re-initialising**, through VINS-Mono's `failureDetection`:
  - quad-easy: it is clean for the first ~47 s (one init, no failure; the 40 s smoke test showed no reset).
    Then 99 "big translation" failures (> 2 m between frames) and 5 "big IMU acc bias".
  - reg-1: from 7 s on, 55 "big translation", 30 "big IMU acc bias" (just above the 1.0 m/s² limit),
    25 "big delta_angle".
  - reg-1 starts tilted (the Livox IMU reads −0.27 g on x at rest, about 16° of pitch). R2LIVE's LIO init
    assumes a level start, which is shipped behaviour (gravity = +z, rotation = I). The IMU scale is right:
    |acc| = 1.000 g.
- Inputs checked, so the failures are not a wiring error:
  - the COCO camera extrinsic was re-derived from two independent chains;
  - the intrinsics are the same as LVI-SAM's working COCO setup;
  - the Mid-360 tag patch is verified on the data (without it, 99.5 % of points are dropped);
  - `acc_mul_G` was checked against the measured |acc|.
- Comparison (current results, same sequences):
  - reg-1 APE: r3live 0.171, SE3-LIVOM 0.050, Instant-LIVO 0.056, FAST-LIVO2 0.067.
  - quad-easy: every other algorithm is at 0.068–0.084 m, except FAST-LIVO at 0.232 m.

## Export (Step 4, `export.yaml`)

- Trajectory: as r3live. `/cloud_registered` is published just before `/aft_mapped_to_init` in the same LIO
  iteration, so the n-th pose takes the n-th cloud stamp (`lidar_end_time`). On COCO that is the scan header
  stamp, because the Ouster front end has no per-point time.
- Map: the sum of `/cloud_registered` (intensity, no colour).
- Body: COCO = Ouster IMU (os_imu); BUNKER = Livox IMU. `lidar_extrinsic` = identity + `LVIO_LIDAR_OFFSET_TO_IMU`.
