# SR-LIVO: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-sr_livo`, pinned at `97a2666` (a fork of ZikangYuan/sr_livo with no own commits; last upstream
commit 2025-02-21). ROS Noetic / Ubuntu 20.04 (README: "Have Tested On" Ubuntu 20.04, Ceres 1.14; upstream ships no
Dockerfile). Paper: Yuan et al., RA-L 2024. Analysis and plan: `notes/25-sr-livo-plan.md` (git-ignored).

## Summary

SR-LIVO is built on R3LIVE's framework, with SR-LIO's **sweep reconstruction** and a CT-ICP-style voxel map. One
node, `livo_node`, single-threaded.
- **Sweeps are cut at image times.** The LiDAR points go into one time-ordered queue. Each image closes a sweep:
  the points since the previous cut (`getMeasurements`, `lioOptimization.cpp:666-784`). If images are more than
  1.5 × `1/SCAN_RATE` apart, camera-less sweeps of `1/SCAN_RATE` are inserted. So **the image rate sets the sweep
  length** (below).
- **LIO:** an ESIKF over the IMU state (gravity on S2), with point-to-plane ICP against the voxel map, at the end of
  each sweep.
- **Vision does not change the pose.** Two vision ESIKFs (PnP on tracked map points, then photometric) update
  only the camera's own parameters: the IMU↔camera extrinsic, `fx fy cx cy` and a time offset
  (`updateCameraParameters`, `imageProcessing.cpp:382-400, 554-565`). These carry over to the next frame and colour
  the map.
  - This is the paper's design: the states at image times come "from the more reliable LIO module instead of the
    hypersensitive VIO module" (README).
  - The camera is still required: with no images there are no sweeps and no output, and the image stamps are where
    the trajectory is estimated.

It needs **no source patches**. The LVIO benchmark adds, without changing SR-LIVO:
- a build-order fix (livox_ros_driver message headers first);
- on BUNKER, a ×9.80665 relay for the Livox acceleration (g → m/s²);
- on COCO, a frame drop to 10 Hz.

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/os_cloud_node/points` (original Ouster, `t` u32 ns, `ring` u8), `lidar_type 3` (its Ouster reader), `time_unit 3` | `/lvio/points_xyzirt` (Velodyne layout, `time` f32 s, `ring` u16, sorted by time), `lidar_type 2` (its Velodyne reader), `time_unit 0` |
| IMU | `/alphasense_driver_ros/imu` (200 Hz, m/s²) | `/livox/imu` (200 Hz, g) → ×9.80665 relay → `/lvio/imu/data` |
| Camera | `/lvio/cam0_rect/compressed` (rectified pinhole, 30 Hz) → `topic_tools drop 2 3` → `/lvio/cam0_rect_10hz/compressed` | `/lvio/d455_rect/compressed` (rectified pinhole, 15 Hz, all frames) |
| Sweep length | 100 ms: one Ouster revolution | 67 ms |

Why these choices (user decisions, 2026-12-05, notes/25 §7):
- **Base config: the shipped `r3live_compressed.yaml`** for both datasets. Its README prescribes it for bags with
  `CompressedImage`, and its dataset is handheld, like both of ours. Only sensor facts change.
  - `ntu.yaml` (its Ouster config) has the same odometry and ICP settings, except `motion_compensation`. Its other
    differences (`blind 4` m, `SCAN_RATE 20`) are for the NTU VIRAL drone.
- **LiDAR readers that need no patch:**
  - COCO: the original Ouster cloud, which has exactly its `ouster_ros::Point` layout (the authors' Ouster path, as
    `ntu.yaml`).
  - BUNKER: XYZIRT through its Velodyne reader. Its Livox reader is R3LIVE's, which keeps only points with
    `x > 0.7 m` (in front of the Avia) and would drop the back half of the 360° Mid-360. Our r3live patches that
    filter; here the XYZIRT input avoids it.
- **COCO IMU: the Alphasense** (200 Hz). It is Kalibr's reference for cam0, whose extrinsic the vision side
  refines, and SR-LIVO takes a full LiDAR↔IMU rotation.
- **Image rate = sweep length.**
  - COCO 10 Hz (keep 1 of 3): each sweep is one full Ouster revolution, as in the authors' Ouster setup (NTU
    VIRAL: 10 Hz camera). At 30 Hz each sweep would be a 120° wedge, and one thread would have to process 30
    sweeps with images per second (~30 ms each on the authors' i7).
  - BUNKER 15 Hz (all frames), as the base config's R3LIVE dataset (Livox + 15 Hz camera).

## Run model

Play mode. `run.sh` → `common/docker_ros1_session.sh`, with `config/sr_livo.launch` (BUNKER:
`config/bunker/sr_livo.launch`), based on the shipped `livo_r3live_compressed.launch`:
- the run's config copy loaded with `rosparam`; `output_path` = the output dir; `debug_output 0` (as shipped);
- `livo_node` (`required="true"`);
- COCO: the `topic_tools drop` node; BUNKER: the IMU relay;
- optional RViz with its `rviz_cfg/visualization.rviz`.

Recorded: `/Odometry_after_opt`, `/path`. Result glob: `pose.txt`.

**Shutdown.** On SIGINT, `main` saves `rgb_map.pcd` and then waits forever in `join()`: the colour-map thread is
`while (1)` (`lioOptimization.cpp:1251`). roslaunch then escalates to SIGTERM after its SIGINT timeout, which the
session sets to `LVIO_SHUTDOWN_TIMEOUT`. `run.sh` sets it to 60 s (default 180 s), enough for the map save.

The IMU relay is our LVI-SAM's `lvio_imu_virtual_frame.py` (copied to `lvio/`), run with an identity rotation, so it
only scales the acceleration. SR-LIVO uses the acceleration raw with `|g|` = `gravity_acc` (9.81) in
`eskfEstimator::predict`. Unlike FAST-LIO, it does not rescale by `G / |mean acc|`. The image has
`python-is-python3`, so the script's `#!/usr/bin/env python` works on Noetic.

## Configuration

`config/sr_livo.yaml` (COCO) and `config/bunker/sr_livo.yaml` = the shipped `r3live_compressed.yaml` with these
changes:

| Key | COCO | BUNKER |
| --- | --- | --- |
| `lidar_topic` / `imu_topic` / `image_topic` | see Inputs | see Inputs |
| `lidar_type`, `N_SCANS`, `time_unit` | 3, 128, 3 (ns) | 2, 4, 0 (s) |
| `image_width` × `image_height` | 720 × 540 | 640 × 480 |
| `camera_intrinsic` (fx, fy, cx, cy) | 272.29, 273.70, 357.52, 255.50 | 381.93, 381.16, 325.59, 239.48 |
| `camera_dist_coeffs` | 0 (rectified) | 0 (rectified) |
| `extrinsic_R/t_imu_lidar` | os_sensor in the Alphasense IMU (FAST-LIVO2 `coco.yaml`) | identity, `(-0.011, -0.02329, 0.04412)` (Mid-360 manual) |
| `extrinsic_R/t_imu_camera` | cam0 in the Alphasense IMU (Kalibr, as Coco-LIC) | D455F colour optical in the Livox IMU (as lviorf / CLIC) |

Extrinsic semantics: `p_imu = R_imu_lidar · p_lidar + t_imu_lidar` (`utility.cpp:317`); the camera pose in the IMU
is `(R_imu_camera, t_imu_camera)` (`lioOptimization.cpp:1073-1074`). The vision side refines the camera extrinsic
online, starting from these values.

Shipped and kept (both datasets):
- `point_filter_num 4`, `blind 0.1`, `SCAN_RATE 10` (= our LiDARs), `gravity_acc 9.81`, IMU noise;
- odometry, ICP and map options, including `motion_compensation IMU` and `pub_point_minimum_views 3`.

The camera time offsets (COCO 0.0018 s, BUNKER −0.03 s) have no setting: SR-LIVO has no such parameter. Its
vision ESIKF estimates a time offset per frame (`time_td`), as r3live estimates its own.

Read but unused by the code: `fov_degree`, `det_range`, `extrinsic_enable`, `time_sync_en`. The yaml key
`max_dist_to_plane_ct_icp` is read as `max_dist_to_plane_icp` (default 0.3, the same value).

## Build (Dockerfile)

- Ubuntu 20.04 + ROS Noetic desktop-full.
- From apt: Eigen 3.3.7, PCL 1.10, OpenCV 4.2, Ceres 1.14 (its tested versions).
- Livox-SDK and `livox_ros_driver`, as Omni-LIVO.
- `catkin_make`, with `livox_ros_driver_generate_messages_cpp` first: SR-LIVO's package does not declare the
  dependency, so a parallel build could compile `livo_node` before `CustomMsg.h` exists.

## Outputs

In the output dir (`output_path`):
- `pose.txt`: TUM, the IMU pose of each sweep (stamp = sweep end = image time), world `camera_init` (the first IMU
  frame; gravity is estimated in it, not levelled). Written as frames leave its 2-frame window, so the last 2 are
  missing.
- `velocity.txt`, `bias.txt`: per frame, after initialisation.
- `rgb_map.pcd` (on shutdown): the colour map's points rendered in at least 3 images. The colour map keeps points
  ≥ 1 cm apart, up to 100 per 0.1 m voxel.

## Export (Step 4, `export.yaml`)

- Trajectory: `pose.txt` (`tum_file`). `/Odometry_after_opt` carries the same poses and stamps.
- Map: `rgb_map.pcd`, attribute `rgb`: **only points inside the camera's view**, as FAST-LIVO2 / FAST-LIVO /
  Instant-LIVO / Omni-LIVO.
- Frames: world `camera_init`; body = the Alphasense IMU (BUNKER: the Livox IMU). `lidar_extrinsic` is read from the
  run's config copy.

## Results

2026-12-05, one live run per sequence (RViz on) with the configuration above, reported as is (not tuned). Step 5
errors, after the SE(3) alignment:

| Sequence | APE RMSE [m] | RPE [%] | Rotation RMSE [°] | Coverage |
| --- | ---: | ---: | ---: | ---: |
| quad-easy | 0.067 | 1.35 | 0.85 | 98.4 % |
| reg-1 | 319.1 | 513.4 | 66.6 | 99.9 % |

**The image, configuration and pipeline work:** the image built on the first try, both runs complete, and both
outputs (`pose.txt`, `rgb_map.pcd`) export.
- IMU initialisation takes its 3 s (`MIN_INI_TIME`): the first pose comes ~3 s after the bag start, hence quad-easy's
  98.4 % coverage.
- reg-1's gravity estimate is right: `|g|` 9.81 m/s² (so the ×9.80665 relay works) and a 15.2° tilt; the Mid-360
  starts pitched 15.7°.
- **Deterministic:** a headless repeat of reg-1 gave the same 5160 poses with the same stamps, 0.0000 m apart. The
  vision side does not feed the pose, and its ICP sampling uses a fixed seed.

**quad-easy:** APE 0.067 m, numerically the lowest of the benchmark. It is within 1 mm of RI-LIO, COIN-LIO, r3live
and Coco-LIC (0.0675–0.0680 m). The vision side's PnP succeeded on every frame.

**reg-1:** it tracks well, then its translation runs away.
- Aligned on the first 60 s of ground truth, the horizontal error stays under 1.7 m (mostly under 1 m) up to 260 s
  of ground-truth time (277 s from its first pose). FAST-LIVO2 stays under 0.1 m there.
- From ~286 s (its time) the rotation still follows the ground truth (per-second turns match), but the translation
  over-runs: 0.7 → 1.2 → 3.7 → 9 m per second while the robot drives at 0.7 m/s. The first step above 3 m/s is at
  292 s, and it ends ~1.7 km off.
- That is the pattern of a stretch where scan matching does not constrain translation, so the IMU-integrated
  velocity goes unchecked. By design, its vision side cannot help: it never updates the pose.
- Checked: no LiDAR scans were dropped (longest gap between poses 0.07 s). A 67 ms Mid-360 sweep covers all 360° of
  azimuth (measured on reg-1), so the 15 Hz sweep length is not the cause.
- The vision side's PnP failed on 624 of 5160 frames ("Remove_outlier_using_ransac_pnp error"), which skips only
  that frame's camera-parameter update.

**Map (reg-1, Steps 7–8):** F-score 0.000, Step 7 fit RMSE 319.3 m. `rgb_map.pcd` has 1.6 M points (quad-easy:
16.9 M), placed along the broken trajectory.

**Shutdown:** the map save took 12–14 s (from the last `pose.txt` line to the PCD's timestamp); the PCD sizes match
their headers. roslaunch then escalated to SIGTERM at the 60 s timeout, as planned.
