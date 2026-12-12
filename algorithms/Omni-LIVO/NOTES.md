# Omni-LIVO: notes for COCO (Newer College) and BUNKER (Bunker DVI)

Repo: `mwlasiuk/mw-Omni-LIVO`, pinned at `8c7a154`. It holds the `Omni-LIVO/` catkin package (`omni_livo`,
node `fastlivo_mapping`) and its own copy of `rpg_vikit`. ROS Noetic. Paper: Cao et al., "Omni-LIVO: Robust
RGB-Colored Multi-Camera Visual-Inertial-LiDAR Odometry via Photometric Migration and ESIKF Fusion", RA-L 2026,
arXiv 2509.15673. Plan and analysis: `notes/20-omni-livo-plan.md` (git-ignored).

## Summary

Omni-LIVO is **LiDAR + IMU + N cameras**, built on FAST-LIVO2.
- It keeps FAST-LIVO2's sequential ESIKF: IMU prediction → LiDAR point-to-plane → photometric update.
- It extends the photometric update to several cameras (an `extrin_calib/cameras` list), with:
  - cross-camera patch migration;
  - adaptive per-camera covariance;
  - a FAST-LIO-style sliding local map and caps on the visual map.
- The shipped configs also hold `enable_extrinsic_calib` and other `extrinsic_calib_*` keys, but this code
  never reads them: it has no online extrinsic calibration.
- CPU only.

Benchmark rule: the repository's defaults, with only the changes needed to run on our data.
- **Source: no patches.**
- **COCO:** the shipped Newer College collection-1 config (`NCD1`), with **1 change** (the image topic).
  - It is a **single-camera** config: cam0. cam3/cam4 are prepared in it but commented out.
  - The user chose the shipped single-camera setup on 2026-12-05 (option (a) of `notes/20` §4).
- **BUNKER:** the shipped Mid-360 template plus BUNKER's sensor facts. BUNKER has one camera.

So in this benchmark Omni-LIVO always runs with **one camera**. Its multi-view parts (cross-camera migration,
per-camera weighting) are idle.

## Inputs (from the common bags)

| Dataset | LiDAR | IMU | Camera | Rate |
| --- | --- | --- | --- | --- |
| COCO | `/os_cloud_node/points` (`lidar_type 3`) | `/alphasense_driver_ros/imu` (200 Hz) | `/alphasense_driver_ros/cam0/compressed` → raw `/lvio/cam0_10hz/image_raw`, fisheye `EquidistantCamera` | 10 Hz (keep 1 of 3) |
| BUNKER | `/lvio/livox/lidar` (CustomMsg, `lidar_type 1`) | `/livox/imu` (200 Hz, g) | `/lvio/d455_rect/compressed` → raw `/lvio/d455_10hz/image_raw`, `Pinhole` | 10 Hz (drop 1 of 3) |

- **Raw images:** `img_cbk` takes `sensor_msgs/Image` only (one subscriber per camera topic), so the launch
  files republish the JPEG stream raw (`image_transport republish`).
- **Image rate:** the README says "Omni-LIVO requires 10Hz" cameras (its `scripts/cvt10hz.py` converts Hilti's
  40 Hz). So both datasets are decimated with `topic_tools drop`, as in our FAST-LIVO2 launch files.
  - With one camera there is no cross-camera phase to keep.
  - Several cameras would need stamp-synchronised decimation, because `sync_packages` wants the cameras'
    stamps within 1 ms.
- **LiDAR:**
  - the Ouster handler is FAST-LIVO2's (`t` in ns → ms);
  - the Livox handler accepts tags `0x10` and `0x00`, so the Mid-360 needs no patch;
  - it builds against the real `livox_ros_driver` package (CustomMsg), unlike FAST-LIVO2's bundled headers.
- **IMU units:** the IMU is normalised by its mean acceleration, as FAST-LIVO2, so the Livox IMU in g needs no
  scaling.

## Configuration

### COCO: `config/coco.yaml`, `config/camera_coco.yaml`, `config/omni_livo.launch`

- `coco.yaml` is upstream `config/NCD1.yaml` with **one** change: `cameras[0].img_topic` points at the 10 Hz
  raw republish.
- `camera_coco.yaml` is upstream `NCD1_cam.yaml`, unchanged. cam_0 = cam0, `EquidistantCamera`, `scale 0.5`.
  `cam_1`/`cam_2` hold the cam3/cam4 intrinsics but are not read with one camera.
- NCD1 is for Newer College multi-cam collection 1. Its cam0 intrinsics are those of our Kalibr file
  (`cam0-1/_2021-07-01-13-36-53`), and all four COCO bags are from 2021-07-01.
- The extrinsics are as shipped: `T_imu_lidar` t [−0.037, −0.008, −0.026], R = diag(1, −1, −1), and cam0
  `Rcl/Pcl`.
  - Instant-LIVO's shipped Newer College config took the same values "from Omni-LIVO NCD1.yaml".
  - They are 2–3 cm and about 0.6° off our Kalibr chain. On Instant-LIVO that cost 3 mm of APE (its NOTES).
    Not changed.
- Also as shipped: `enable_dynamic_covariance: false`, `map_sliding_en: false` (the visual map is never
  trimmed; see Results), `outlier_threshold 100` with `patch_size 4`, `blind 0.2`, `img_time_offset 0.0`.
  - NCD1's `enable_extrinsic_calib: true` has no effect: the code does not read it (see Summary).
- `omni_livo.launch` follows the shipped `mapping_NCD1.launch`: the dataset YAML is global, the camera YAML is
  private to the node, and RViz uses `Newer.rviz`.

### BUNKER: `config/bunker/omni_livo.yaml`, `config/bunker/camera.yaml`, `config/bunker/omni_livo.launch`

- `omni_livo.yaml` is upstream `config/mid360.yaml`, the authors' own rig: a Livox Mid-360 with its IMU, which
  is BUNKER's LiDAR and IMU, plus 4 × 1024×768 cameras. Lines marked `LVIO benchmark` change:
  - topics: `/lvio/livox/lidar`;
  - the camera list: the template's 4 cameras become BUNKER's one D455F camera. Its `Rcl/Pcl` are FAST-LIVO2's
    BUNKER values, and `Rci = Rcl · Rli` in `vio.cpp`, as in FAST-LIVO2. The template's comment "camera-to-LiDAR"
    is misleading: `Rcl` maps the LiDAR into the camera;
  - `img_time_offset −0.03` (estimated D455F delay, `steps/1_prepare_data/bunker_calibration.yaml`).
- The template's LiDAR→IMU extrinsic (t [−0.011, −0.02329, 0.04412], R = I) already equals BUNKER's, so it is
  unchanged.
- Everything else is the template's:
  - `scan_line 4`, `blind 0.5`, `filter_size_surf 0.5`;
  - `voxel_size 1.0`, `max_layer 2`;
  - `map_sliding_en: true` (the shipped comment: "will cause map drift, but can reduce memory usage");
  - `enable_dynamic_covariance: false`, `max_total_points 150`, `acc_cov 0.6`, `gyr_cov 0.3`.
- `camera.yaml` has the keys of upstream `mid360_cam.yaml` (cam_0 only), filled with the D455F stream that
  Step 1 rectifies to a pinhole camera: 640 × 480, no distortion.
  - `scale 1`, as the FAST-LIVO2 and Instant-LIVO BUNKER configs. The template's 0.5 is for its 1024 × 768
    cameras.
- `omni_livo.launch` follows the shipped `mapping_mid360.launch`, with RViz `mid360.rviz`.

## Docker image (`Dockerfile`)

As `../Instant-LIVO/Dockerfile`: Ubuntu 20.04, ROS Noetic desktop-full, and Sophus `a621ff` (installed to
`/usr/local`, which Omni-LIVO's CMakeLists links) with its Eigen-3.3.7 `so2.cpp` fix. Then:
- Livox-SDK and `livox_ros_driver`, as `../FAST-LIVO/Dockerfile`;
- clone the fork pinned at `8c7a154`, which includes vikit;
- `rosdep`;
- `mkdir -p Log/{result,PCD,Colmap/sparse/0}` (the code opens files there without creating them);
- `catkin_make`;
- link `Log/result` to `/lvio/out/result`. The fork's committed `Log/result/frame_pose.txt` (an old sample) is
  replaced by the link.

Built as `omni-livo_noetic` by Step 2 (6.8 GB). It compiles with warnings only.

## Run model

`run.sh` → `common/docker_ros1_session.sh`, play mode, per dataset. It records `/aft_mapped_to_init` and
`/cloud_registered`.

## Outputs and export (`export.yaml`)

- **Trajectory:** Omni-LIVO's own TUM file, `result/frame_pose.txt` (the shipped `evo/seq_name` of both
  configs).
  - It holds the IMU pose after each LIO update, stamped with the update time (the image time in LIVO mode),
    as FAST-LIVO2 (`LIVMapper.cpp:486-503`).
  - Body: Alphasense IMU (COCO) or Livox IMU (BUNKER). `lidar_extrinsic` is read from the run's config copy.
  - `/aft_mapped_to_init` is recorded too, but it is stamped `ros::Time::now()` (`LIVMapper.cpp:1327`).
- **Map:** the sum of `/cloud_registered`. In LIVO mode that is the VIO step's points inside the camera's view,
  coloured from the image (`handleVIO` → `publish_frame_world`), as FAST-LIVO2.

## Results so far

2026-12-05: live runs with RViz of reg-1 and quad-easy, Omni-LIVO only, then Steps 4–8 for it (the map steps
on reg-1 only). Both runs end cleanly, with a 10 Hz trajectory covering 99.9 % of the ground truth.

| Sequence | APE [m] | APE rot [deg] | RPE [%] | Map F-score | Chamfer [m] | Instant-LIVO APE [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| reg-1 | 0.071 | 0.84 | 0.51 | 0.509 | 0.353 | 0.056 |
| quad-easy | 0.071 | 0.87 | 1.38 | – | – | 0.084 |

On reg-1 the overlap rate shows 14.9 Hz: it is the median spacing of the stamps, and keeping 2 of every 3
frames of a 15 Hz stream gives uneven gaps. Instant-LIVO's native 15 Hz shows 15.0 the same way.

**Visual update.** The log does not print the number of visual points selected per frame, so the time of
`computeJacobianAndUpdateEKF` is used as a stand-in for it.
- **reg-1:** the update runs on every frame (about 0.4 ms per frame, the same from start to end). The sparse
  visual map stays near 1k points (`map_sliding_en: true`).
- **quad-easy:** the update runs fully for about the first 30 s, then fades out.
  - From about 125 s almost no frame has a visual update; a few frames have one again near the end.
  - So most of quad-easy runs as LiDAR-inertial only.
  - The visual map grows without limit to 72k points.
- **Why**, all in shipped code and shipped NCD1 values:
  1. `generateVisualMapPoints` adds new visual points only in grid cells where no existing map point projects
     (`grid_num == TYPE_MAP`, `vio.cpp:1431`).
  2. In `retrieveFromVisualSparseMap`, an old point claims its cell before the photometric check, and can then
     fail `error > outlier_threshold · patch_size²`: 100 × 16 here. Instant-LIVO's shipped Newer College
     config uses 500 × 64.
  3. With NCD1's `map_sliding_en: false` the visual map is never trimmed. More and more cells hold stale
     points, so no new points are created and the update starves.
- On BUNKER, the template's `map_sliding_en: true` keeps the map small, so this does not happen.
- The input is not the cause. Instant-LIVO gets the same raw cam0 stream and also keeps an unbounded visual map
  (114k points), and its update stays active for the whole of quad-easy.
- **Not changed (repo defaults).**
