# Instant-LIVO: notes for COCO (Newer College) and BUNKER (Bunker DVI)

Repo: `mwlasiuk/mw-Instant-LIVO`, pinned at `0d47db8`. It holds the `Instant-LIVO/` catkin package
(`instant_livo`) and its own copy of `rpg_vikit`. ROS Noetic. Paper: "Instant-LIVO: LiDAR-Inertial-Visual
Odometry", arXiv 2611.27633. Plan and analysis: `notes/16-instant-livo-plan.md` (git-ignored).

## Summary

Instant-LIVO is **LiDAR + IMU + one camera**, built on FAST-LIVO2.
- It keeps FAST-LIVO2's sequential ESIKF: IMU prediction → LiDAR point-to-plane → photometric update.
- What it adds:
  - a hashed "OctVox" map that keeps ≤ 8 points per block, with a cached staged KNN;
  - a single bounded visual reference frame with a Schmidt-type photometric update.

Benchmark rule: the repository's defaults, with only the changes needed to run on our data.
- **Source: no patches.** The fork builds with plain `catkin_make`. Its vendored vikit already contains
  `scripts/vikit-compat.patch`.
- **COCO:** the shipped Newer College config, with **1 change** (the image topic).
- **BUNKER:** the shipped Mid-360 template plus the sensor facts it leaves open.

## Inputs (from the common bags)

| Dataset | LiDAR | IMU | Camera | Rate |
| --- | --- | --- | --- | --- |
| COCO | `/os_cloud_node/points` (`lidar_type 3`) | `/alphasense_driver_ros/imu` (200 Hz) | `/alphasense_driver_ros/cam0/compressed` → raw `/lvio/cam0/image_raw`, fisheye `EquidistantCamera` | 30 Hz, native |
| BUNKER | `/lvio/livox/lidar` (CustomMsg, `lidar_type 1`) | `/livox/imu` (200 Hz, g) | `/lvio/d455_rect/compressed` → raw `/lvio/d455_rect/image_raw`, `Pinhole` | 15 Hz, native |

- **Raw images:** `img_cbk` takes `sensor_msgs/Image`, so the launch files republish the JPEG stream raw
  (`image_transport republish`, as the shipped `mapping_mid_360.launch` does).
- **Image rate:** each image cuts the scan at the image time and triggers one LIO + VIO update
  (`sync_packages`, as FAST-LIVO2).
  - The shipped Newer College config runs cam0 at **30 Hz** ("*Alphasense images are 30 Hz; disable HILTI
    frame skipping*"), so neither dataset is decimated. Our FAST-LIVO2 and FAST-LIVO use 10 Hz.
  - On COCO, about one image in three is skipped by `sync_packages` (≈ 20 Hz of poses).
- **IMU units:** the IMU is normalised by its mean acceleration (`IMU_Processing.cpp`), so the Livox IMU in
  g needs no scaling.

## Configuration

### COCO: `config/coco.yaml`, `config/camera_coco.yaml`, `config/instant_livo.launch`

- `coco.yaml` is upstream `config/NewerCollege_collection_1.yaml` with **one** change: `common/img_topic`
  points at the raw republish.
- `camera_coco.yaml` is upstream `camera_NewerCollege_collection_1.yaml`, unchanged.
- The config is for the Newer College multi-cam "collection 1" (the quad), made from the **same Kalibr file
  we have** (`_2021-07-01-13-36-53-cam0-1-camchain-imucam.yaml`: identical cam0 intrinsics, img time offset
  +0.0018 s). All four COCO bags (the quads and stairs) are from 2021-07-01, so it fits all of them.
- Kept as shipped:
  - the extrinsics: `T_imu_lidar` t [−0.037, −0.008, −0.026], R = diag(1, −1, −1), "from Omni-LIVO NCD1.yaml";
  - `blind 0.2`, the LIO/VIO values, `pose_output_en`, and `pcd_save_en: true`.
- **Extrinsics, measured:** the shipped values are 2–3 cm and ~0.6° off our verified Kalibr chain
  (FAST-LIVO2's `coco.yaml`). On the first 90 s of quad-easy that costs 3 mm of APE: 0.085 m shipped, 0.082 m
  ours (`notes/16` §8). Not changed.
- **The PCD map:** the shipped `pcd_save_en` writes `Log/pcd/all_{raw,downsampled}_points.pcd` on shutdown
  (about 1 GB per 90 s). `Log/pcd` is not linked out, so it stays in the container and is discarded; the
  benchmark map is `/cloud_registered` (below).

### BUNKER: `config/bunker/instant_livo.yaml`, `config/bunker/camera.yaml`, `config/bunker/instant_livo.launch`

- `instant_livo.yaml` is upstream `config/mid_360.yaml`, the template for a Mid-360 rig. **Every extrinsic in
  it is commented out**, so the BUNKER values are filled in (marked `LVIO benchmark`):
  - topics;
  - `extrinsic_T/R` (LiDAR in the Livox IMU) and `Rcl/Pcl` (LiDAR → D455F), the same values as FAST-LIVO2's
    BUNKER config (`steps/1_prepare_data/bunker_calibration.yaml`);
  - `img_time_offset −0.03` (estimated D455F delay).
- Everything else is the template's: `scan_line 4`, `blind 0.6`, covariances, `outlier_threshold 1000`,
  `pcd_save_en false`.
- `camera.yaml` has the keys of upstream `camera_pinhole.yaml`, filled with the D455F stream that Step 1
  rectifies to a pinhole camera (640 × 480, no distortion, scale 1), as for FAST-LIVO2.

## Docker image (`Dockerfile`)

As `../FAST-LIVO2/Dockerfile`: Ubuntu 20.04, ROS Noetic desktop-full, and Sophus `a621ff` with its Eigen-3.3.7
`so2.cpp` fix. Then:
- clone the fork pinned at `0d47db8`, which includes vikit;
- `rosdep`;
- the README's `mkdir -p Log/{result,pcd,image,Colmap/sparse/0}` (the code opens files there without
  creating them);
- `catkin_make`;
- link `Log/result` to `/lvio/out/result`. The fork's `Log/result/ntu_viral/` sample files are replaced by
  the link.

Built as `instant-livo_noetic` by Step 2 (6.7 GB).

## Run model

`run.sh` → `common/docker_ros1_session.sh`, play mode, per dataset. It records `/aft_mapped_to_init` and
`/cloud_registered`. Shutdown is clean (ROS's default SIGINT handling, then `savePCD`): about 2 s.

## Outputs and export (`export.yaml`)

- **Trajectory:** Instant-LIVO's own TUM file, `result/<evo/seq_name>.txt`.
  - The file is `NewerCollege_collection_1.txt` (COCO) or `costum.txt` (BUNKER), the shipped `seq_name`s.
  - It holds the IMU pose after each LIO update, stamped with the update time (the image time), as FAST-LIVO2.
  - Body: Alphasense IMU (COCO) or Livox IMU (BUNKER). `lidar_extrinsic` is read from the run's config copy.
  - `/aft_mapped_to_init` is recorded too, but it is stamped `ros::Time::now()`.
- **Map:** the sum of `/cloud_registered`. In LIVO mode, that is the VIO step's points inside the camera's
  view, coloured from the image, as FAST-LIVO2. So the map covers only what the camera saw.

## Results so far (2026-12-05, reg-1 and quad-easy, headless, `ONLY_ALGOS=instant-livo`)

Steps 3–8 ran without errors or warnings. Step 9 rendered every view and failed only while building the
mosaics: the known failure when a single map is rendered (`notes/11`). It is not Instant-LIVO's.

| Sequence | APE [m] | RPE [%] | Coverage | Best time shift (not applied) | Poses | Map (after the 5 cm voxel filter) | Run |
| --- | ---: | ---: | ---: | ---: | --- | --- | ---: |
| reg-1 (BUNKER) | **0.056** | **0.35** | 100 % | +0.00 s | 5203 (15 Hz) | 10.2 M → 0.86 M points | 371 s / 347 s bag |
| quad-easy (COCO) | **0.084** | **1.42** | 100 % | +0.04 s | 3974 (20 Hz) | 67.4 M → 6.2 M points | 224 s / 199 s bag |

reg-1 map evaluation, against the FARO TLS map:
- **Step 7:** registration to the HDMapping ground-truth session, fit RMSE 0.056 m, the same as Step 5.
- **Step 8:** precision 0.708, recall 0.405, F-score 0.515, Chamfer 0.347 m (map→FARO 0.051 m, FARO→map
  0.644 m).
- The low recall is expected: the map holds only the points the camera saw (as FAST-LIVO2).

The maps are clean: sharp walls and corridors, overlapping laps, and on quad-easy start and end coincide.
- Scratch, first 90 s of quad-easy: APE 0.085 m with the shipped extrinsics, 0.082 m with ours.
- Scratch, first 150 s of reg-1: APE 0.050 m.
