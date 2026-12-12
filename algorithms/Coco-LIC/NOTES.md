# Coco-LIC: notes for the COCO (Newer College) dataset

Repo: `mwlasiuk/mw-Coco-LIC` (fork of `APRIL-ZJU/Coco-LIC` at `4ead7e4`, no own commits yet). ROS Noetic, PCL 1.13, Ceres 2.0.
Cross-algorithm plan: `notes/05-run-plan-coco.md` (git-ignored).

Name clash: "COCO" (the dataset folder) and "Coco-LIC" (this algorithm) are unrelated.

## Summary

Coco-LIC is continuous-time (non-uniform B-spline) LiDAR + IMU + one camera. **It reads the bag
file itself** (`bag_path`), not topics. Everything it needs must therefore be *in the bag*: the
Velodyne-layout cloud and the rectified image.

## Inputs (read directly from the common bag)

| Sensor | Topic in common bag | Notes |
| --- | --- | --- |
| LiDAR | `/lvio/points_xyzirt` | parsed as `PointXYZIRTTmp` (`ring` u16, `time` f32 s) in `velodyne_feature_extraction.cpp`; the Ouster layout does not match |
| IMU | `/alphasense_driver_ros/imu` (200 Hz) | – |
| Camera | `/lvio/cam0_rect/compressed` (30 Hz, rectified) | reads `image_topic` or `image_topic + "/compressed"` (`msg_manager.cpp:74-75`) |

Why these choices:
- **IMU**: mandatory. Alphasense, because it is HW-synced with the camera, is the Kalibr reference and
  runs at 200 Hz. A full LiDAR→IMU and camera→IMU pose is supported. Initial attitude comes from the
  accelerometer with yaw removed (`imu_initializer.cpp`), so the z-down IMU is fine.
- **Camera: rectified.** Pinhole + radtan only (`cam_d0..d4`). Upstream's own
  `ct_odometry_lvisam.yaml` runs **LIO-only** (`odometry_mode: 0`, unedited r3live `camera.yaml`) because
  that fisheye wasn't supported either.
- **Rate: 10 Hz effective, no action.** `MsgManager::GetMsgs` attaches **at most one image per spline
  segment** (`t_add: 0.1` s), the last one in the window. Feeding 30 Hz only costs decode time.
- The `cols == 640 || cols == 1280` resize special case (`msg_manager.cpp:689`) does not trigger at 720 px.

## Configuration (implemented: `config/ct_odometry_coco.yaml`, `config/coco/{lidar,imu,camera}.yaml`, `config/coco_lic.launch`)

The IMU noise is Coco-LIC's value for the BMI088 (its R3LIVE-dataset config). COCO's Alphasense
IMU is a BMI085 from the same family. Key values (the snippets below show the structure):

Extrinsics are the **sensor pose in the IMU frame**, Rot row-major: `pose_S_to_G = pose_I_to_G * EP_StoI`
(`spline/trajectory.cpp:167`).

```yaml
# ct_odometry_coco.yaml
odometry_mode: 1          # LICO
lidar_yaml: /coco/lidar.yaml
imu_yaml: /coco/imu.yaml
camera_yaml: /coco/camera.yaml
bag_path: <common bag>
t_add: 0.1
t_begin_add_cam: 5.0
is_evo_viral: false
if_3dgs: false
```

```yaml
# coco/lidar.yaml
lidar0:
  topic: /lvio/points_xyzirt
  is_livox: false
  Extrinsics:              # LiDAR (os_sensor) in Alphasense IMU
    Trans: [-0.057101, -0.032334, -0.033106]
    Rot: [ 0.999945, -0.004891,  0.009238,
          -0.004830, -0.999967, -0.006607,
           0.009270,  0.006562, -0.999936]
num_lidars: 1
lidar_timestamp_end: false # Ouster header = scan start
VLP16: { N_SCAN: 128, Horizon_SCAN: 1024 }   # "VLP16" = any rotating LiDAR here
```

```yaml
# coco/imu.yaml
imu_topic: /alphasense_driver_ros/imu
gravity_mag: 9.81
IMUExtrinsics: { Trans: [0, 0, 0], Rot: [1, 0, 0, 0, 1, 0, 0, 0, 1] }
```

```yaml
# coco/camera.yaml (rectified cam0, see notes/05)
image_topic: /lvio/cam0_rect
image_width: 720
image_height: 540
cam_fx: 272.29
cam_fy: 273.70
cam_cx: 357.52
cam_cy: 255.50
cam_d0: 0.0
cam_d1: 0.0
cam_d2: 0.0
cam_d3: 0.0
cam_d4: 0.0
CameraExtrinsics:          # cam0 in Alphasense IMU (rectification uses R = I, so same as raw cam0)
  Trans: [0.049222, 0.047237, -0.009400]
  Rot: [ 0.003439, -0.001005,  0.999994,
         0.999976,  0.006020, -0.003433,
        -0.006016,  0.999981,  0.001026]
img_time_offset: 0.0018    # Kalibr: t_imu = t_cam + 0.0018
```

## Run model (implemented)

`run.sh` → `common/docker_ros1_session.sh`, **offline mode**. `config/coco_lic.launch` starts
`odometry_node` (`required="true"`) with these node params:
- `project_path = <output dir>`, so sub-configs are read from `<output>/config/coco/*.yaml`;
- `config_path = <output>/config/ct_odometry_coco.yaml`;
- `bag_path` = the common bag.

The node iterates the bag itself (no `rosbag play`, no `/clock`), writes the trajectory and exits.
`run.sh` sets `LVIO_RESULT_GLOB=data/*.txt`, so the run counts as failed if no non-empty TUM file was written.
roslaunch then exits too. RViz is shown by default (off with `--no-rviz`) and not `required` (upstream's is).

## Outputs

| What | Where |
| --- | --- |
| Trajectory | TUM txt `<output>/data/<bag name>_*.txt`: `cache_path = parent(project_path/config) + "/data/" + bag stem` (`odometry_manager.cpp:148,900`); `run.sh` creates `data/` |
| Map | not saved; only RViz topics (`lidar_feature/*`) |

Verified on the 30 s stairs extract: `data/stairs_LICO.txt` with 2853 poses (100 Hz, 17 s run).
Format: TUM (`t x y z qx qy qz qw`), body = Alphasense IMU frame (z down), so the first quaternion is ≈ (1, 0, 0, 0).

## Export (Step 4, `export.yaml`)

- Trajectory: `data/<sequence>_LICO.txt` (`Trajectory::ToTUMTxt`, `trajectory.cpp:197`).
  - Format: `t x y z qx qy qz qw`, positions and quaternions to 5 decimals.
  - Content: the IMU pose sampled every 10 ms along the B-spline.
- Map: Coco-LIC saves none, so Step 4 rebuilds one and marks it `reconstructed` in `export.json`.
  - Source: every point of the common bag's `/lvio/points_xyzirt`.
  - Point time: the header (scan start, `lidar_timestamp_end: false`) plus the point's `time`.
  - Placement: the trajectory interpolated at that time, then `lidar0.Extrinsics` of the run's
    `config/coco/lidar.yaml`.
  - Range filter: `VLP16.min_distance` / `max_distance` (0.65–200 m), as in Coco-LIC's feature
    extraction (`velodyne_feature_extraction.cpp:265`).
  - Points outside the trajectory's time span are dropped.
  - On stairs the rebuilt map matches the COIN-LIO and r3live maps.
- `quad-hard` has no export: the run fails with an uncaught
  `cv::Exception ... findFundamentalMat: The input arrays should be 2D or 3D point sets` in the
  visual front end, before any trajectory is written. Not fixed yet.

## Dockerfile (`algorithms/Coco-LIC/Dockerfile`)

- Done: clones the `mw-Coco-LIC` fork, which holds the analysed commit `4ead7e4` (upstream HEAD moves with the Gaussian-LIC work).
- Left as is: PCL 1.13.1 from source next to ROS's PCL 1.10 (`pcl_ros`). It is required by
  `find_package(PCL 1.13.0)`, but it is an ABI-mixing risk to watch at the first build.
- Runs as root in `/root/catkin_coco`; built as `coco-lic_noetic`.

## BUNKER (Bunker DVI reg-1): `config/ct_odometry_bunker.yaml` + `config/bunker/`

Sensors are the same for every algorithm: the Livox Mid-360 (`/lvio/livox/lidar`, the
`livox_ros_driver/CustomMsg` copy, or `/lvio/points_xyzirt`), its built-in IMU (`/livox/imu`, 200 Hz,
acceleration in g) and the D455F colour camera undistorted by Step 1 (`/lvio/d455_rect`, 640 × 480,
fx 381.93 fy 381.16 cx 325.59 cy 239.48, no distortion, 15 Hz).

The extrinsics come from `steps/1_prepare_data/bunker_calibration.yaml`:
- **Livox IMU in the LiDAR:** (11.0, 23.29, −44.12) mm, axes aligned (Mid-360 manual);
- **colour camera in the LiDAR:** estimated by registering D455F depth to the FARO map (notes/scripts/bunker_d455_extrinsic.py);
- **camera time offset:** −0.03 s (camera stamp − 0.03 s = LiDAR time).

Not run yet (2026-11-21).

- **Image patch** (Dockerfile): `livox_feature_extraction.cpp` kept only `tag & 0x30 == 0x10` (Avia
  "return 1"). Mid-360 points mostly carry 0x00 (measured on reg-1: ~95 %), so both are accepted, as
  FAST-LIO does for the Mid-360.
- `lidar.yaml`:
  - `/lvio/livox/lidar`, `is_livox: true`. Coco-LIC reads the bag itself and instantiates
    `livox_ros_driver::CustomMsg`, which is why Step 1 writes that type.
  - Extrinsics = LiDAR in the Livox IMU.
  - The `Livox:` block comes from Coco-LIC's `config/fastlivo2/lidar.yaml`, with `n_scan: 4`,
    `blind: 0.5` and `min_distance: 0.5`.
- `imu.yaml`: `/livox/imu`, `if_normalized: true` (acceleration in g).
- `camera.yaml`: `/lvio/d455_rect`, rectified intrinsics, `CameraExtrinsics` = T_imu_camera,
  `img_time_offset: −0.03`.
- Step 4 rebuilds the map from `/lvio/points_xyzirt` with `lidar0.Extrinsics` and the `Livox`
  range limits (`export.yaml`, `datasets: BUNKER`).
