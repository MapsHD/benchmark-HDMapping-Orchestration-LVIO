# FAST-LIVO (v1): notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-FAST-LIVO`, a fork of hku-mars/FAST-LIVO with no own commits, pinned at `f7e1af5`
(Dockerfile `FAST_LIVO_COMMIT`).
- ROS Noetic, Sophus `a621ff`, `uzh-rpg/rpg_vikit` (as its README), livox_ros_driver.
- License: GPL-2.0, academic use only.
- Paper: "FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry" (IROS 2022). It
  is the predecessor of FAST-LIVO2.
- Plan and inspection: `notes/12-fast-livo-plan.md` (git-ignored).

## Summary

FAST-LIVO is LiDAR + IMU + one camera, on one error-state IEKF with two direct subsystems:
- **LIO**: FAST-LIO2 point-to-plane on an ikd-tree;
- **VIO**: sparse-direct photometric alignment of map points that carry image patches.

Each image inside the current scan triggers a VIO update at its own time. The LIO update runs at the scan
end.

**The repo has no Dockerfile.** This one follows FAST-LIVO2's.
- vikit is the one FAST-LIVO's README names (uzh-rpg), not FAST-LIVO2's fork.
- Three OpenCV 4 constants in it are renamed by `sed` (`CV_INTER_LINEAR`, `CV_WINDOW_AUTOSIZE`,
  `CV_RANSAC`).

**One source patch** (`lvio/patch_fast_livo.py`), for the trajectory (see Outputs).

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/os_cloud_node/points`, native Ouster (`lidar_type 3`) | `/lvio/livox/lidar`, Livox CustomMsg (`lidar_type 1`) |
| IMU | `/alphasense_driver_ros/imu`, 200 Hz | `/livox/imu`, 200 Hz, in g |
| Camera | `/lvio/cam0_rect/compressed`, Pinhole, no distortion | `/lvio/d455_rect/compressed`, Pinhole, no distortion |
| Image rate | 30 → 10 Hz (drop 2 of 3) | 15 → 10 Hz (drop 1 of 3) |
| `delta_time` (added to the image stamp) | +0.0018 s (Kalibr) | −0.03 s (estimated, `bunker_calibration.yaml`) |

Why these choices:
- **LiDAR, COCO**: the OUST64 handler's `ouster_ros::Point` (`t` u32 ns, `ring` u8) matches the native
  cloud, and the header is the scan start. **Not `/lvio/points_xyzirt`**: FAST-LIVO's Velodyne point type
  declares `time` but does not register it with PCL (`preprocess.h:45`), so per-point times would be
  lost.
- **LiDAR, BUNKER**: without feature extraction, the Livox handler keeps tags `0x10` **and `0x00`**
  (upstream's Mid-360 support, commit `3e0fa65`), so no patch is needed (Coco-LIC needed one).
  `/lvio/livox/lidar` is the livox_ros_driver copy of the Mid-360 scans.
- **IMU**: the Alphasense IMU, as FAST-LIVO2 (HW-synced with cam0, Kalibr reference). Accelerations are
  scaled by 9.81 / |mean acc| (`IMU_Processing.cpp:357,685`), so the Livox IMU in g works. Init uses the
  first 200 IMU samples (1 s).
- **Camera: rectified pinhole on both datasets.** vikit loads the camera model, but
  `lidar_selection.cpp:97` (photometric Jacobian) and `:400` (depth map) hard-code the pinhole
  projection. A fisheye model would be inconsistent there, and vikit's Pinhole has no k3 for the D455F.
  The rectified cameras have rotation I, so FAST-LIVO2's extrinsics carry over unchanged.
- **10 Hz**: any rate works (one VIO update per image), but FAST-LIVO's datasets (NTU-VIRAL, the authors'
  hardware-synced rig) run 10 Hz images. It is also the same decision as FAST-LIVO2 here.
- **Time sync**: upstream warns that FAST-LIVO "can only work in the hard synchronized
  LiDAR-Inertial-Visual dataset". `delta_time` covers a constant offset. COCO's cam0 is HW-synced; BUNKER's
  D455F offset is estimated.

## Configuration (`config/coco.yaml` + `camera_coco.yaml`, `config/bunker/{fast_livo.yaml, camera.yaml}`)

**Templates**, unchanged except the sensor-specific values (marked in the files):
- COCO: upstream `config/NTU_VIRAL.yaml` (the Ouster config);
- BUNKER: upstream `config/mid360.yaml` (the same LiDAR and IMU).

Sensor-specific values:
- topics, `lidar_type`, `scan_line`;
- `blind`: 0.65 m on COCO (NTU's 4 m is a drone-body cut, 0.65 as FAST-LIVO2 / COIN-LIO); 0.5 m on
  BUNKER, as shipped;
- extrinsics, camera, `delta_time`;
- `pose_output_en: true`, `pcd_save_en: false`.

| Key | COCO (NTU_VIRAL) | BUNKER (mid360) |
| --- | --- | --- |
| `point_filter_num` | 4 | 2 |
| `filter_size_surf` / `_map` | 0.5 / 0.5 | 0.15 / 0.3 |
| `max_iteration` | 10 | 5 |
| `outlier_threshold` | 50 | 300 |
| `ncc_en` / `ncc_thre` | on / 0.5 | off / 0 |
| `img_point_cov` | 1000 | 100 |
| `laser_point_cov` | 0.001 | 0.001 |
| `acc_cov_scale` / `gyr_cov_scale` | 100 / 10000 | 100 / 10000 |

Notes on these values:
- **`outlier_threshold` 50 on COCO** is NTU's value, kept by user decision (2026-12-01). The README suggests
  50–250 for dark scenes and 500–1000 for bright ones, and COCO is daylight. It is the first tuning
  candidate.
- **`acc_cov_scale` / `gyr_cov_scale` are scales** of the covariance estimated at init, not absolute noises
  like FAST-LIVO2's `acc_cov`.

Extrinsics (the same conventions as FAST-LIVO2):
- `mapping/extrinsic_T/R` = T_imu_lidar (p_imu = R p_lidar + T);
- `camera/Rcl/Pcl` = T_cam_lidar.

## Outputs

| What | Where |
| --- | --- |
| Trajectory | `result/trajectory_imu.txt`: the IMU pose after each LIO update, stamped with the scan end (`lidar_end_time`), 10 Hz |
| Map | `/cloud_registered`, frame `camera_init`. With images on, only the VIO step publishes it: the scan's points **inside the camera view**, coloured from the image (`publish_frame_world_rgb`, `laserMapping.cpp:710`). It is FAST-LIVO's colour map, the same kind as FAST-LIVO2's here |
| Debug | `result/{mat_pre,mat_out,imu,pos_log}.txt`: upstream's debug logs (`Log/` is linked to `result/`) |

**Why the trajectory patch.** Upstream's `pose_output_en` writes the camera pose T_cam_world (world →
camera) to `Log/camera_pose.txt`, stamped with the scan start, while the state is at the scan end.
`/aft_mapped_to_init` is no better:
- it is stamped with `ros::Time::now()` (`laserMapping.cpp:919`), the publish time;
- it is published after every VIO update as well as after every LIO update;
- in the VIO branch its quaternion is computed before `euler_cur` is updated (`:1384-1386`), so those
  poses carry the pre-update rotation.

`lvio/patch_fast_livo.py` makes the TUM output write `state.pos_end` / `state.rot_end` at `lidar_end_time`
to `Log/trajectory_imu.txt` (user decision 2026-12-01). The Dockerfile checks that it applied.
`/aft_mapped_to_init` is still recorded.

## Results
First runs, 2026-12-01 (`ONLY_ALGOS=fast-livo`, RViz on, play mode 1×; Steps 3–8):

| Sequence | APE [m] | RPE [%] | Coverage | Best time shift | Map (Step 8, reg-1) |
| --- | --- | --- | --- | --- | --- |
| reg-1 (BUNKER) | 1.095 | 1.06 | 100 % | +0.04 s | P 0.137, R 0.083, F 0.103, Chamfer 0.724 m |
| quad-easy (COCO) | 0.253 | 2.96 | 99.5 % | +0.20 s (edge of the sweep) | – |

- **reg-1**: strong vertical drift. The run ends ~2 m below its start, and the map shows doubled floors.
  XY is clean.
- **quad-easy**: the loop closes, but the path is jittery and the walls are smeared.
- **For comparison**, FAST-LIVO2: 0.063 m (reg-1), 0.070 m (quad-easy).

**Diagnostic, LIO only** (`img_enable: 0`, everything else identical; scratch runs, not benchmark results):

| Sequence | APE [m] | RPE [%] | Best time shift |
| --- | --- | --- | --- |
| reg-1 | **0.106** | 0.53 | 0.00 s |
| quad-easy | **0.070** | 1.33 | +0.01 s |

**So the VIO update degrades FAST-LIVO on both datasets with these inputs and the shipped parameters.**
LIO only, it matches FAST-LIVO2 on quad-easy and beats the LIO benchmark's FAST-LIO on reg-1 (0.146 m).

Candidate causes, not yet tested:
- `outlier_threshold` (COCO 50, kept by decision; BUNKER 300);
- `img_point_cov`;
- no exposure compensation in v1 (FAST-LIVO2 estimates exposure);
- upstream's hardware-sync assumption (BUNKER's D455F is software-synced);
- the rectified, cropped images.

**Shutdown**: FAST-LIVO logs "catch sig 2" on SIGINT but does not exit, so roslaunch escalates to SIGTERM
after `LVIO_SHUTDOWN_TIMEOUT`. `run.sh` sets that to 20 s, since nothing is saved on shutdown. The first
runs (before this setting) waited 180 s, with the same results.
