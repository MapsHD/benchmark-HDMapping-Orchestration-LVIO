# EMV-LIO: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-EMV-LIO`, pinned at `efc31dc` (2023-05-29). The fork has no commits of its own: it is
upstream `BingqiShen/EMV-LIO`. **ROS Melodic / Ubuntu 18.04**, BSD-3.
- Analysis and plan: `notes/35-emv-lio-plan.md` (git-ignored).

## Summary

EMV-LIO ("An Efficient Multiple Vision aided LiDAR-Inertial Odometry", Shen et al.) is "based on LVI-SAM" (README).
- **VIO:** VINS-Mono with LiDAR depth for the features, extended to **up to 2 cameras** (`NUM_OF_CAM_ALL = 2`). The
  shipped config runs 2. A 3-camera branch exists in the code but overflows the size-2 arrays.
- **LIO:** LIO-SAM's front end, with three efficiency changes:
  - range-image noise removal (`remove_noise`, shipped off);
  - `feature_enable 0`: no LOAM features, every deskewed point is a surface point;
  - **ikd-Tree scan-to-map**: `mapOptmization` always takes the ikd-Tree path (`if(0) {LIO-SAM path} else {...}`,
    `mapOptmization.cpp:263-280`). That path keeps poses only: no GTSAM graph and no loop closure.
- **Coupling as in LVI-SAM:** the VINS odometry is the initial guess of the scan matching
  (`vins/odometry/imu_propagate_ros`), and the LiDAR odometry initialises VINS.
- **6-axis IMU:** Cartographer's `ImuTracker` builds the orientation, so no madgwick filter is needed.

**One camera** on both datasets (decision of 2026-12-06, as for Omni-LIVO): cam0 on COCO, the D455F on BUNKER.
`NUM_OF_CAM: 1` is the plain LVI-SAM path. Two cameras on COCO would need a Step 1 change (a second camera topic in
the common bags).

It needs **no source patches**. The LVIO benchmark only adds the configs and launch files in `config/`, the IMU
scaling relay on BUNKER, and a one-line CMake include at build time (Boost `timer`, see Build).

## Source issues that shape the setup (not patched)

1. **The LiDAR-IMU rotation is consistent only when it is the identity.**
   - `extrinsicRot`/`extrinsicTrans` = T_IMU_LIDAR, the LiDAR pose in the IMU frame (`utility.h:214-217`). This is
     the inverse of the LIO-SAM / lviorf convention.
   - `imuConverter` rotates acceleration and gyro into the LiDAR axes, but feeds the `ImuTracker` the rotated
     acceleration with the raw gyro (`utility.h:295-312`).
   - `imuPreintegration` integrates LiDAR-axis samples, yet composes the state as the true IMU pose `lidarPose ∘
     T_LI`, rotation included (`imuPreintegration.cpp:78-81, 178, 387`).
   - The authors' rig is rotated about z, the gravity axis, which hides this. COCO's Alphasense IMU
     (R_lidar_imu ≈ Rx(180°)) would flip gravity in the preintegration.

   So both datasets use an IMU whose axes are the LiDAR's: the **Ouster IMU** on COCO and the Livox IMU on BUNKER
   (R = I). Every path is then consistent.
2. **The LiDAR-aided VINS initialisation is inconsistent** (`initial_alignment.h:150-163`):
   - it gives VINS the camera's rotation (`Rz(π)·R_odom_lidar·R_lidar_cam`) as the IMU orientation;
   - it adds a position offset rotated by a quaternion built from an uninitialised `tf::Quaternion`;
   - it does not apply the `Rz(π)` to the position.
   This happens on the authors' rig too. It is reported as is.
3. **No map file is possible.** The ikd-Tree path never stores the keyframe clouds (`saveKeyFramesAndFactor_ikdtree`,
   `mapOptmization.cpp:2023-2047`). `savePCD` (shipped false) would index empty vectors when saving, and so would
   `publishGlobalMap` if anything subscribed `map_global`. The shipped RViz config leaves that display off; keep it
   off.
4. The shipped launch respawns every node. Here `respawn="false"`, so a crash ends the run visibly. Otherwise
   `mapOptmization` would restart mid-run from an empty map with a new origin.

## Inputs

| | COCO | BUNKER |
|---|---|---|
| LiDAR | `/lvio/points_xyzirt` (Velodyne reader, `lidar_type 3`), `N_SCAN 128`, `Horizon_SCAN 1024` | `/lvio/points_xyzirt` (ring = Livox line), `lidar_type 3`, `N_SCAN 4`, `Horizon_SCAN 6000` (as LVI-SAM / lviorf BUNKER) |
| IMU | `/os_cloud_node/imu` (100 Hz, m/s², axes = `os_sensor`) | `/livox/imu` (200 Hz, g) → `lvio_imu_virtual_frame.py`, identity rotation, × 9.80665 → `/lvio/imu/data` |
| T_IMU_LIDAR | R = I, `[-0.006253, 0.011775, -0.007645]` (Ouster metadata) | R = I, `[-0.011, -0.02329, 0.04412]` (`bunker_calibration.yaml`) |
| Camera | `/alphasense_driver_ros/cam0/compressed` → raw, 30 Hz fisheye, `KANNALA_BRANDT` 720 × 540 | `/lvio/d455_rect/compressed` → raw, 15 Hz, `PINHOLE` 640 × 480 |
| imu^R_cam, imu^T_cam | T_osimu_cam0 (as r2live / r3live) | T_imu_cam from T_lidar_camera (as lviorf BUNKER) |
| `cam_to_lidar_*` | T_ossensor_cam0: t `(0.106152, -0.079932, -0.023249)`, ZYX angles `(-1.562562, 0.000559, -1.572242)` | T_lidar_camera: t `(0.087088, -0.043665, -0.126414)`, angles `(-1.404417, 0.013662, -1.58224)` |
| `td` | 0 (shipped; Kalibr's 0.0018 s is against the Alphasense IMU) | −0.03 (Step 1) |
| `imu_freq` | 100 | 200 |

Why these choices:
- **XYZIRT on COCO, not the native Ouster reader (`lidar_type 1`)**. The visual part takes depth from
  `point_cloud_topic`. That is shipped as the LiDAR input topic and used unfiltered (`feature_tracker_node.cpp:743-835`).
  The raw `/os_cloud_node/points` holds 23 % zero-range returns (30.6k of 131k points per scan, quad-easy). Step 1's
  `/lvio/points_xyzirt` has the same scans without them. The odometry would drop them by range in either case.
- **`cam_to_lidar_*`**: the camera optical frame in the LiDAR frame, with R = Rz(rz)·Ry(ry)·Rx(rx)
  (`feature_tracker.h:169-172`, and `setRPY` in `initial_alignment.h`).
- **`ang_res_y`** stays as shipped: only `remove_noise` uses it, and that is off. `extrinsicRPY` is read but unused;
  it is set to the identity like `extrinsicRot`.

Kept as shipped:
- IMU noise (Xsens values), `imuGravity 9.80`, `g_norm 9.79`;
- `downsampleRate 2` (COCO: 64 of 128 rings; BUNKER: Livox lines 0 and 2), `lidarMinRange 0.5`, `lidarMaxRange 50`;
- `mappingSurfLeafSize 0.4`, `mappingProcessInterval 0.05`, `numberOfCores 4`, `useImuHeadingInitialization true`;
- `feature_enable 0`, `remove_noise 0`, `savePCD false`, loop closure off;
- `max_cnt 100`, `min_dist 20`, `freq 0` (every image), `use_lidar 1`, `lidar_skip 3`, `estimate_extrinsic 0`.

## Configuration

| File | What |
|---|---|
| `config/emv_lio.launch`, `config/bunker/emv_lio.launch` | the shipped `run.launch` (robot state publisher, `module_sam_hesai`, RViz) with our configs, `use_sim_time`, `respawn="false"`, the image republish (as `module_sam.launch`); BUNKER adds the IMU scaling relay |
| `config/params_lidar.yaml`, `config/bunker/params_lidar.yaml` | the shipped `params_lidar.yaml` with the sensor facts (lines marked `LVIO`) and `NUM_OF_CAM: 1` |
| `config/params_camera.yaml`, `config/bunker/params_camera.yaml` | the shipped `params_camera.yaml` (camera 0) with the sensor facts |
| 2nd and 3rd VINS files | the package's shipped `params_camera1.yaml` / `params_camera2.yaml`: `parameters.cpp` opens all three, but with one camera they are not used |

## Build (Dockerfile)

`emv-lio_melodic` follows the README: Ubuntu 18.04, ROS Melodic desktop-full, GTSAM 4.0 (borglab PPA), Ceres 1.14.
The recipe is that of `lviorf_melodic`, without GeographicLib and madgwick.
- The message headers are generated first, because `imuPreintegration` and the VIO executables have no CMake
  dependency on them.
- **Boost `timer`:** GTSAM 4.0's exported link interface names `Boost::timer`. LVI-SAM's CMakeLists requests that
  component; EMV-LIO's asks only for `filesystem program_options system`. The target is then undefined, and
  `imuPreintegration` and `mapOptmization` fail to link (`cannot find -lBoost::timer`).
  `lvio/emv_lio_boost_timer.cmake` (`find_package(Boost REQUIRED COMPONENTS timer)`) is injected right after
  `project(emv_lio)` with `-DCMAKE_PROJECT_emv_lio_INCLUDE`. No source file changes.
- The README builds GTSAM from source, from its (now dead) bitbucket default branch, unpinned. The borglab 4.0 PPA
  is LVI-SAM's README choice and the one our other LVI-SAM-based images use.
- LVI-SAM's IMU adapter script is copied into the package (`scripts/`) for BUNKER.
- About 2 minutes with a warm layer cache (the packages are shared with `lviorf_melodic`).

## Run model: play

`rosbag play` of the common bag into the running nodes, as LVI-SAM and lviorf. The session records:
- `/emv_lio/lidar/mapping/odometry`;
- `/emv_lio/lidar/mapping/cloud_registered`.

## Export (Step 4, `export.yaml`)

- Trajectory: `/emv_lio/lidar/mapping/odometry`, the LiDAR pose after ikd-Tree scan-to-map (`transformTobeMapped`)
  in `odom`, every scan (10 Hz, scan stamp). Body = LiDAR, so `lidar_extrinsic` is the identity.
- Map: `accumulate` of `cloud_registered`. That is each processed scan, deskewed and voxel-downsampled at 0.4 m (all
  surface points), placed with its mapping pose. It is EMV-LIO's own output.

## Results

Runs of 2026-12-06 (play mode, RViz on), Steps 4–8 for emv-lio only:

| Sequence | APE [m] | RPE [%] | Coverage | Map F-score | Notes |
|---|---|---|---|---|---|
| quad-easy | 23.356 | 17.14 | 99.7 % | – | 1971 poses, 295.6 m (ground truth about 247 m) |
| reg-1 | 75.797 | 224.97 | 99.9 % | 0.000 | 3472 poses, 1230.4 m (ground truth about 223 m); Chamfer 31.5 m |

Both runs end cleanly; no node crashes. The two "terminate called without an active exception" lines come at
shutdown (SIGINT with threads still running). Step 5 puts both best time shifts at the edge of its sweep
(+0.20 s), a symptom of the broken trajectories.

**What breaks it: the VINS coupling.**
- VINS rebooted 66 times on quad-easy and 71 times on reg-1. The failure checks that fire are "big IMU acc bias"
  (50 of the 71 on reg-1), "big speed", "big z translation" and "little feature". This fits the inconsistent
  LiDAR-aided initialisation (source issue 2): VINS starts with the camera's rotation as its IMU orientation, so
  gravity is far off.
- The scan matching takes its initial guess from the VINS odometry (`imageProjection.cpp:142`). When VINS diverges
  before its failure check fires, the LiDAR pose jumps.
- quad-easy: clean for the first 88 s, despite reboots at 19–60 s. The 22 jumps (> 4 m/s, mostly in z) all fall in
  the reboot bursts at 88–90, 110, 134–142, 152–160 and 183–186 s.
- reg-1: it breaks at 10.6 s, when VINS starts (first reboot at 12.9 s): 31 m of path in 10–20 s. lviorf broke at
  about 9 s on this sequence in the same way.

**Diagnostics, camera not played (not results; scratch runs, same image and configs):**

| Sequence | APE [m] | RPE [%] | Path | Notes |
|---|---|---|---|---|
| quad-easy | 0.070 | 1.39 | 247.6 m | the LiDAR-inertial part is sound on our inputs |
| reg-1 | 18.513 | 66.88 | 85.7 m | under-counts motion from the start (28 m of 38 m in 60 s, z +2.5 m on a flat floor), then nearly stalls from about 70 s |

Without VINS there is no translation guess at all. EMV-LIO's `imageProjection` takes its odometry guess only from
VINS, not from its own IMU preintegration, so the scan matching on the sparse 4-line Livox scans has only the IMU
rotation to start from. lviorf's LiDAR-only diagnostic got 18.4 m on reg-1 in the same way.

Checked on our side: the LiDAR-IMU and camera extrinsics are those used by r2live / r3live (COCO) and lviorf / CLIC /
Coco-LIC (BUNKER); the XYZIRT cloud and the BUNKER IMU relay are those of LVI-SAM / lviorf; the IMU axes equal the
LiDAR axes (source issue 1). Reported as is, not tuned.
