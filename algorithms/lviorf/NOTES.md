# lviorf: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-lviorf`, pinned at `ebe2540` (a fork of YJZLuckyBoy/lviorf with no own commits; last upstream
commit 2023-03-22). ROS Melodic / Ubuntu 18.04 (README: "tested with kinetic and melodic"; upstream ships no
Dockerfile). No licence file. Analysis and plan: `notes/24-lviorf-plan.md` (git-ignored).

## Summary

lviorf is **LVI-SAM with the LiDAR side of liorf** (the same author's LIO-SAM variant):
- **LIO**: LIO-SAM without feature extraction. Every point of the deskewed scan (range-filtered, every
  `point_filter_num`-th) is voxel-downsampled at `mappingSurfLeafSize` and matched point-to-plane against the
  local map. GTSAM iSAM2 keyframe graph, IMU preintegration, LiDAR ICP loop closure.
- **VIO**: LVI-SAM's VINS-Mono, with LiDAR depth and LiDAR-aided initialisation; its scan-to-map initial guess
  comes from VINS. The DBoW visual loop can add constraints to the LIO graph.
- Unlike LVI-SAM, the **LiDAR↔IMU and IMU↔camera extrinsics come from the yaml**. LVI-SAM hard-codes its rig, and
  our LVI-SAM needs a "virtual IMU" adapter for it. lviorf takes the raw IMU.

It needs **no source patches**. The LVIO benchmark adds, without changing lviorf:
- `imu_filter_madgwick`, for the IMU orientation of 9-axis mode (below);
- on BUNKER, a ×9.80665 relay for the Livox acceleration (g → m/s²);
- a build-order fix (message headers first).

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/lvio/points_xyzirt` (Velodyne layout: `ring` u16, `time` f32, sorted by time), `sensor: velodyne`, 128 × 1024 | `/lvio/points_xyzirt` (the Livox scans, ring = line), `sensor: livox` (same reader), 4 × 6000 |
| IMU | `/alphasense_driver_ros/imu` (200 Hz) → madgwick → `/lvio/imu/data` | `/livox/imu` (200 Hz, g) → ×9.80665 relay → madgwick → `/lvio/imu/data` |
| Camera | `/alphasense_driver_ros/cam0/compressed` (raw fisheye, 30 Hz) → `image_transport republish` → `/lvio/cam0/image_raw`, `KANNALA_BRANDT` | `/lvio/d455_rect/compressed` (rectified, 15 Hz) → republish → `/lvio/d455/image_raw`, `PINHOLE` 640×480 |
| Rate | the tracker publishes at most `freq: 20` (shipped): 20 Hz from 30 | all 15 Hz frames |

Why these choices (user decisions, 2026-12-05, notes/24 §7):
- **Base config: the shipped `config/mei`** for both datasets, i.e. LVI-SAM's own handheld dataset (VLP-16,
  MicroStrain 9-axis IMU). It is the only shipped config that is not a vehicle, and our LVI-SAM's base dataset. Only
  sensor facts and paths change.
- **9-axis mode (`imuType: 1`, as shipped in `mei`) with `imu_filter_madgwick`** (`use_mag false`,
  `world_frame enu`, as our LVI-SAM and the LIO benchmark's LIO-SAM overlay).
  - Why not 6-axis: in 6-axis mode (`imuType: 0`), the first keyframe is identity, so the world is the first LiDAR
    frame (`mapOptmization.cpp:795-803`).
  - Both the LIO preintegration (`MakeSharedU`, `imuPreintegration.cpp:214`) and VINS's LiDAR-aided
    initialisation (`g = (0, 0, gravity)`, `estimator.cpp:255`) then assume gravity along that frame's z.
  - The BUNKER Mid-360 starts pitched **15.7°**, i.e. 2.65 m/s² of gravity in the wrong axes. The COCO Ouster
    starts at 1.75°. Both measured from the first second of IMU data.
  - In 9-axis mode, the start roll/pitch come from the IMU orientation (yaw too: `useImuHeadingInitialization true`
    as shipped; madgwick without a magnetometer starts at yaw 0). Each update also slerps roll/pitch toward the
    IMU's by `imuRPYWeight 0.01`, as shipped.
- **COCO IMU: the Alphasense**, hardware-synced with cam0, Kalibr's reference and the IMU our LVI-SAM uses.
- **COCO camera: the raw fisheye** (`KANNALA_BRANDT`), as LVI-SAM and CLIC. `fisheye: 0` (shipped): cam0 images
  have no circular border.

## Run model

Play mode, as LVI-SAM. `run.sh` → `common/docker_ros1_session.sh`, with `config/lviorf.launch` (BUNKER:
`config/bunker/lviorf.launch`):
- the nodes of the shipped `launch/include/module_loam.launch` (`respawn="false"` as shipped);
- the madgwick filter, and on BUNKER the IMU relay;
- the `image_transport republish` node of the shipped `run_lvi_sam_dataset.launch`;
- optional RViz (shipped `module_rviz.launch`).

Recorded: `/lviorf/mapping/odometry`, `/lviorf/mapping/path`, `/lviorf/mapping/cloud_registered`.
`LVIO_CONTAINER_HOME=/lvio/out`, so `savePCD` writes the map to `<output>/lviorf_map/` on shutdown. The code deletes
and recreates that folder first.

The IMU relay is our LVI-SAM's `lvio_imu_virtual_frame.py` (copied to `lvio/`), run with an identity rotation, so it
only scales the acceleration. lviorf (`imuGravity`) and VINS (`g_norm`) assume m/s², with no scale parameter.

## Configuration

Extrinsics:
- `extrinsicRot` / `extrinsicTrans` = T_lidar_imu, the IMU pose in the LiDAR frame, row-major.
  - LIO: `acc_lidar = extrinsicRot · acc_imu` (`utility.h` `imuConverter`), and `lidar2Imu` uses `extrinsicTrans`.
  - VIO: `imu_pose = lidar_pose · T_lidar_imu` (`initial_alignment.h:149`).
- `extrinsicRPY` = `extrinsicRot` here: madgwick's orientation is that of the IMU frame itself
  (`q_lidar = q_imu · extrinsicRPYᵀ`). The shipped value differs because of the MicroStrain's orientation
  convention.
- `extrinsicRotation/Translation` (camera yaml) = the camera in the **raw** IMU frame (VINS `imu^R_cam`).
- `td`: read image clock + td = IMU clock.
- The LIO world → VINS world rotation `Rz(180°)` (`initial_alignment.h:97`) is a fixed frame convention, published
  back as `odom → vins_world` (`visualization.cpp`). It is not a rig assumption.

COCO (`config/params_lidar.yaml`, `config/params_camera.yaml`), changes to the shipped `mei` files:
- topics; `savePCD true`, `savePCDDirectory /lviorf_map/`;
- `N_SCAN 128`, `Horizon_SCAN 1024`, which also size the scan-to-map buffers (`mapOptmization.cpp:206`);
- `imuRate 200`. Below 300 Hz, the odometry sync tolerance is 0.2 s instead of 0.01 s (`imageProjection.cpp:427`):
  the README's low-rate IMU support.
- T_lidar_imu = T_alpha_ossensor of FAST-LIVO2 inverted: t `(0.057249, -0.032395, -0.032790)`, the value our
  LVI-SAM uses.
- Camera: `KANNALA_BRANDT` 720×540 with the Kalibr cam0 values. `imu^T_cam` = Kalibr `T_cam_imu` inverted.
  `td 0.0018` (Kalibr).

BUNKER (`config/bunker/`), as COCO except:
- `sensor: livox`, which uses the same reader as `velodyne`.
- `N_SCAN 4`, `Horizon_SCAN 6000`: 4 × 6000 must cover a whole scan (~20,000 points), as our LVI-SAM / the LIO
  benchmark's LIO-SAM Mid-360 configs.
- T_lidar_imu: identity rotation, t `(0.011, 0.02329, -0.04412)` (Mid-360 manual).
- Camera: `PINHOLE` 640×480, rectified intrinsics, no distortion. `imu^T_cam` = the D455F colour optical frame in
  the Livox IMU (as CLIC / Coco-LIC). `td −0.03` (estimated, `bunker_calibration.yaml`).

Shipped and kept (both datasets):
- IMU noise, `imuGravity 9.80511`, `g_norm 9.805`;
- `point_filter_num 1`, `lidarMinRange 1.0`, `mappingSurfLeafSize 0.4`;
- keyframe and map parameters;
- **LiDAR ICP and visual loop closure on**, as our LVI-SAM keeps them;
- tracker settings (`max_cnt 150`, `min_dist 20`, `freq 20`, `equalize 1`);
- `cameraToROSStandard` (optical → FLU, a fixed convention).

## Build (Dockerfile)

- Ubuntu 18.04, ROS Melodic desktop-full, GTSAM 4.0 (PPA) and Ceres 1.14.0, as the README and `lvi-sam_melodic`.
- `libgeographic-dev`: lviorf's CMakeLists requires GeographicLib.
- `ros-melodic-imu-filter-madgwick`.
- `catkin_make` in two steps, `lviorf_generate_messages_cpp` first: `imuPreintegration` and the three VIO
  executables have no CMake dependency on the generated messages.
- The IMU relay script is copied into the package (`scripts/`), so roslaunch can start it.

## Outputs

| What | Where |
| --- | --- |
| Trajectory | `/lviorf/mapping/odometry` (recorded): the LiDAR pose after each scan-to-map update, `odom` frame, scan stamp |
| Keyframes | `/lviorf/mapping/path` (loop-closed keyframe poses); `lviorf_map/transformations.pcd` |
| Map | `lviorf_map/GlobalMap.pcd` (= `SurfMap.pcd`): the downsampled deskewed scans of all keyframes, loop-closed poses |

## Export (Step 4, `export.yaml`)

As LVI-SAM:
- Trajectory: `/lviorf/mapping/odometry`, body = LiDAR. Extra: the keyframe path (`path_last`).
- Map: `lviorf_map/GlobalMap.pcd`. It holds whole scans downsampled at 0.4 m, so it is denser than LVI-SAM's
  feature map.

## Results

2026-12-05, one live run per sequence (RViz on) with the configuration above, reported as is (not tuned); reg-1
was re-run after the leaf-size test below. Step 5 errors, after the SE(3) alignment:

| Sequence | APE RMSE [m] | RPE [%] | Rotation RMSE [°] | Coverage | VINS reboots |
| --- | ---: | ---: | ---: | ---: | ---: |
| quad-easy | 4.011 | 14.89 | 9.46 | 98.8 % | 5 |
| reg-1 | 89.27 | 345.3 | 128.1 | 99.9 % | 66 (and 2 LIO preintegration resets) |

**The image, configuration and pipeline work:** both runs complete, and both outputs (trajectory, keyframes, map)
export. **On both sequences the visual part breaks the trajectory** through lviorf's scan-to-map initial guess.
When VINS is running, the guess is the VINS odometry increment (`mapOptmization.cpp:808-840`), and lviorf follows
it.

**quad-easy:**
- It tracks well for 156 s, at the same speeds as Coco-LIC.
- At 156.8 s the VINS estimate starts to diverge. The LIO follows its guesses: jumps of 1–5 m per 0.2 s.
- VINS detects its own failure only at 160.4 s ("big speed 30"), then fails to re-initialise three times ("big IMU
  acc bias 2.5–2.7").
- The motion there is ordinary (6–12°/s; the faster turns at 113 s and 190 s did not break it).

**reg-1:**
- It follows the motion for 8 s.
- At 8.8 s, about when VINS starts, its yaw jumps by ~130°. By 14 s it is rolled 68° and pitched −89°, and 18 m
  down.
- From then on, VINS keeps re-initialising on the broken LIO state (66 reboots, mostly "big IMU acc bias").
- **The result varies a lot between runs of this configuration: APE 42–89 m in five runs** (table below; the first
  reported run gave 48.1 m, breaking at 11.9 s). It depends on when VINS first initialises.

**Diagnostics, LIO only** (camera not played, so VINS never starts; scratch runs, not results):

| Sequence | APE [m] | RPE [%] | Notes |
| --- | ---: | ---: | --- |
| quad-easy | 0.075 | 1.43 | on a par with the best runs (0.068–0.074) |
| reg-1 | 18.37 | 69.4 | stalls from 55 s |

So the LiDAR-inertial side is sound (quad-easy). On reg-1 it has a second, separate problem:
- From 55 s the robot drives at ~0.6 m/s (FAST-LIVO2), but lviorf's position barely moves (0.00–0.3 m/s) for about
  40 s. It is a degenerate stretch for its scan matching.
- lviorf has **no IMU translation prediction**. Without VINS, the scan-to-map guess is the last pose plus the IMU's
  rotation increment (`mapOptmization.cpp:873-891`). The IMU-preintegration guess of LIO-SAM is commented out
  upstream ("has bad benifit for LIO", `mapOptmization.cpp:841-872`).
- So where the LiDAR cannot see motion, the pose stays put.

**Map (reg-1, Steps 7–8):** F-score 0.000 (precision 0.000, recall 0.000), Step 7 fit RMSE 89.3 m. The keyframe
scans are placed along the broken trajectory.

**Tested and not applied: `mappingSurfLeafSize 0.2` on reg-1** (2026-12-05). The shipped `mei` config uses
`0.4`, and its own comment says "0.4 - outdoor, 0.2 - indoor"; the bunker is indoors. The indoor value was to be
kept if it made the result (with the camera) better. It does not, so `config/bunker` keeps 0.4.
Repeated runs with the camera (headless unless marked live):

| `mappingSurfLeafSize` | APE per run [m] | Median [m] | First trajectory jump |
| --- | --- | ---: | --- |
| 0.4 (shipped) | 48.1 (live), 68.7, 76.6, 42.0, 89.3 (live, the result above) | 68.7 | 8.8 s (11.9 s in the 48.1 m run) |
| 0.2 (indoor) | 24.9, 57.7 (live), 84.6, 81.8, 122.7 | 81.8 | 12.9 s (24.9 s in the 24.9 m run) |

- **Run-to-run spread is large** (0.4: 42–89 m; 0.2: 25–123 m), larger than any leaf-size effect, and 0.2 is not
  better. The result depends on when VINS first
  initialises, and the trajectory breaks soon after. In the 24.9 m run, VINS failed to initialise six times at
  4–13 s ("big IMU acc bias 2.5–2.9") while the LIO state was still correct (identical to a LIO-only run up to
  24 s). So on reg-1 these VINS failures are not only a consequence of a broken LIO state.
- With 0.2, PCL warns "Leaf size is too small for the input dataset" once the broken map grows hundreds of metres
  across (from 22 s in the live run, after the break). It is a symptom, not a cause.
- Diagnostic only (camera not played, not a result): LIO alone gets 10.4 m with 0.2 against 18.4 m with 0.4, and
  the long stall from 55 s disappears. The camera run decides, and there 0.2 is not better.
