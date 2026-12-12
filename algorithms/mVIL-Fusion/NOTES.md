# mVIL-Fusion: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-mVIL-Fusion`, pinned at `3dcb644` (a fork of Stan994265/mVIL-Fusion with no own commits; last
upstream commit 2022-12-08). ROS Melodic / Ubuntu 18.04 (README: gcc 7; upstream ships no Dockerfile). No licence
file. Analysis and plan: `notes/31-mvil-fusion-plan.md` (git-ignored).

## Summary

mVIL-Fusion ("Monocular Visual-Inertial-LiDAR SLAM in Challenging Environments") is a three-stage pipeline. The
authors' rig was a MYNTEYE-D120 (mono 640×480, IMU 200 Hz) and a LeiShen C16 (16-beam spinning LiDAR).
- **Front end:** a VINS-Mono sliding window (Ceres) with LiDAR depth for the visual features (`add_lidar2cam`).
  Optionally the window also gets LiDAR-to-LiDAR ICP (fast_gicp, `add_lidar2lidar`) and the LOAM pose of the
  middle stage (`add_lps`). It writes `Frontend.txt`.
- **Middle stage:** A-LOAM feature extraction and scan-to-map (`local`), with the VIO LiDAR pose as prior. It
  writes `Midend.txt`.
- **Back end:** a GTSAM iSAM2 keyframe graph with Scan Context loops (`global_octree` or `global_ikdtree`). It
  writes `Backend.txt` and `Map.pcd` on shutdown.

It needs **no source patches**. The LVIO benchmark adds, without changing mVIL-Fusion:
- the static fast_gicp library its CMake links, built from the zip it ships (see Build);
- on BUNKER, a ×9.80665 relay for the Livox acceleration (g → m/s²).

## Setting per dataset

The README has two launch files, "For indoor" and "For outdoor":
- **indoor:** `mynteye_leishen_indoor.launch` + `config/mynteye_leishen_indoor.yaml`;
- **outdoor:** `mynteye_leishen_outdoor.launch` + `config/mynteye_leishen_outdoor.yaml`.

Our two datasets differ in the same way (notes/31 §2). Measured on the LiDAR:
- **reg-1 is indoor:** 99–100 % of the upward returns hit something within 8 m; median horizontal range 1–4 m.
- **quad-easy is outdoor:** 1–31 % of the upward returns within 8 m mid-run; median horizontal range 10–13 m.

So **COCO uses the outdoor setting and BUNKER the indoor one**. COCO stairs is indoor but shares the COCO setting,
as everywhere in the benchmark.

| | outdoor (COCO) | indoor (BUNKER) |
| --- | --- | --- |
| LiDAR in the VIO window | depth only (`add_lidar2lidar` 0, `add_lps` 0) | depth + ICP + LOAM pose (`add_lidar2lidar` 1, `add_lps` 1) |
| IMU noise `acc_n` / `gyr_n` | 0.1 / 0.01 | 0.02065 / 0.00519 |
| fast_gicp `LeafSize`, `MaxDistance` | 0.5, 60 | 0.3, 70 |
| LOAM line / plane resolution | 0.2 / 0.4 | 0.1 / 0.2 |
| Global node; Scan Context radius / threshold; `floorHeight` | `global_octree`; 80 / 0.4; 12 | `global_ikdtree`; 5 / 0.1; 3.5 |

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/lvio/points_xyzirt` (Velodyne layout, sorted by time, zero returns removed) | `/lvio/points_xyzirt` (the Livox scans as XYZIRT; `/livox/lidar` is a Livox CustomMsg) |
| IMU | `/alphasense_driver_ros/imu` (200 Hz) | `/livox/imu` (200 Hz, g) → ×9.80665 relay → `/lvio/imu/data_raw` |
| Camera | `/lvio/cam0_rect/compressed` (rectified, 30 Hz) → republish → `/lvio/cam0_rect/image_raw`, `PINHOLE` 720×540 | `/lvio/d455_rect/compressed` (rectified, 15 Hz) → republish → `/lvio/d455_rect/image_raw`, `PINHOLE` 640×480 |
| Rate | the tracker publishes at `freq: 10` (shipped) | same |

The tracker converts colour to MONO8 itself. The VIO needs no IMU orientation.

## LiDAR model (the main limitation)

mVIL-Fusion does not read the cloud's `ring` and `time` fields. Both LiDAR nodes (`lidar_compensator` and
`feature`) rebuild them:
- **ring** from the elevation: `int((elevation − lower) · (N − 1)/(upper − lower) + 0.5)`; points outside the
  range are dropped;
- **time** from the azimuth: `0.1 · (azimuth − first point's azimuth) / 2π`, i.e. one clockwise turn per scan.
  The estimator deskews with it, to the end of the scan.

`~sensor_type` selects the elevation model. It offers only:
- 16: −15..15°, the default, and what the shipped launch files use;
- 32: HDL-32, −30.67..10.67°;
- 64: HDL-64, −24.9..2°;
- 320: VLP-32C.

Neither of our LiDARs is among them. The runs keep **the shipped default, 16** (minimal changes). Adding a model
would be a code change. Measured on one scan (notes/31 §3):

| | COCO OS0-128 | BUNKER Mid-360 |
| --- | --- | --- |
| Elevation range | −45..45° | −7..52° |
| Points kept by model 16 (32 / 64) | 45 % (58 / 37) | 47 % (40 / 22) |
| Time from azimuth | valid: one clockwise turn per 0.1 s | **wrong**: ~18 turns per 0.1 s (every 10 ms slice covers all azimuths), so the deskew is wrong |
| Rings | ~2.8 beams per 2° pseudo-ring | no beam structure; pseudo-rings mix the 4 lines |

The A-LOAM features of the middle stage come from these pseudo-rings.
- On COCO they mix ~3 beams.
- On BUNKER they are also mis-deskewed.
- In the indoor setting (BUNKER), the LOAM pose feeds back into the VIO window (`add_lps`).
- The fast_gicp ICP does not use rings.

## Run model

Play mode: the bag is played into the running nodes, as for the authors' demo.
- `run.sh` → `config/mvil_fusion.launch` (COCO) or `config/bunker/mvil_fusion.launch` (BUNKER).
- These are the shipped launch files with: our config, the LiDAR topic, the output folder, `save_map` 1, the image
  republish (and the BUNKER IMU relay), and `output="screen"` (shipped: `log`) so the nodes' output reaches
  `logs/launch.log`.
- RViz: the shipped `config/vils_rviz_config.rviz`.
- On SIGINT the global node writes `Backend.txt` and `Map.pcd` (its destructor), if it is still alive.
- Recorded:
  - `/velodyne_cloud_registered`: the exported map;
  - for diagnostics, `/aft_mapped_to_init` (= `Midend.txt`) and `/vils_estimator/odometry` (= `Frontend.txt`).

### Time stamps

The estimator takes the cloud's header stamp as **mid-scan**: `tls = tm − 0.05`, `tle = tm + 0.05`; the
"lidar time on start" lines are commented out (`estimator.cpp`). It deskews the cloud to the scan end.

Our clouds are stamped at **scan start** (`time` 0..0.1 s from the header). Run as is: the stamp is not shifted.
- The LiDAR poses (`Midend.txt`) are those of the deskewed cloud, i.e. of the scan end, stamped with the header.
- Even with the authors' mid-scan stamps they would lag by 0.05 s.

## Configuration

`config/mvil_fusion.yaml` (COCO) = the shipped outdoor yaml; `config/bunker/mvil_fusion.yaml` (BUNKER) = the
shipped indoor yaml. Only sensor facts change:
- topics; `image_width/height`; `projection_parameters` of the rectified image; `distortion_parameters` 0;
- `extrinsicRotation/Translation` = T_IC, the camera pose in the IMU frame (VINS), `estimate_extrinsic` 1 as
  shipped:
  - COCO: Kalibr cam0 (as lviorf);
  - BUNKER: `bunker_calibration.yaml` (as lviorf);
- `gt_rli/gt_tli` = T_LI, the IMU pose in the LiDAR frame (p_L = R p_I + t). It is used as the LiDAR-IMU extrinsic:
  `RLB = RLI` in `estimator.cpp`, since `USE_ES` (online estimation) is off.
  - COCO: as lviorf `params_lidar.yaml`;
  - BUNKER: `T_lidar_imu`.
- `gt_rlc/gt_tlc` = T_LC, the camera pose in the LiDAR frame, used for feature depth:
  - COCO: T_LI·T_IC;
  - BUNKER: `T_lidar_camera`.
- `td`: COCO 0.0018 (Kalibr), BUNKER −0.03 (`bunker_calibration.yaml`); `estimate_td` 1 as shipped.

Conventions checked: the shipped values satisfy R_LC = R_LI·R_IC (to 4e-7). Ours are computed and checked by
`notes/scripts/mvil_fusion_extrinsics.py`.

Kept as shipped:
- `g_norm` 9.795;
- IMU noise, feature tracker, solver, fast_gicp and LOAM parameters;
- `PBC_*` (used only with `estimate_extrinsic` 2) and `PLB_*` (only with `USE_ES`);
- `use_mynteye_adapter` (read by no code).

## Build (Dockerfile)

Ubuntu 18.04, ROS Melodic desktop-full, apt Ceres (1.13), GTSAM 4.0 from its PPA (as `lvi-sam_melodic`).

**fast_gicp.** `vils_estimator` and the two global nodes link `vils_estimator/src/lidar_functions/fast_gicp/build/
libfast_gicp.a`, which the repository does not contain. The README does not mention it.
- The repo ships fast_gicp as `lidar_functions/fast_gicp-master.zip` (SMRT-AIST `7798ac5`).
- `lidar_functions/fast_gicp/` holds only its headers, edited by the authors (`EIGEN_MAKE_ALIGNED_OPERATOR_NEW`).
- The Dockerfile copies the zip's `src/` and `CMakeLists.txt` next to those headers and builds them with plain
  CMake (ROS not sourced, so `add_library` stays static; `BUILD_apps` OFF).

Then `catkin_make` (all five packages).

## Outputs

In the output folder (`vils_folder` / `save_directory` = `/lvio/out/`):
- `Frontend.txt`: VIO body (IMU) pose per processed image, TUM;
- `Midend.txt`: LOAM LiDAR pose per scan, TUM (the evaluated trajectory);
- `Backend.txt`: optimised keyframe LiDAR poses, TUM (on shutdown; missing if the global node crashed);
- `Map.pcd`: the global node's map (on shutdown; missing if the global node crashed);
- `ex_results.txt`: the camera-IMU extrinsic over time.

## Export (Step 4, `export.yaml`)

- Trajectory: `Midend.txt` (tum_file). Body = the LiDAR, so `lidar_extrinsic` is identity.
- Map: `/velodyne_cloud_registered` accumulated. These are the local mapper's deskewed full-resolution scans
  (the points the ring model keeps), each placed with its `Midend.txt` pose. Its intensity field holds the
  pseudo-ring index.
- Not exported: the global node's `Backend.txt` and `Map.pcd`. They are written only on shutdown, and on reg-1 the
  node segfaulted during the run (see Results), so an export that needs them would lose the whole run.

## Results

Runs of 2026-12-05, with RViz, shipped settings (COCO outdoor, BUNKER indoor).

| Sequence | APE | RPE | Rot. RMSE | Coverage | Map (BUNKER) |
| --- | --- | --- | --- | --- | --- |
| reg-1 | **1.910 m** (max 24.9 m) | 5.92 % | 8.37° | 99.9 % | P 0.148, R 0.280, F 0.193, Chamfer 0.315 m |
| quad-easy | **0.417 m** (max 0.90 m) | 3.92 % | 2.97° | 97.6 % (starts 4.5 s late: the VIO needs motion to initialise) | — |

**reg-1 breaks at the robot's second stop.** The cause is the zero-velocity path of the indoor setting
(`estimator.cpp`, constraint mode 4, used only with `add_lidar2lidar` 1):
- At the first stop (bag 576 s) it stores the LiDAR pose.
- It re-arms only in mode 3 ("Start Moving again", i.e. when the VIO drifts against the ICP). The robot drove off
  with a consistent VIO (mode 2), so it never re-armed.
- From the second stop (644 s) on, each zero-velocity scan resets the LiDAR pose to the first stop's pose
  (19 m away): "Not First time zero!!!!!!", 40× in the evaluated run.
- `Midend.txt` alternates between the two positions. Through `add_lps` the jumps reach the VIO: "big z
  translation" and VINS restarts, each restarting the world frame.
- In a first run (same settings) `global_ikdtree` segfaulted during those restarts. In the evaluated run it
  survived. reg-1 is not deterministic: the two runs had 8 and 5 VIO restarts.

**quad-easy** runs through without a restart.
- The error is spread over the run, mostly horizontal (0.2–0.6 m per 20 s window).
- Best time shift +0.14 s: the poses are those of the scan end, stamped with the scan start (see Time stamps).
  Corrected for it, APE would be ~0.411 m, so the shift explains little.
- `global_octree` aborted 6 s into the bag on a PCL 1.8 assertion (`genOctreeKeyforPoint`). Nothing evaluated
  depends on it.

Both sequences: the first seconds after initialisation have VINS restarts on "big IMU acc bias estimation"
(3–7 m/s², reg-1) before the estimate settles. On reg-1 this happens before the ground truth starts.

### Diagnostics (scratch results, not the reported numbers)

| Variant | quad-easy | reg-1 |
| --- | --- | --- |
| shipped (reported) | 0.417 m, 0 restarts | 1.910 m, 5 restarts, 40 pose resets |
| `estimate_extrinsic` 0 (the yaml documents it for "accurate extrinsic parameters") | 0.433 m, 5 restarts | 1.998 m, 3 restarts, 18 pose resets |
| indoor without LiDAR feedback (`add_lidar2lidar` 0, `add_lps` 0) | — | 0.520 m, 0 pose resets |

- `estimate_extrinsic` 0 is not better, so the shipped 1 stays.
  - With 1, the online camera-IMU estimate moves from the calibration: quad-easy ~3 cm / 0.7°; reg-1 z
    −0.08 → +0.02…+0.07 m, ~1.5°.
  - It is written back into the global `RIC/TIC`, so VINS restarts begin from the moved values.
- Without the LiDAR feedback, reg-1 does not break (0.520 m). This confirms that the breakdown is the indoor
  setting's zero-velocity / LOAM feedback path. It is not reported: the indoor setting is the authors' setting for
  reg-1.
