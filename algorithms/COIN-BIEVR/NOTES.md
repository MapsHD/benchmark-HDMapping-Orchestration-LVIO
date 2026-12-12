# COIN-BIEVR: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-COIN-BIEVR-extended`, pinned at `e271d72` (2026-12-03), 3 commits.
- ROS Noetic / Ubuntu 20.04, built as the fork's `docker/Dockerfile_ros1`. BSD-3.
- Analysis and plan: `notes/34-coin-bievr-plan.md` (git-ignored). Its predecessor BIEVR-LIO was inspected and
  skipped (`notes/33`: no image term at all).

## Summary

COIN-BIEVR ("3D Intensity Mapping for Robust LiDAR-Inertial Odometry", Pfreundschuh et al., ETH ASL, ICRA 2026
workshop) is the intensity follow-up of BIEVR-LIO, by the COIN-LIO authors.
- **LiDAR-inertial core (BIEVR-LIO):** a sliding-window least-squares estimator (Ceres; IMU factors over a 10 s
  window) that registers each deskewed scan against a voxel map. Each 0.5 m voxel stores its surface as an oriented
  height ("bump") image with 5 cm pixels. "Informed sampling" keeps high-resolution points only where the map has
  informative geometry. In this fork, the geometric residual uses Huber first, then Geman-McClure (see below).
- **Photometric term:** each scan is projected into a 2-D LiDAR intensity image (destagger, FIR line removal,
  brightness filter), and every voxel image has an intensity layer. A photometric residual is added in the 100
  voxels per scan whose texture runs along the direction the geometry cannot resolve.
- **No camera.** It uses only the LiDAR and its IMU. It is in the same class as COIN-LIO and RI-LIO (an image made
  from the LiDAR intensity, with photometric residuals). The user decided on 2026-12-06 to add it ("go with your
  recommendations").

### The fork ("extended")

| Commit | Author | Change | Effect here |
|---|---|---|---|
| `c26f92d` 2026-11-23 | Patrick Pfreundschuh | initial commit (the ethz-asl/COIN-BIEVR code) | – |
| `d1b2d6a` 2026-11-28 | Josgonmar | IMU-rate odometry `/coin_bievr/imu/odom`: a propagator that never feeds back, plus a threaded synchronizer | none: only `process_topics` uses the thread; `process_bag` stays synchronous |
| `e271d72` 2026-12-03 | jmgonzalez (CATEC) | two-phase robust kernel: Huber, then Geman-McClure (`gm_scale` 0.03) on the geometric residual | **on**: the shipped `params.yaml` sets `huber_then_gm: True` (and `publish_all_clouds: True`) |

Its README says the two-phase kernel "is off by default", but the shipped `params.yaml` turns it on (the loader's own
default is off). Under the benchmark's minimal-changes rule (shipped defaults; change only what is needed to
run on our data), the shipped `params.yaml` is used as is.

It needs **no source patches**. The LVIO benchmark only adds the configs and launch files in `config/`.

## Inputs

| | COCO | BUNKER |
|---|---|---|
| Shipped config used | `ncd.yaml` (Newer College, OS0-128), as shipped | `grandtour_livox.yaml` (Livox Mid-360) with the BUNKER sensor facts |
| LiDAR | `/os_cloud_node/points`: organized 128 × 1024, `t` u32 ns, `intensity` f32. The `ouster` projector needs the full organized scan. | `/lvio/livox/lidar`, `livox_ros_driver/CustomMsg` (gen1; base stamp = header stamp, which equals the timebase on BUNKER, notes/28). Intensity = reflectivity. Projector `spherical` 740 × 80, −10…50°. |
| IMU | `/os_cloud_node/imu` (Ouster, 100 Hz, m/s²; autodetected, `normalized: -1` default) | `/livox/imu` (200 Hz, **g**): `imu.normalized: 1` (the shipped GrandTour value 0 is for its m/s² topic) |
| Camera | – | – |
| `T_IMU_LIDAR` | shipped `[-0.00625, 0.011775, -0.007645]`, R = I: matches the Ouster metadata for `os_sensor` (see COIN-LIO's NOTES.md) | shipped `[-0.011, -0.02329, 0.04412]`, R = I: identical to BUNKER's (`steps/1_prepare_data/bunker_calibration.yaml`) |
| Ranges | 0.5–100 m (shipped) | 1 m (shipped template) – 100 m (loader default) |
| Intensity scale | shipped 0.5, "90th percentile near 230". quad-easy, 30 scans: raw p90 447, × 0.5 = **224**. | template 2.5 for the Mid-360. reg-1, 34 scans: raw p90 80, × 2.5 = **200**. Kept. |

The NC config was made for this dataset: `u_shift: 31` is the NC column offset (RI-LIO), and the `offset_lut` is the
OS0-128 `pixel_shift_by_row`. COCO uses it unchanged.

BUNKER changes, all sensor facts: the two topics, `imu.normalized`, and the shipped
`masks: [[0, 0, 700, 20]]` removed. That mask blanks a fixed region of the GrandTour rig's intensity image (its
mount), which is not a Mid-360 fact.

Both configs add `debug.trajectory_path: /lvio/out/trajectory.tum`. The loader merges `params.yaml` and the sensor
config per key, the sensor config winning, so `params.yaml` stays the shipped file of the package.

## Run model: offline

`process_bag` reads the common bag itself, synchronously and as fast as it can, then exits. The README calls it "the
preferred choice for offline evaluation and reproducing results". Nothing can be dropped when it runs slower than
real time. `required="true"` ends the launch when it exits. RViz uses the package's `rviz/config.rviz`. Its
`nvblox_rviz_plugin/NvbloxMesh` display fails to load (nvblox is not built; `publish_intensity_map` is off), which is
harmless.

Speed (all cores, RViz on): quad-easy, 199 s of data, in 65 s; reg-1, 347 s, in 22 s (about 5 ms per scan).

The log is large (its `dashboard` redraws a status screen with ANSI clears after every scan): 7 MB on quad-easy.

## Configuration

| File | What |
|---|---|
| `config/coin_bievr.launch`, `config/bunker/coin_bievr.launch` | the shipped `process_bag.launch`, with absolute config paths |
| `config/ncd.yaml` | the shipped `ncd.yaml` + `debug.trajectory_path` |
| `config/bunker/mid360_bunker.yaml` | the shipped `grandtour_livox.yaml` + the BUNKER sensor facts + `debug.trajectory_path` |
| params | the package's own `config/params.yaml` (`$(find coin_bievr_ros)/../../config/params.yaml`), unchanged |

## Build (Dockerfile)

`coin-bievr_noetic`: `osrf/ros:noetic-desktop-full` and the fork's scripts in its order: `install_deps_ros1.sh`,
`install_ceres.sh` (Ceres 2.2.0), `setup_workspace_ros1.sh`, `install_livox_ros1.sh` (Livox-SDK/SDK2 and both
drivers, unpinned as upstream), `build_ros1.sh`. The fork is cloned at the pinned commit instead of upstream's
`COPY` of the build context. It runs as root in `/catkin_ws`, not a host user. The build log must show
"livox_ros_driver found, enabling Livox (gen1) support". About 2 minutes.

## Outputs

- `trajectory.tum`: `Pipeline::logTUM` (`pipeline.cpp:240`): `T_W_I`, the IMU pose at the end of each scan after
  registration, 10 Hz. World `odom`: the first IMU pose, gravity aligned at initialisation (0.2 s static window).
- No map file: the voxel map is only published (`/coin_bievr/points/*`), and offline mode records nothing.

## Export (Step 4, `export.yaml`)

- Trajectory: `tum_file` `trajectory.tum`. Body = the LiDAR's IMU (Ouster `os_imu` / Livox IMU);
  `lidar_extrinsic` = `calibration` `T_IMU_LIDAR` from the run's config copy.
- Map: `reconstruct` (as MINS): the common bag's `/lvio/points_xyzirt`, each point placed with the trajectory at its
  own time, with `T_IMU_LIDAR` and the algorithm's range limits.

## Results

Runs of 2026-12-06 (RViz on), Steps 4–8 for coin-bievr only:

| Sequence | APE [m] | RPE [%] | Coverage | Map F-score | Notes |
|---|---|---|---|---|---|
| quad-easy | 0.070 | 1.31 | 100 % | – | 1988 poses, 246.6 m |
| reg-1 | 0.113 | 0.48 | 100 % | 0.465 | 3473 poses, 209.6 m; ends 1 cm from its start |

- quad-easy is near the best of the benchmark (SR-LIVO 0.067, CLIC 0.068, RI-LIO 0.068, Omni-LIVO 0.071).
- reg-1 is behind SE3-LIVOM (0.050), Instant-LIVO (0.056), Omni-LIVO (0.071) and PA-LVIO (0.075), and ahead of
  R2LIVE (0.174).
- reg-1 map (Step 8, against FARO): P 0.473, R 0.456, F 0.465, Chamfer 0.190 m. The map is rebuilt from the bag's
  scans with the trajectory, not COIN-BIEVR's own. Step 7 fit: RMSE 0.113 m over 3275 nodes, as Step 5.
- Reference F-scores: PA-LVIO 0.534, Instant-LIVO 0.515, Omni-LIVO 0.509, R2LIVE 0.399.
- Only the first scan of each run is dropped (it starts before the first IMU sample). No "Skipping photometric
  preprocessing" errors: the photometric term ran on every scan.

