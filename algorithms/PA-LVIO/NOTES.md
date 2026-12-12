# PA-LVIO: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-PA-LVIO`, pinned at `5746618` (2026-11-06, "Release the source codes"; i2Nav-WHU, author
Hailiang Tang). ROS Noetic / Ubuntu 20.04, with the authors' own Dockerfile and library tarballs in the fork.
Paper: Tang et al., "PA-LVIO: Real-Time LiDAR-Visual-Inertial Odometry and Mapping with Pose-Only Bundle
Adjustment", arXiv 2603.16228 (2026; the preprint is in the repo's `paper/`). GPLv3, academic use only.
Analysis and plan: `notes/28-pa-lvio-plan.md` (git-ignored).

## Summary

PA-LVIO is a sliding-window factor-graph LVIO (Ceres 2.2) with IMU preintegration.
- **Pose-only bundle adjustment** for the frame-to-frame LiDAR and visual factors. The visual factors include a
  **LiDAR-depth factor** (`visual.is_use_lidar_depth`).
- A **marginalisation-free frame-to-map LiDAR factor** (`lidar.is_use_frame_to_map`; ikd-Tree map of marginalised
  keyframes).
- **Online LiDAR–IMU and camera–IMU extrinsic and time-offset estimation** (all four on in every shipped config).
- **The visual front end runs on the GPU only**: CLAHE, good-features and pyramidal LK flow through OpenCV CUDA
  (`lvio/visual/tracking.cc:54-68, 689, 805, 930`). There is no CPU path, so the container needs the NVIDIA GPU.

It needs **no source patches**. The LVIO benchmark adds, without changing PA-LVIO:
- a CUDA 12.8 base image instead of the authors' CUDA 11.4 (the benchmark GPU needs it, see Build);
- on BUNKER, an IMU relay into PA-LVIO's front-right-down frame (180° about x, g → m/s²);
- `is_save_pointcloud: true` for its own map (as lviorf's `savePCD`).

The harness gained `LVIO_GPU=1` (`docker run --gpus all`) for it. Step 5 gained a quaternion form of
`lidar_extrinsic`, and Step 4 gained `binary_compressed` PCD reading.

## Inputs, decisions

| | COCO | BUNKER |
| --- | --- | --- |
| Template | upstream `config/lvio_r3live.yaml` | the same |
| LiDAR | `/os_cloud_node/points`, `lidar_type` 3 (Ouster: `t` u32 ns, `ring` u8), `scan_line` 128 | `/lvio/livox/lidar` CustomMsg, `lidar_type` 1, `scan_line` 4; its tag filter keeps 0x00 / 0x10, so the Mid-360 needs no patch |
| IMU | `/alphasense_driver_ros/imu`, 200 Hz, **as is**: already z down, m/s² (mean acc at rest ≈ (−0.6, −0.2, −9.6)) | `/livox/imu` 200 Hz, through `lvio_imu_virtual_frame.py`: rotation diag(1, −1, −1), × 9.80665 → `/lvio/imu/frd` |
| Camera | `/lvio/cam0_rect/compressed`, 720×540, 30 Hz (every frame) | `/lvio/d455_rect/compressed`, 640×480, 15 Hz (every frame) |
| `td_b_c` (t_b = t_c + td) | 0.0018 (Kalibr, as FAST-LIVO) | −0.03 (`bunker_calibration.yaml`) |

- **Template.** `lvio_r3live.yaml` is the authors' handheld Livox-with-built-in-IMU config. Its IMU model (arw 1,
  vrw 2, gbstd 100, abstd 200) is for a consumer MEMS IMU (the Avia's BMI088). COCO's Alphasense has a BMI085 and
  the Mid-360 an ICM40609. Frame-to-map and LiDAR depth are on, as in the paper.
  - The other shipped configs: `lvio_i2nav.yaml` (Hesai AT128 128-line, tactical-grade ADIS16465, frame-to-map and
    LiDAR depth off) and `lvio_mars.yaml` (Avia on a UAV).
  - Kept from the template: `point_filter_num` 3, `nearest_distance` 0.5, `farthest_distance` 300,
    `downsample_size` 0.5, window 10, all noise and optimiser values.
- **IMU frame.** PA-LVIO uses the IMU message as is, in a front-right-down frame with gravity (0, 0, +9.793601)
  (`lvio.h:126`); there is no scaling. The README asks the same conversion for its Livox datasets ("change the IMU
  data into the front-right-down format"). Only z down matters for the levelling: heading starts at 0.
- **Image rate.** Tracking runs on every image; visual keyframes are at least 0.096 s apart (`tracking.h:117`). So
  the native rates are kept: no drop node.
- **Extrinsics** are quaternions (x, y, z, w), `p_b = q_b_x * p_x + t_b_x`. They are computed from the values the
  other algorithms use by `notes/scripts/pa_lvio_extrinsics.py` (git-ignored). Both follow the shipped pattern:
  LiDAR ≈ 180° about x, camera ≈ [0.5, 0.5, 0.5, 0.5].

## Run model

Play mode with the shipped online launch file (`launch/lvio.launch`: `is_read_bag` false, so it subscribes to the
played topics).
- The alternative, its bag reader (`lvio_play.launch`), cannot pass BUNKER's IMU through the relay.
- The paper also evaluates "in real-time mode".
- `run.sh` sets `LVIO_GPU=1`.

Shutdown: `main.cc` installs its own SIGINT handler. The check thread runs `setFinished()`, which joins the fusion
thread; the fusion thread saves `lvio_map.pcd` and `lvio_rgb_map.pcd`. Then `ros::shutdown()`, and the node exits by
itself. If the back end lags, data still buffered at the SIGINT is dropped, so `run.sh` sets
`LVIO_DRAIN_SECONDS=60` (the session's default is 10 s): see Results, RViz.

Initialisation (`lvio.cc:1255-1410`) needs ≥ 1 s of IMU and then **motion: an IMU-integrated speed above 0.2 m/s**.
While the sensor is static it only accumulates the LiDAR map. Position starts at 0 and heading at 0; roll and pitch
come from static levelling (ZUPT, on by default).

## Configuration

`config/pa_lvio.yaml` (COCO) and `config/bunker/pa_lvio.yaml` are `lvio_r3live.yaml` with:
- **LVIO:** `outputpath: /lvio/out`, `is_make_outputdir: false` (no `T<date>` subfolder), `is_read_bag: false`,
  `is_save_pointcloud: true`;
- **sensor facts:** topics, `lidar_type`, `scan_line`, camera `intrinsic` / `distortion` (0, rectified) /
  `resolution`, `q_b_c` / `t_b_c` / `td_b_c`, `q_b_l` / `t_b_l`.

The launch files (`config/pa_lvio.launch`, `config/bunker/pa_lvio.launch`) are `lvio.launch` with:
- the yaml from the run's `config/`;
- `required="true"`;
- the optional RViz with the repo's `config/lvio-rviz.rviz`;
- on BUNKER, the IMU relay.

## Build (Dockerfile)

The fork's `docker/Dockerfile`, with the same tarballs and cmake options. Differences:
- **Base `nvidia/cuda:12.8.1-devel-ubuntu20.04`** instead of `nvidia/cudagl:11.4.2-devel-ubuntu20.04`. The benchmark
  GPU (RTX 5070 Ti) has compute capability 12.0, which needs CUDA ≥ 12.8; with 11.4 only PTX JIT at every container
  start would be possible. The paper's own machines are an RTX 5090 / 5080 (also Blackwell).
- OpenCV is built for `OPENCV_CUDA_ARCH_BIN` only (build ARG, default 12.0).
- No mainland-China mirrors, no extra user, no zsh; RViz added (after OpenCV, so OpenCV is configured as in the
  authors' image).
- `OpenCV_DIR` points PA-LVIO at the CUDA build (ros-noetic-perception also installs OpenCV 4.2).
- `livox_ros_driver` is in its own workspace (`/root/catkin_ws`), which PA-LVIO's (`/root/workspace`) overlays, as
  in the authors' image.

## Outputs

In the run's output dir:
- `trajectory.csv`: **TUM** despite the name (`t x y z qx qy qz qw`, spaces), one IMU-body pose per IMU sample,
  written while it runs;
- `lvio_map.pcd`, `lvio_rgb_map.pcd` (on shutdown, binary_compressed);
- `lvio.log`, `lvio.yaml` (its config copy), `visual_*.txt`, `lidar_*.txt`, `LVIO_IMU_ERR.bin`, `LVIO_STD.bin`;
- `recorded-pa-lvio.bag`: `/lidar/pose` (diagnostics).

## Export (Step 4, `export.yaml`)

- Trajectory: `tum_file` `trajectory.csv`; body = the (FRD) IMU. Step 5 moves it to the LiDAR with `q_b_l` /
  `t_b_l`, read from the run's config as a quaternion (`rotation_quat_xyzw`).
- Map: `pcd` `lvio_map.pcd`, intensity: the full undistorted scan of every marginalised LiDAR keyframe at its final
  pose, random 1/10 sample (`lidar_map.cc:497-512, 654-673`).

## Results

First runs 2026-12-05 (headless, rate 1.0). Image build 623 s, 20.7 GB.

| Sequence | APE [m] | RPE [%] | APE rot [deg] | Coverage | Run (bag) |
| --- | ---: | ---: | ---: | ---: | --- |
| quad-easy | 0.076 | 1.92 | 1.36 | 100 % | 228 s (199 s) |
| reg-1 | 0.075 | 0.72 | 0.58 | 100 % | 372 s (345 s) |

reg-1 map (Steps 7–8):
- Step 7 fit RMSE 0.075 m (vs Step 5: 0.001°);
- P 0.612, R 0.474, **F 0.534**, Chamfer 0.167 m (map → FARO 0.081, FARO → map 0.252), Hausdorff 16.91 m;
- 658,770 of 1,305,831 points.

Observations:
- **Trajectory file.** No duplicate, out-of-order or missing stamps: IMU rate, 199.8 Hz / 200.15 Hz. The suspected
  write race (notes/28 §7) does not show.
- **Start.** On both sequences the IMU-integrated speed passed 0.2 m/s within the first second, so there was no
  static levelling ("Get roll ... without zero velocity"). reg-1: pitch −15.7°, as the ≈ 15° tilt the other
  algorithms see. Output starts 0.15 s (quad-easy) and 19.6 s (reg-1, whose ground truth starts late) before the
  ground truth.
- **Real time.** On COCO the back end falls behind: up to 214 images and 72 scans buffered, ≈ 7 s, around 2/3 of the
  bag. The cost is the Ouster OS0-128 (LiDAR depth projects ≈ 516k points per visual keyframe) and the 30 Hz camera.
  The backlog cleared before the SIGINT: the trajectory ends 0.13 s after the ground truth. On BUNKER there was no
  backlog.
- **RViz.** The benchmark runs above were headless (`LVIO_RVIZ=0`). The shipped `config/lvio-rviz.rviz` keeps
  `/lidar/rgb_map`, `/lidar/map` and `/visual/fixed` for 200 s (Decay Time). In the container RViz renders in
  software (Mesa; the `libGL error ... iris` lines are harmless), so on quad-easy it competes with PA-LVIO for
  the CPU. The backlog then reached 450 images / 151 scans (≈ 15 s). With the old 10 s drain the SIGINT cut the
  last 4.6 s (trajectory 194.4 s instead of 199.0 s); `LVIO_DRAIN_SECONDS=60` fixes it.
  - A repeat with RViz and the 60 s drain gave the same trajectory span (39,754 poses, same first and last
    stamps) and the same result: APE 0.076 m, RPE 1.92 %, coverage 100 %. RViz changes only the timing.
- **Tracking.** "Tracking lost" 2 times (quad-easy, both during visual initialisation) and 11 times (reg-1).
- **Online calibration** moves the extrinsics by a few cm by the end. COCO: LiDAR t (−0.057, −0.032, −0.033) →
  (−0.038, −0.011, −0.021), camera t (0.049, 0.047, −0.009) → (0.018, 0.023, −0.043). reg-1: LiDAR t (−0.011, 0.023,
  −0.044) → (−0.048, 0.014, −0.068), camera td −0.03 → −0.017 s. Step 5 uses the configured LiDAR extrinsic, as for
  every algorithm.
- **Map files are large.** quad-easy: `lvio_map.pcd` 19.1 M points (282 MB), `lvio_rgb_map.pcd` 48.1 M (770 MB,
  unused). reg-1: 6.0 M and 9.2 M. Step 4 reads the binary_compressed PCD in seconds and voxelises it (0.05 m).
- **quad-easy vs the others.** Slightly behind the ~0.068 m group (APE 0.076, rotation 1.36° vs ≈ 0.85°). Its RPE
  (1.92 % vs ≈ 1.35 %) is also higher on reg-1 (0.72 % vs 0.35–0.45 % for SE3-LIVOM, Instant-LIVO, FAST-LIVO2): the
  evaluated poses are the IMU-rate INS propagation, not the smoothed window states.
