# RI-LIO: notes for the COCO (Newer College) dataset

Repo: `mwlasiuk/mw-RI-LIO`, pinned at `8473df6`, with its `ikd-Tree` submodule at `e2e3f4e`. It is RoboFeng/RI-LIO
with no own commits. ROS Noetic. Paper: Zhang et al., "RI-LIO: Reflectivity Image Assisted Tightly-Coupled
LiDAR-Inertial Odometry", RA-L 8(3), 2023. Plan and analysis: `notes/14-ri-lio-plan.md` (git-ignored).

## Summary

RI-LIO is **LiDAR-inertial**: FAST-LIO2 plus a photometric term on the Ouster **reflectivity image**. It
uses no camera.
- Each scan, it samples 4000 random pixels of the organized cloud. These are the only points it uses.
- The iterated EKF combines point-to-plane residuals with photometric residuals: the reflectivity of the
  nearest map point against the current reflectivity image at that point's projection.

Benchmark rule: the repository's defaults, with only the changes needed to run on our data.
- Upstream odometry source: **no patches.** The build adds the missing jsoncpp link through a CMake flag.
- Upstream parameters: **3 changes**, all inputs: the cloud topic and the two sensor files.
- Our input: **1 adapter**, reflectivity 16 → 8 bit.
- Upstream offline calibration tool: **1 fix** (its wrap test), used once to make the sensor file.

## Inputs (from the common bag)

| Sensor | Topic | Notes |
| --- | --- | --- |
| LiDAR | `/os_cloud_node/points` → `lvio_ouster_reflectivity8.py` → `/lvio/os_points_refl8` | native Ouster, organized 128 × 1024, `os_sensor`. Its fields are exactly RI-LIO's `ouster_ros::Point` |
| IMU | `/os_cloud_node/imu` (100 Hz) | Ouster internal IMU, the shipped topic |
| Camera | – | not used |

RI-LIO destaggers the cloud itself, using `pixel_shift_by_row` from the metadata file.

### Why the reflectivity adapter (`lvio/lvio_ouster_reflectivity8.py`)

RI-LIO stores the reflectivity image as 8 bit (`preprocess.cpp`: `ref_img.at<uint8_t>(v, u) = pt.reflectivity`).
It was made for Ouster firmware 2.x, whose calibrated reflectivity fits in 8 bits.

The Newer College Ouster runs firmware v1.14. Its reflectivity is a 16-bit uncalibrated value: on
quad-easy, median 8019, p99 24535, and 97.8 % of the values are above 255.
- Cast to `uint8`, the image keeps the low byte, which is noise: the horizontal neighbour correlation is
  0.39.
- The map keeps the full value, so the photometric residual compares 0–255 pixels with values in the
  thousands (median |error| 5632).
- In a 90 s scratch run with this raw input, the filter diverged after 63 scans: APE 125 m.

The node rewrites the field to `value >> 8`, the plain 16 → 8-bit conversion, with no data-fitted
parameter.
- The image is then clean: neighbour correlation 0.85, p50 22 / p99 97. That is the same order as
  calibrated reflectivity, 0–100 for Lambertian surfaces.
- Nothing else in the cloud changes.
- The node stops the run if there is no UINT16 `reflectivity` field.

### Sensor files (`config/`, copied into each run's `config/`)

- `coco_metadata.json`: NC's Ouster metadata `os_newer_college.json`, verbatim from mw-COIN-LIO's `config/`
  (OS-0-128, FW v1.14, 1024x10). RI-LIO reads from it the image size, `pixel_shift_by_row`, the first and
  last beam altitudes, and `lidar_origin_to_beam_origin_mm`.
- `coco_projection_calibration.json`: per-ring azimuth and altitude pixel offsets of RI-LIO's projection
  model.
  - Made with upstream's `CorrectProjection` on the quad-easy common bag, as README §6 says to do for a
    new sensor. To regenerate it: `make_calibration.sh <common bag>`.
  - One file serves all 4 sequences, which share one sensor.

RI-LIO opens both files as `ROOT_DIR + path`, where `ROOT_DIR` is the package source folder fixed at
compile time. `config/ri_lio.launch` therefore passes a path relative to it that reaches `/lvio/out/config/`.
`run.sh` stops if either file is missing, because RI-LIO itself would only log an error and then drop every
scan.

**The calibration tool's wrap fix (Dockerfile):**
- `CorrectProjection` unwraps an azimuth bias only beyond ±`floor(W/1000)·1000` = ±1000 px.
- NC's offset is about 31 px, so a sample across the image seam gives −993 and is averaged in as it is.
  Unfixed, the tool gives −16 … +31 px depending on the ring.
- With the unwrap at ±W/2, every ring gets 30–31 px. That equals the metadata prediction
  (`pixel_shift − beam_azimuth·W/360` = 30.7–31.7) and COIN-LIO's NC `u_shift: 31`.
- The authors' sensor has a 12 px offset, so the bug never showed for them.
- `rilio_mapping` is not changed.

## Configuration (`config/ri_lio.launch`)

It includes the shipped `launch/mapping_ouster128.launch` (with `config/ouster128.yaml`) unchanged and sets
three keys after it:

| Key | Shipped | Here | Why |
| --- | --- | --- | --- |
| `common/lid_topic` | `/os_cloud_node/points` | `/lvio/os_points_refl8` | adapter output |
| `preprocess/metadata_json` | `config/metadata_RILIO.json` | `coco_metadata.json` | NC sensor |
| `preprocess/calibration_json` | `config/lidar_calibration_RILIO.json` | `coco_projection_calibration.json` | NC sensor |

Everything else stays as shipped:
- `imu_topic` (the same name);
- `blind: 4`, `select_num: 4000`, `res_ratio: 0.0015`, filters 0.5 m, `max_iteration: 5`, `det_range: 150`;
- the covariances, and `extrinsic_T` / `extrinsic_R` (below);
- `show_ref_img: true`, `runtime_pos_log_enable: 1`, `pcd_save_en: false`.

RViz uses the shipped `rviz_cfg/rilio.rviz`, which includes the reflectivity image `/dense_refimg`.

### Known effects of keeping the defaults (reported, not tuned)

- **Extrinsic:** shipped `extrinsic_T: [-0.006253, 0.011775, -0.07645]`, `R = I`.
  - NC's `imu_to_sensor_transform` is identical to the authors' OS1 (`[6.253, −11.775, 7.645] mm`), which
    implies z = −0.007645. The shipped z is 10× that, in both of upstream's configs.
  - Kept, as for COIN-LIO, whose shipped z is also off.
- **`blind: 4`:** sampled points closer than 4 m are dropped (the vehicle-scale default). On the quads that
  also removes the operator. It may leave few points in the narrow `stairs`.
- **Uncalibrated reflectivity:** FW 1.x reflectivity depends on range (a bright ground ellipse around the
  sensor), whereas the photometric term assumes it is view-invariant.
- **Vertical resolution:** the OS0-128 covers 90°, against 42° for the authors' OS1-128, so its image has
  coarser vertical gradients.

## Docker image (`Dockerfile`)

`ros:noetic-ros-base` plus the README prerequisites (PCL, OpenCV), jsoncpp, RViz and numpy. Additions:
- **Eigen 3.4.0**, as the README requires (Ubuntu 20.04 has 3.3.7).
  - It is installed over the system headers, because RI-LIO gets Eigen through
    `-isystem /usr/include/eigen3`.
  - 3.3.7 also compiles.
- `catkin_make -DCMAKE_CXX_STANDARD_LIBRARIES=-ljsoncpp`: upstream's `CMakeLists.txt` never links jsoncpp,
  and the link fails with `undefined reference to Json::Value…`.
- The `CorrectProjection` wrap fix (`sed`, checked).
- The adapter copied to `<pkg>/lvio/`, so roslaunch finds it as `pkg="rilio"`.
- `Log/` linked to `/lvio/out/result`. RI-LIO writes its logs there and crashes if the folder is missing
  (`fopen` without a check; `Log/` is git-ignored upstream).

Built as `ri-lio_noetic` by Step 2.

## Run model

`run.sh` → `common/docker_ros1_session.sh`, play mode. It plays `/os_cloud_node/points /os_cloud_node/imu`
and records `/Odometry` and `/cloud_registered`. `result/` receives RI-LIO's logs: `pos_log.txt`,
`time_log.txt`, `mat_out.txt`, and `rilio_time_log.csv` (written on shutdown).

## Outputs and export (`export.yaml`)

- **Trajectory:** `/Odometry` (`camera_init` → `os_imu`), one pose per scan.
  - Its header stamp is the **scan start** (`lidar_beg_time`; the end-time version is commented out next to
    it), but the pose is the state at the **scan end**.
  - Step 4 therefore takes each pose's stamp from the `/cloud_registered` published right after it in the
    same iteration, which is stamped `lidar_end_time`. That is `stamp_from: /cloud_registered` with
    `stamp_from_order: after`. The shift is +99.9 ms (98.9–100.9).
  - In the scratch run, the scan-start stamps give 0.084 m APE against 0.070 m.
- **`lidar_extrinsic`** for Step 5: the shipped extrinsic (`os_sensor` in `os_imu`).
- **Map:** the sum of `/cloud_registered`.
  - With the shipped `dense_publish_en: true`, that is RI-LIO's own deskewed sample: at most 4000 points
    per scan, outside `blind`, about 4 % of the valid points. So the map is sparser than the dense-scan
    maps.
  - Intensity = reflectivity >> 8.

## BUNKER (Bunker DVI reg-1)

Not supported (`datasets` column of algorithms.conf: `COCO`). RI-LIO needs an Ouster: the organized scan
with `pixel_shift_by_row` and the reflectivity channel. The Livox Mid-360 has neither, so map Steps 7–9
(BUNKER only) do not apply.

## Results so far (2026-12-04, quad-easy only, headless, shipped parameters)

Steps 3–6 ran without errors, twice, with the same result.

| Sequence | APE [m] | RPE [%] | Coverage | Best time shift | Poses | Map (after the 5 cm voxel filter) |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| quad-easy | **0.068** | **1.31** | 100 % | +0.01 s | 1989 of 1990 scans | 4.64 M points → 2.47 M |

- **Real time:** it keeps up (RI-LIO itself takes ~5 ms per scan). The run takes 242 s for a 199 s bag;
  the first run took 402 s, before `LVIO_SHUTDOWN_TIMEOUT=20` (see `run.sh`).
- **Map:** sharp walls, and the laps overlap.
- **Stamps:** the time shift of +0.01 s confirms them. The scan-start stamps would cost about 0.014 m
  (90 s scratch run: 0.084 against 0.070 m).

Scratch checks on the first 90 s of quad-easy (`notes/14` §8):

| Input | APE [m] |
| --- | ---: |
| raw reflectivity (upstream cast) | 125.5 (diverged after 63 scans) |
| reflectivity >> 8 (the benchmark) | 0.070 |
| >> 8, `res_ratio: 0` (photometric term off, LIO only) | 0.070 |

The photometric term is active: the poses differ by 2 cm (median). But on this geometry-rich sequence it
does not change the error. The paper's claimed gain is in degenerate geometry.
