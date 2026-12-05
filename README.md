# benchmark-HDMapping-Orchestration-LVIO (LiDAR-Visual-Inertial Odometry)

Runs LiDAR-visual-inertial odometry algorithms on one common dataset, each in its own Docker
image, and collects their trajectories and maps. It is the LVIO counterpart of
[benchmark-HDMapping-Orchestration](https://github.com/MapsHD/benchmark-HDMapping-Orchestration)
(LIO), with the same step structure and an `algorithms.conf` single source of truth.

| Algorithm | Repository built by the image |
| --- | --- |
| COIN-LIO | [mwlasiuk/mw-COIN-LIO](https://github.com/mwlasiuk/mw-COIN-LIO) |
| FAST-LIVO2 | [mwlasiuk/mw-FAST-LIVO2](https://github.com/mwlasiuk/mw-FAST-LIVO2) |
| r3live | [mwlasiuk/mw-r3live](https://github.com/mwlasiuk/mw-r3live) |
| LVI-SAM | [mwlasiuk/mw-LVI-SAM](https://github.com/mwlasiuk/mw-LVI-SAM) |
| Coco-LIC | [mwlasiuk/mw-Coco-LIC](https://github.com/mwlasiuk/mw-Coco-LIC) |
| SE3-LIVOM | [mwlasiuk/mw-se3-livom-comfort](https://github.com/mwlasiuk/mw-se3-livom-comfort) |
| FAST-LIVO | [mwlasiuk/mw-FAST-LIVO](https://github.com/mwlasiuk/mw-FAST-LIVO) |
| RI-LIO | [mwlasiuk/mw-RI-LIO](https://github.com/mwlasiuk/mw-RI-LIO) |
| Instant-LIVO | [mwlasiuk/mw-Instant-LIVO](https://github.com/mwlasiuk/mw-Instant-LIVO) |
| Omni-LIVO | [mwlasiuk/mw-Omni-LIVO](https://github.com/mwlasiuk/mw-Omni-LIVO) |
| R2LIVE | [mwlasiuk/mw-r2live](https://github.com/mwlasiuk/mw-r2live) |
| CLIC | [mwlasiuk/mw-clic](https://github.com/mwlasiuk/mw-clic) |
| lviorf | [mwlasiuk/mw-lviorf](https://github.com/mwlasiuk/mw-lviorf) |
| SR-LIVO | [mwlasiuk/mw-sr_livo](https://github.com/mwlasiuk/mw-sr_livo) |

> **Status.** All fourteen images build. The default dataset is **BUNKER** `reg-1` (Bunker DVI), the LIO
> benchmark's sequence, with its HDMapping ground-truth session and FARO reference map; 12 algorithms
> run on it (COIN-LIO and RI-LIO cannot run on a Livox). **COCO** (Newer College, 4 sequences) is a
> second dataset for all fourteen algorithms, without a reference map.
>
> SE3-LIVOM and FAST-LIVO (v1) were added on 2026-12-01 and have so far run only on reg-1 and
> quad-easy:
> - SE3-LIVOM: APE 0.050 m on reg-1, the lowest so far; 0.069 m on quad-easy.
> - FAST-LIVO: APE 1.095 m on reg-1 and 0.253 m on quad-easy. Its VIO update degrades the result:
>   LIO only, it gets 0.106 m and 0.070 m. See `algorithms/FAST-LIVO/NOTES.md`.
>
> RI-LIO (LiDAR-inertial with an Ouster reflectivity image; COCO only) was added on 2026-12-04 and has
> so far run only on quad-easy: APE 0.068 m, RPE 1.31 %. Newer College's 16-bit reflectivity is
> converted to 8 bit in its container (fed raw, it diverges). See `algorithms/RI-LIO/NOTES.md`.
>
> Instant-LIVO (FAST-LIVO2-based; COCO and BUNKER) was added on 2026-12-04 and has so far run only on reg-1
> and quad-easy: APE 0.056 m on reg-1 (map F-score 0.515; its map holds only camera-view points) and
> 0.084 m on quad-easy. See `algorithms/Instant-LIVO/NOTES.md`.
>
> Omni-LIVO (multi-camera FAST-LIVO2 extension, run here with one camera; COCO and BUNKER) was added on
> 2026-12-05 and has so far run only on reg-1 and quad-easy: APE 0.071 m on reg-1 (map F-score 0.509) and
> 0.071 m on quad-easy. On quad-easy its photometric update fades out after about 30 s: the shipped Newer
> College config never trims the visual map (`map_sliding_en: false`), stale points block new ones, and most
> of the run is LiDAR-inertial only. See `algorithms/Omni-LIVO/NOTES.md`.
>
> R2LIVE (r3live's predecessor: FAST-LIO v1 + VINS-Mono with a shared state; COCO and BUNKER) was added on
> 2026-12-05 and has so far run only on reg-1 and quad-easy. It is reported as is, not tuned:
> - reg-1: APE 0.174 m (map F-score 0.399).
> - quad-easy: APE 20.0 m. Fed back into the shared state, its VIO breaks the trajectory. With the camera
>   not played (diagnostic only), the LIO alone gets 0.303 m. On reg-1, the VIO helps (LIO alone: 0.251 m).
> - On both, VINS keeps failing and re-initialising.
> - It needs a build flag (`SOPHUS_DISABLE_ENSURES`): otherwise a numerical check in its bundled Sophus
>   aborts the VIO.
>
> See `algorithms/r2live/NOTES.md`.
>
> CLIC (Coco-LIC's predecessor: a continuous-time B-spline LiDAR-inertial-camera odometry; COCO and BUNKER)
> was added on 2026-12-05 and has so far run only on reg-1 and quad-easy. It is reported as is, not tuned:
> - quad-easy: APE 0.068 m, with the lowest rotation error of all (0.83°).
> - reg-1: APE 35.6 m. It runs at about 1 m until 333 s (0.975 m if cut there), then diverges:
>   - visual landmarks drop to none and the solver cost rises;
>   - the pose leaves the map, and the last 10 s are IMU only.
>
>   LIO only (diagnostic), it does not diverge (1.59 m) but drifts 7 m in z. Its map (F-score 0.004) is spoilt
>   by the diverged end.
> - On BUNKER, corner features are off (the Mid-360 gives too few; an assert aborted the run).
> - It reads the bag itself and needs decoded images and the IMU in m/s², so a script in its container writes a
>   converted copy first.
>
> See `algorithms/CLIC/NOTES.md`.
>
> lviorf (LVI-SAM with liorf's feature-free LiDAR side and configurable extrinsics; COCO and BUNKER) was added on
> 2026-12-05 and has so far run only on reg-1 and quad-easy. It is reported as is, not tuned. On both, its visual
> part breaks the trajectory through the scan-matching initial guess, which follows VINS whenever VINS runs:
> - quad-easy: APE 4.01 m. It tracks well for 156 s, then follows a diverging VINS estimate. With the camera not
>   played (diagnostic only), the LiDAR-inertial part alone gets 0.075 m.
> - reg-1: APE 89.3 m. It breaks at about 9 s, when VINS starts, and the result varies a lot between runs (42–89 m
>   in five runs). LiDAR-inertial only (diagnostic): 18.4 m. It stalls from 55 s in a stretch where scan matching
>   sees no motion, and lviorf has no IMU translation prediction (by design). Its map (F-score 0.000) follows the
>   broken trajectory. The shipped config's indoor `mappingSurfLeafSize 0.2` was tested and was not better.
>
> See `algorithms/lviorf/NOTES.md`.
>
> SR-LIVO (R3LIVE-based, with sweep reconstruction; COCO and BUNKER) was added on 2026-12-05 and has so far run
> only on reg-1 and quad-easy. It is reported as is, not tuned. Each image cuts the LiDAR stream into a sweep, and
> its pose comes from the LiDAR-inertial filter at that image time: by design, its vision side refines only the
> camera's own extrinsic, intrinsics and time offset (to colour the map) and never updates the pose. Without
> images it produces nothing.
> - quad-easy: APE 0.067 m, on a par with the best runs.
> - reg-1: APE 319 m. It tracks within 1.7 m for about 280 s, then its translation runs away in a stretch where scan
>   matching does not constrain it (the rotation stays right). Its map (F-score 0.000) follows the broken
>   trajectory. The run is deterministic: a repeat gave identical poses.
>
> See `algorithms/SR-LIVO/NOTES.md`.
>
> Full run of 2026-11-21 (before SE3-LIVOM):
> - reg-1: all 4 algorithms ran and were evaluated.
> - Coco-LIC on `quad-hard` (sometimes `quad-easy`) stops with an OpenCV exception in its visual
>   front end.
> - r3live falls behind real time on the COCO quads; its Step 4 export check was too strict for
>   that and has been fixed (re-run Step 4 for r3live on the quads).
>
> Steps 4–9 export every successful run (TUM trajectory, PLY map) and evaluate the trajectories
> against the ground truth (APE/RPE with evo, coverage). On BUNKER they also register the maps to the
> ground-truth frame with HDMapping, compare them with the FARO map (Chamfer, Hausdorff, precision,
> recall, F-score) and render both side by side, as LIO Steps 7–9. Parameter tuning is still open.

## Contents

- [Repository layout](#repository-layout)
- [0. Dataset and prerequisites](#0-dataset-and-prerequisites)
  - [Validate and clean](#validate-and-clean)
- [1. Make scripts executable](#1-make-scripts-executable)
- [2. Run](#2-run)
  - [2.1 Full automation](#21-full-automation)
  - [Step 1 Prepare the common bags](#step-1-prepare-the-common-bags)
  - [Step 2 Build the algorithm images](#step-2-build-the-algorithm-images)
  - [Step 3 Run the algorithms](#step-3-run-the-algorithms)
  - [Step 4 Export trajectories and maps](#step-4-export-trajectories-and-maps)
  - [Step 5 Evaluate the trajectories](#step-5-evaluate-the-trajectories)
  - [Step 6 Ground-truth coverage](#step-6-ground-truth-coverage)
  - [Step 7 Register the maps to the ground-truth frame](#step-7-register-the-maps-to-the-ground-truth-frame)
  - [Step 8 Evaluate the maps against the reference](#step-8-evaluate-the-maps-against-the-reference)
  - [Step 9 Visual comparison](#step-9-visual-comparison)
- [3. Algorithms and their inputs](#3-algorithms-and-their-inputs)
- [4. Results](#4-results)
- [5. Adding an algorithm](#5-adding-an-algorithm)
- [6. Troubleshooting](#6-troubleshooting)

## Repository layout

```text
.
├── algorithms.conf                 # algorithms: distro | dir | id | input | datasets
├── sequences.conf                  # sequences: id | dataset | original bag
├── algos_lib.sh                    # readers for both .conf files (ONLY_ALGOS / ONLY_SEQUENCES)
├── start_benchmark.sh              # validate.sh, then Steps 1-9 in one go
├── validate.sh                     # checks Docker and the datasets (read-only)
├── clean.sh                        # removes the outputs of all steps (asks first)
├── steps/
│   ├── 1_prepare_data/             # Step 1: original bag -> common ROS 1 bag
│   │   ├── prepare_data.sh
│   │   ├── make_common_bag.py      #   converter (rosbags + OpenCV, no ROS needed); COCO recipe
│   │   ├── bunker_common_bag.py    #   BUNKER recipe (--dataset BUNKER)
│   │   ├── coco_calibration.yaml   #   per dataset: calibration, rectified camera, ground truth, frames
│   │   ├── bunker_calibration.yaml
│   │   └── Dockerfile              #   helper image lvio-prepare (Steps 1 and 4)
│   ├── 2_build_images/
│   │   └── build_images.sh         # Step 2: docker build of every algorithm
│   ├── 3_run_benchmark/
│   │   └── run_benchmark.sh        # Step 3: every algorithm on every sequence
│   ├── 4_export/                   # Step 4: trajectories -> TUM, maps -> PLY (Python, no ROS)
│   │   ├── export.sh
│   │   └── export_results.py
│   ├── 5_evaluate_trajectories/    # Step 5: APE / RPE against the ground truth (evo)
│   │   ├── evaluate_trajectories.sh
│   │   ├── evaluate_trajectories.py
│   │   └── Dockerfile              #   helper image lvio-eval (Steps 5 and 6)
│   ├── 6_overlap/                  # Step 6: ground-truth coverage
│   │   ├── overlap.sh
│   │   └── overlap.py
│   ├── 7_register_maps/            # Step 7: maps -> ground-truth frame (HDMapping, as LIO Step 7)
│   │   ├── register_maps.sh
│   │   ├── register_maps.py        #   writes each run as an HDMapping session, runs and checks the tool
│   │   └── Dockerfile              #   helper image lvio-registration (HDMapping built from source)
│   ├── 8_evaluate_maps/            # Step 8: maps vs the FARO reference (MapsHD metrics, as LIO Step 8)
│   │   ├── evaluate_maps.sh
│   │   ├── evaluate_maps.py
│   │   └── Dockerfile              #   helper image lvio-maps (point_clouds_evaluation, open3d)
│   └── 9_compare_maps/             # Step 9: renders of the reference and the maps (as LIO Step 9)
│       ├── compare_maps.sh
│       └── Dockerfile              #   helper image lvio-compare (cloud_visual_compare, OpenCL)
├── common/                         # generic Docker / ROS 1 session used by every run.sh
│   └── lvio_py/                    #   Python shared by Steps 4-8 (TUM files, poses, results layout)
├── algorithms/<ALGORITHM>/
│   ├── Dockerfile
│   ├── run.sh                      # one run: run.sh <common_bag> <output_dir>
│   ├── config/                     # launch file + configs for COCO; config/bunker/ for BUNKER
│   ├── export.yaml                 # Steps 4-5: its trajectory and map sources, frames, LiDAR extrinsic
│   └── NOTES.md                    # why each input/parameter was chosen, with code references
├── datasets/                       # data (git-ignored, see datasets/README.md)
├── results/                        # run outputs (git-ignored)
└── notes/                          # working notes (git-ignored)
```

# 0. Dataset and prerequisites

## Datasets

[sequences.conf](sequences.conf) lists every sequence with its dataset. Each dataset has a folder
`datasets/<dataset>/` (layout: [datasets/README.md](datasets/README.md)) and a description file
`steps/1_prepare_data/<dataset>_calibration.yaml` (calibration, rectified camera, ground truth).
[algorithms.conf](algorithms.conf) lists the datasets each algorithm runs on.

**BUNKER (default dataset)**: `reg-1` of the
[Bunker DVI dataset](https://charleshamesse.github.io/bunker-dvi-dataset), the LIO benchmark's
dataset (`reg-1.bag`, 48 GB, 348 s), with the same ground truth and reference map as there. Only
this dataset has a ground-truth session and a reference map, so the map steps (Step 7 on) run on it
alone. It was recorded with a Livox Mid-360, an Alphasense Core, a RealSense D455F and an Azure Kinect.
- **Copy:** copy `reg-1.bag`, `HDMappingGroundTruth/` and `TLS-FARO-Focus/` into `datasets/BUNKER/`
  (from `~/hdmapping-benchmark/data/` if the LIO benchmark is set up).
- **Sensors used** (one camera and one IMU for every algorithm): the Livox Mid-360 LiDAR, its
  built-in IMU, and the D455F colour camera.
- **No calibration files:** the dataset's calibration files are no longer downloadable. The
  LiDAR → camera extrinsic and the camera time offset were estimated from the data: D455F depth
  frames, placed with the ground-truth poses, were registered to the FARO map (median residual
  1.1 cm). Details are in `bunker_calibration.yaml`.
- **Ground truth:** the LIO benchmark's HDMapping session (`HDMappingGroundTruth/lio_result_0/`),
  about 200 Hz, starting about 20 s after the bag. Steps 5–6 use its TUM export; Step 7 registers
  every map to the session itself (`session.mjs`), as LIO Step 7.
- **Reference map:** the FARO laser scan `TLS-FARO-Focus/`, in the ground-truth frame (for the map
  metrics and renders, Steps 8–9). The `.pcd` holds the same points as the `.laz` and is the one read.

**COCO**: four sequences of the
[Newer College Dataset, Multi-Cam extension (2021)](https://ori-drs.github.io/newer-college-dataset/multi-cam/).
They were recorded with an Ouster OS0-128 LiDAR and an Alphasense Core (4 cameras + IMU).
Place the original bags in `datasets/COCO/` under the names listed in sequences.conf. There is no
ground-truth session or public reference map, so Step 7 lists COCO as `n/a`.

| Sequence | Bag | Duration |
| --- | --- | --- |
| quad-easy | `2021-07-01-10-37-38-quad-easy-004.bag` | 199 s |
| quad-medium | `2021-07-01-11-31-35_0-quad-medium-001.bag` | 191 s |
| quad-hard | `2021-07-01-11-35-14_0-quad-hard-002.bag` | 188 s |
| stairs | `2021-07-01-10-40-50_0-stairs-003.bag` | 119 s |

## Prerequisites

- Linux with Bash and Docker; your user must be able to run `docker` without `sudo`.
  ROS is **not** needed on the host.
- Internet access for the image builds (algorithm sources are cloned from GitHub).
- Disk space: about **65 GB** for the common bags (uncompressed), plus 5.5–9 GB per algorithm
  image (≈ 69 GB for all ten), and 15 GB for the images of Steps 7-9 (HDMapping 9.7 GB). Steps 8-9
  write about 2.2 GB per BUNKER sequence (the reference PLY and the renders).
- An X session: every run shows RViz by default, and the containers use your display
  (`xhost +local:docker`, from `x11-xserver-utils`). For headless runs, pass `--no-rviz`.
- Optional: for Step 1 without Docker (`--no-docker`), Python 3 with
  `rosbags==0.11.9 numpy opencv-python-headless PyYAML`.

## Validate and clean

[validate.sh](validate.sh) checks:
- Docker: the `docker` command, a running daemon, and access without `sudo`;
- every original bag of [sequences.conf](sequences.conf) is in `datasets/<dataset>/` and is a
  readable ROS 1 bag;
- the ground truth of every sequence (Steps 5-9) is there:
  - COCO: `ground_truth/gt-nc-<sequence>.csv` with its `#sec,nsec,…` header;
  - BUNKER: `HDMappingGroundTruth/lio_result_0/lio_result_0_trajectory_tum.txt`, and the
    ground-truth session `session.mjs` next to it with every LAZ chunk it lists (Step 7), and the
    FARO map `TLS-FARO-Focus/map_gt_0.01.pcd` as a binary PCD (Steps 8-9).

It changes nothing and exits 1 if a check fails. `start_benchmark.sh` runs it before Step 1;
run it yourself when you run the steps one by one. It honours `ONLY_SEQUENCES` and takes
`--data-dir DIR`.

```shell
./validate.sh
```

[clean.sh](clean.sh) removes what the steps produced:
- this benchmark's Docker images: `lvio-prepare`, `lvio-eval`, `lvio-registration`, `lvio-maps`,
  `lvio-compare` and the `<id>_<distro>` image of every algorithms.conf row, no others;
- the common bags of Step 1 (`datasets/<dataset>/common-ros1/`: about 59 GB for COCO, 5 GB for BUNKER);
- the results of Steps 3 to 9 (everything in `results/`).

It keeps:
- the original bags, `cam_calibration/` and `ground_truth/`;
- the repository and `notes/`;
- Docker's build cache (`docker builder prune` frees that, for every build on the machine).

It lists every target with its size, refuses to run while a benchmark container is running, and
asks you to type `CLEAN`.

```shell
./clean.sh --dry-run    # only list what would be removed
./clean.sh
```

# 1. Make scripts executable

The scripts carry the executable bit. If your copy lost it:

```shell
cd mw-benchmark-HDMapping-Orchestration-LVIO
chmod +x start_benchmark.sh validate.sh clean.sh algos_lib.sh common/*.sh \
    steps/1_prepare_data/prepare_data.sh steps/1_prepare_data/make_common_bag.py \
    steps/2_build_images/build_images.sh steps/3_run_benchmark/run_benchmark.sh \
    steps/4_export/export.sh steps/4_export/export_results.py \
    steps/5_evaluate_trajectories/evaluate_trajectories.sh steps/5_evaluate_trajectories/evaluate_trajectories.py \
    steps/6_overlap/overlap.sh steps/6_overlap/overlap.py \
    steps/7_register_maps/register_maps.sh steps/7_register_maps/register_maps.py \
    steps/8_evaluate_maps/evaluate_maps.sh steps/8_evaluate_maps/evaluate_maps.py \
    steps/9_compare_maps/compare_maps.sh \
    algorithms/*/run.sh algorithms/LVI-SAM/lvio/lvio_imu_virtual_frame.py \
    algorithms/lviorf/lvio/lvio_imu_virtual_frame.py algorithms/SR-LIVO/lvio/lvio_imu_virtual_frame.py
```

# 2. Run

All commands are run from the repository root. Algorithm ids are the `id` column of
[algorithms.conf](algorithms.conf): `coin-lio fast-livo2 r3live lvi-sam coco-lic se3-livom fast-livo ri-lio instant-livo omni-livo r2live clic lviorf sr-livo`. Sequence ids are
the `id` column of [sequences.conf](sequences.conf). An unknown id aborts and prints the known ones.

## 2.1 Full automation

```shell
./start_benchmark.sh                       # all algorithms, all sequences
./start_benchmark.sh fast-livo2 r3live     # only these algorithms
ONLY_SEQUENCES="reg-1" ./start_benchmark.sh --no-rviz    # only the default dataset (LIO's reg-1), headless
```

`start_benchmark.sh` first runs `validate.sh` and stops if it fails. Unless `--no-rviz` is
given, it also stops at once when there is no X display.

| Argument | Purpose | Default |
| --- | --- | --- |
| `algorithm-id ...` | restrict Steps 2-9 to these algorithms | all |
| `--force` | Step 3: delete and redo existing results | skip existing |
| `--no-rviz` | Step 3: run without RViz (headless) | RViz shown |
| `--rate RATE` | Step 3: `rosbag play` rate | `1.0` |
| `--bucket-size METERS` | Step 7: downsampling bucket of the registration | `0.05` |
| `--voxel-size METERS` | Step 8: voxel filter of both clouds (0 = none) | `0.05` |
| `--threshold METERS` | Step 8: precision/recall distance | `0.05` |
| `ONLY_SEQUENCES` | restrict Steps 1 and 3-9 to these sequences | all |

Step 1 always keeps existing common bags, and Step 4 existing exports. Use the step scripts
directly to rebuild them. Steps 5-9 always recompute: seconds for Steps 5-7, about a minute per
sequence for Steps 8 and 9. The first run of Steps 7-9 builds their images (HDMapping about 6 min,
the others 1-2 min). Steps 4-9 also run when some Step 3 runs failed (they skip those and list
them as missing), but not after Ctrl-C.

## Step 1 Prepare the common bags

Every algorithm reads the same per-sequence **common bag**. It contains the original sensor data
plus the two derived streams some algorithms need, so nothing algorithm-specific is precomputed.

```shell
./steps/1_prepare_data/prepare_data.sh
```

The script builds the helper image `lvio-prepare` (Python, no ROS) and converts every sequence:

```text
datasets/<dataset>/<bag of sequences.conf>  ->  datasets/<dataset>/common-ros1/<sequence>.bag
```

Each dataset has its own recipe (`--dataset`, set from sequences.conf). The COCO recipe is
described below. The BUNKER recipe (`bunker_common_bag.py`) keeps:
- the Livox scans (`/livox/lidar`);
- the Livox IMU (`/livox/imu`, acceleration in g);
- the D455F colour stream and its `camera_info`.

It also adds three derived streams:
- `/lvio/livox/lidar`: the same scans typed `livox_ros_driver/CustomMsg`, the type the algorithms
  are built against;
- `/lvio/points_xyzirt`: the scans as XYZIRT, ring = Livox line;
- `/lvio/d455_rect/compressed`: the colour stream undistorted to a pinhole camera.

The result is about 5 GB.

The common bags are **ROS 1 bags, written uncompressed**. LZ4 chunks written by the Python
`rosbags` library use an LZ4 frame format that ROS 1's `roslz4` rejects
(`ROSLZ4_DATA_ERROR: malformed data to decompress` as soon as a node subscribes). Uncompressed bags
play in every ROS 1 version and need no decompression during real-time playback.
All current algorithms are ROS 1 (`input` kind `common-ros1` in `algorithms.conf`). A ROS 2
algorithm would get a second format, e.g. `common-ros2/` written by the same converter, and its
own `input` kind.

| Topic in the common bag | Content | Used by |
| --- | --- | --- |
| `/os_cloud_node/points` | original Ouster cloud, organized 128 × 1024 | COIN-LIO, FAST-LIVO2, r3live, FAST-LIVO, RI-LIO (reflectivity → 8 bit in its container), Instant-LIVO, Omni-LIVO, R2LIVE, SR-LIVO |
| `/os_cloud_node/imu` | original Ouster IMU, 100 Hz | COIN-LIO, r3live, RI-LIO, R2LIVE, CLIC |
| `/alphasense_driver_ros/imu` | original Alphasense IMU, 200 Hz | FAST-LIVO2, LVI-SAM, Coco-LIC, SE3-LIVOM, FAST-LIVO, Instant-LIVO, Omni-LIVO, lviorf, SR-LIVO |
| `/alphasense_driver_ros/cam0/compressed` | original cam0 fisheye, JPEG, 30 Hz | FAST-LIVO2, LVI-SAM, SE3-LIVOM, Instant-LIVO, Omni-LIVO, R2LIVE, CLIC (decoded in its container), lviorf |
| `/lvio/points_xyzirt` | **derived**: the Ouster cloud in Velodyne layout (`x y z intensity` f32, `ring` u16, `time` f32 s from scan start), zero returns removed, sorted by time | LVI-SAM, Coco-LIC, SE3-LIVOM, CLIC, lviorf |
| `/lvio/cam0_rect/compressed` | **derived**: cam0 undistorted to a pinhole camera (720 × 540, fx 272.29, fy 273.70, cx 357.52, cy 255.50, no distortion), JPEG, 30 Hz | r3live, Coco-LIC, FAST-LIVO, SR-LIVO |

The raw Ouster packets and cameras 1, 3 and 4 are dropped. Derived messages keep the header and
bag time of their source message. Bags are written to `<name>.partial` first and renamed only when
complete. They take about 93 MB per second of recording: ≈ 11 GB for stairs (119 s), ≈ 65 GB for all
four sequences. Conversion takes well under a minute per sequence when the source is in the page
cache, using ~125 MB of RAM.

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--data-dir DIR` | folder holding the dataset folders | `datasets` |
| `--output-dir DIR` | where the common bags are written | `<data-dir>/<dataset>/common-ros1` |
| `--duration SECONDS` | convert only the first SECONDS (quick tests) | whole bag |
| `--force` | replace existing common bags | skip existing |
| `--no-docker` | run the converter with the local `python3` (`PYTHON=` to choose one) | Docker |
| `ONLY_SEQUENCES` | sequences to convert | all |

## Step 2 Build the algorithm images

```shell
./steps/2_build_images/build_images.sh
ONLY_ALGOS="r3live lvi-sam" ./steps/2_build_images/build_images.sh
```

Each `algorithms/<dir>/Dockerfile` is built as `<id>_<distro>`:

| Image | Base | Notes |
| --- | --- | --- |
| `coin-lio_noetic` | Ubuntu 20.04, ROS Noetic | adds the message-generation dependency missing from upstream's `CMakeLists.txt` (parallel builds failed with `'coin_lio' does not name a type`) |
| `fast-livo2_noetic` | Ubuntu 20.04, ROS Noetic | Sophus `a621ff`, `rpg_vikit`, `empy==3.3.4`; links its `Log/result/` to the run's `result/` (native TUM trajectory) |
| `r3live_noetic` | Ubuntu 20.04, ROS Noetic | patches `Lidar_offset_to_IMU` to the Ouster value; adds `xvfb` (r3live always opens a GUI window) |
| `lvi-sam_melodic` | Ubuntu 18.04, ROS Melodic | GTSAM 4.0 PPA, Ceres 1.14, `imu_filter_madgwick`, IMU adapter script |
| `coco-lic_noetic` | Ubuntu 20.04, ROS Noetic | Ceres 2.0, PCL 1.13.1 from source; patches the Livox tag filter to accept Mid-360 points |
| `ri-lio_noetic` | `ros:noetic-ros-base` | Eigen 3.4.0 (README requirement); links jsoncpp (missing from upstream's `CMakeLists.txt`); fixes the wrap test of its calibration tool `CorrectProjection`; reflectivity adapter script; links `Log/` to the run's `result/` |
| `instant-livo_noetic` | Ubuntu 20.04, ROS Noetic | as `fast-livo2_noetic` (Sophus `a621ff`, `empy==3.3.4`); the fork's own `rpg_vikit`; the README's `Log/` folders; links `Log/result/` to the run's `result/` (native TUM trajectory); no source patches |
| `omni-livo_noetic` | Ubuntu 20.04, ROS Noetic | as `instant-livo_noetic` (Sophus `a621ff`, the fork's own `rpg_vikit`); Livox-SDK + `livox_ros_driver` (as `fast-livo_noetic`); `Log/` folders; links `Log/result/` to the run's `result/` (native TUM trajectory); no source patches |
| `r2live_melodic` | Ubuntu 18.04, ROS Melodic | as upstream's Dockerfile: Ceres 1.14, Livox-SDK v2.3.0, `livox_ros_driver` v2.6.0 in its own workspace, the flann `lz4.h` workaround; patches `Lidar_offset_to_IMU` (as r3live) and the Livox tag filter to accept Mid-360 points (as Coco-LIC); built with `-DSOPHUS_DISABLE_ENSURES` (its bundled Sophus aborted on a 1e-10 orthogonality check) |
| `clic_melodic` | Ubuntu 18.04, ROS Melodic | as `r2live_melodic` (Ceres 1.14, Livox-SDK v2.3.0, `livox_ros_driver` v2.6.0, the flann `lz4.h` workaround), `livox_ros_driver` in CLIC's workspace (README); message headers generated first; patches the NTU-VIRAL lever arm left on in its TUM writer, the Livox tag filter (as Coco-LIC) and an empty-cloud assert in a debug check; input adapter script (below) |
| `lviorf_melodic` | Ubuntu 18.04, ROS Melodic | as `lvi-sam_melodic` (GTSAM 4.0 PPA, Ceres 1.14) plus GeographicLib and `imu_filter_madgwick`; message headers generated first; LVI-SAM's IMU adapter script (BUNKER: g → m/s²); no source patches |
| `sr-livo_noetic` | Ubuntu 20.04, ROS Noetic | Ceres 1.14, PCL 1.10, OpenCV 4.2 from apt (its tested versions); Livox-SDK + `livox_ros_driver` (CustomMsg), message headers generated first; `python-is-python3` for LVI-SAM's IMU adapter script (BUNKER: g → m/s²) |

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--no-cache` | build without the layer cache (fresh clones of the algorithm repos) | cache on |
| `ONLY_ALGOS` | algorithms to build | all |

The `mw-` repositories are cloned at their current HEAD. Rebuild with `--no-cache` to pick up new
commits. Failed builds are listed at the end and do not stop the others.

## Step 3 Run the algorithms

```shell
./steps/3_run_benchmark/run_benchmark.sh
ONLY_ALGOS="fast-livo2" ONLY_SEQUENCES="stairs" ./steps/3_run_benchmark/run_benchmark.sh --no-rviz
```

For every (sequence, algorithm) pair, `algorithms/<dir>/run.sh` starts the image with the common
bag mounted read-only and `results/<sequence>/<id>/` mounted as the output:

- **play mode** (COIN-LIO, FAST-LIVO2, r3live, LVI-SAM, FAST-LIVO, RI-LIO, Instant-LIVO, Omni-LIVO, R2LIVE, lviorf, SR-LIVO): `roslaunch` the algorithm, `rosbag record`
  its output topics, `rosbag play --clock` only the topics it needs, wait 10 s, stop the recorder,
  then stop the algorithm with SIGINT, allowing up to 180 s for map saving.
- **offline mode** (Coco-LIC, SE3-LIVOM, CLIC): the algorithm reads the bag file itself and exits when done.
  SE3-LIVOM has no ROS node: roslaunch starts the benchmark's runner
  (`algorithms/SE3-LIVOM/lvio/`), which feeds the common bag to its Python core.
  CLIC reads only raw `sensor_msgs/Image` and assumes the IMU in m/s²: its launch-prefix
  (`algorithms/CLIC/lvio/`) first writes a temporary bag in the container with the topics it reads, images
  decoded and the Livox IMU scaled from g, then runs it on that bag.

A run's status (`ok` / `failed` / `interrupted`) is checked, not assumed. A run **fails** if:
- `rosbag play` reports an error (`[FATAL]`, `ROSLZ4_…`, bag exceptions);
- the algorithm exits before the end of the bag;
- nothing was recorded on its output topics;
- a result file the algorithm writes itself is missing (`LVIO_RESULT_GLOB`: the trajectory files of
  FAST-LIVO2, Coco-LIC, SE3-LIVOM, FAST-LIVO and CLIC).

The `[lvio] FAILED: ...` lines say why.

**Ctrl-C** stops the current run gracefully (stops the bag, closes the recorded bag, lets the
algorithm save its map), records it as `interrupted` and ends Step 3. Press Ctrl-C a second time to
abort without waiting.

Each algorithm's frame-rate reduction, compressed→raw conversion and IMU adapter run inside
its own launch file (see [section 3](#3-algorithms-and-their-inputs)). Algorithms that open GUI
windows (r3live) show them on your display, or on a virtual X server (Xvfb) with `--no-rviz`. The run's
config is copied into the result folder, and the files are owned by your user.

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--data-dir DIR` | folder holding the dataset folders | `datasets` |
| `--common-dir DIR` | common ROS 1 bags from Step 1 | `<data-dir>/<dataset>/common-ros1` |
| `--output-dir DIR` | results | `results` |
| `--force` | delete and redo existing results | skip existing |
| `--no-rviz` | run without RViz (headless) | RViz shown (needs an X display; runs `xhost +local:docker`) |
| `--rate RATE` | `rosbag play` rate | `1.0` |
| `ONLY_ALGOS`, `ONLY_SEQUENCES` | restrict the runs | all |

Every run appends `finished_at,sequence,algorithm,status,seconds,output` to
`results/run_summary.csv`.

A single run without Step 3 (the output folder must be new or empty):

```shell
algorithms/r3live/run.sh datasets/COCO/common-ros1/stairs.bag results/stairs/r3live
LVIO_RVIZ=0 LVIO_PLAY_RATE=0.5 algorithms/r3live/run.sh datasets/COCO/common-ros1/stairs.bag /tmp/r3live-test
LVIO_DATASET=BUNKER algorithms/r3live/run.sh datasets/BUNKER/common-ros1/reg-1.bag /tmp/r3live-bunker
```

A single run shows RViz too; `LVIO_RVIZ=0` runs it headless.

For a quick end-to-end test, make a short common bag (here 30 s) in a separate folder and point
Step 3 at it:

```shell
ONLY_SEQUENCES=stairs ./steps/1_prepare_data/prepare_data.sh --duration 30 --output-dir /tmp/lvio-test/common-ros1
ONLY_SEQUENCES=stairs ./steps/3_run_benchmark/run_benchmark.sh --common-dir /tmp/lvio-test/common-ros1 --output-dir /tmp/lvio-test/results --no-rviz
ONLY_SEQUENCES=stairs ./steps/4_export/export.sh --common-dir /tmp/lvio-test/common-ros1 --results-dir /tmp/lvio-test/results
ONLY_SEQUENCES=stairs ./steps/5_evaluate_trajectories/evaluate_trajectories.sh --results-dir /tmp/lvio-test/results
```

On a 30 s extract the trajectories cover only the first 30 s of the ground truth, so Step 5 marks
them as partial (†).

## Step 4 Export trajectories and maps

```shell
./steps/4_export/export.sh
ONLY_ALGOS="coco-lic" ONLY_SEQUENCES="stairs" ./steps/4_export/export.sh --force
```

Step 4 exports every successful run, meaning its latest status in `results/run_summary.csv` is `ok`:
- the trajectory as a **TUM** text file;
- the map as a **PLY** file.

`steps/4_export/export_results.py` reads what `algorithms/<dir>/export.yaml` names:
- recorded topics;
- files the algorithm wrote itself;
- for Coco-LIC and CLIC, the common bag.

It runs in the `lvio-prepare` helper image (Python, no ROS) and never re-runs an algorithm.
On a quad sequence an export takes 2–25 s, and rebuilding the Coco-LIC map about 45 s.
All 19 exports take about 2.5 min with `--jobs 2`.
Each export is written to `export.partial/` and renamed to `export/` when it is complete.

```text
results/<sequence>/<id>/export/
├── <id>_trajectory_tum.txt             timestamp tx ty tz qx qy qz qw (space-separated, no header,
│                                       9-decimal timestamps): body pose in the algorithm's world frame
├── <id>_keyframes_trajectory_tum.txt   LVI-SAM and lviorf only: their loop-closed keyframe poses
├── <id>_map.ply                        binary little-endian PLY in the same world frame:
│                                       float x y z + float intensity (FAST-LIVO2: uchar red green blue)
├── <id>_preview.png                    top (world XY) and side (world XZ) view of the map + trajectory
└── export.json                         sources, frames, counts, time span, path length, notes, warnings
```

| Algorithm | Trajectory: source, world → body frame, rate | Map |
| --- | --- | --- |
| COIN-LIO | `/Odometry`, `camera_init` → Ouster IMU, 10 Hz | sum of `/cloud_registered` (dense scans) |
| FAST-LIVO2 | its own TUM file `result/trajectory.txt` (LIO update time), `camera_init` → Alphasense IMU, 10 Hz | sum of the coloured `/cloud_registered`, which contains **only the points inside cam0's view** (FAST-LIVO2's colour map) |
| r3live | `/aft_mapped_to_init` with the stamp of the paired `/cloud_registered`, `world` → Ouster IMU, 10 Hz | sum of `/cloud_registered` (dense scans, no colour) |
| LVI-SAM | `/lvi_sam/lidar/mapping/odometry`, `odom` → LiDAR, 5 Hz; keyframes from the last `/lvi_sam/lidar/mapping/path` | its own `lvi_sam_map/cloudGlobal.pcd`: features of the loop-closed keyframes, so sparser than the others |
| Coco-LIC | its own TUM file `data/<sequence>_LICO.txt`, `map` → Alphasense IMU, 100 Hz | **rebuilt** (Coco-LIC saves no map): the common bag's `/lvio/points_xyzirt` scans, each point placed with the trajectory at its own time and the LiDAR–IMU extrinsic of the run's `config/coco/lidar.yaml` |
| SE3-LIVOM | its runner's TUM file `result/trajectory_imu.tum` (frontend, image time), first IMU pose → Alphasense IMU, 10 Hz; the online backend's `result/trajectory_backend_imu.tum` as extra `backend` | its runner's `result/map.pcd`: every deskewed scan (full density) placed with its frontend pose, 5 cm voxel centroids, no attribute |
| FAST-LIVO | its own TUM file `result/trajectory_imu.txt` (patched: IMU pose at the scan end), `camera_init` → Alphasense IMU, 10 Hz | sum of the coloured `/cloud_registered`: **only the points inside the camera's view**, as FAST-LIVO2 |
| RI-LIO | `/Odometry` with the stamp of the paired `/cloud_registered` (scan end; its own stamp is the scan start), `camera_init` → Ouster IMU, 10 Hz | sum of `/cloud_registered`: RI-LIO's own sample of at most 4000 deskewed points per scan, so sparser than the dense-scan maps |
| Instant-LIVO | its own TUM file `result/<seq_name>.txt` (IMU pose after each LIO update, image time), `camera_init` → Alphasense IMU (BUNKER: Livox IMU), 20-30 Hz (COCO) / 15 Hz (BUNKER) | sum of the coloured `/cloud_registered`: **only the points inside the camera's view**, as FAST-LIVO2 |
| Omni-LIVO | its own TUM file `result/frame_pose.txt` (IMU pose after each LIO update, image time), `camera_init` → Alphasense IMU (BUNKER: Livox IMU), 10 Hz | sum of the coloured `/cloud_registered`: **only the points inside the camera's view**, as FAST-LIVO2 |
| R2LIVE | `/aft_mapped_to_init` with the stamp of the paired `/cloud_registered` (as r3live), `world` → Ouster IMU (BUNKER: Livox IMU), 10 Hz | sum of `/cloud_registered` (dense scans, every 3rd raw point, no colour) |
| CLIC | its own TUM file `data/<sequence>_LIC_30_4_odom_NNNN.txt` (the IMU pose every 10 ms along its spline; NTU-VIRAL lever arm patched out), `map` → Ouster IMU (BUNKER: Livox IMU), 100 Hz | **rebuilt** (CLIC saves no map), as Coco-LIC, with the extrinsic of the run's `config/coco/lidar.yaml` (BUNKER: `config/bunker/lidar.yaml`) |
| lviorf | `/lviorf/mapping/odometry`, `odom` → LiDAR, 10 Hz; keyframes from the last `/lviorf/mapping/path` | its own `lviorf_map/GlobalMap.pcd`: the deskewed scans of the loop-closed keyframes, voxel-downsampled at 0.4 m (lviorf extracts no features) |
| SR-LIVO | its own TUM file `pose.txt` (IMU pose of each reconstructed sweep, stamped with its end = the image time), `camera_init` → Alphasense IMU (BUNKER: Livox IMU), 10 Hz (COCO) / 15 Hz (BUNKER) | its own `rgb_map.pcd`, saved on shutdown: the colour map's points seen in at least 3 images, so **only the points inside the camera's view**, as FAST-LIVO2 |

- **Timestamps.** FAST-LIVO2 and r3live stamp `/aft_mapped_to_init` with the publish time
  (`ros::Time::now()`), which lags the measurement. For r3live the lag is a median of 0.13–4.6 s per
  sequence, and up to 26 s on quad-easy. The export uses measurement times instead:
  - FAST-LIVO2: its own trajectory file (`evo/pose_output_en` in `config/coco.yaml`);
  - r3live: the `/cloud_registered` message published in the same iteration, stamped with the scan
    end time. The pairing is checked with the bag record times: each odometry message must arrive
    after its cloud and before the next one.
- **Frames.** Every algorithm keeps its own world and body frames (listed in `export.json`).
  Trajectories are not aligned to each other or to the ground truth.
- **Map density.** Points are reduced to one per 5 cm voxel (centroid, mean intensity/colour).
  `--voxel-size 0` keeps every point (e.g. ≈100 M points, 1.6 GB for COIN-LIO on stairs).
- **Checks.** The run fails if:
  - fewer than two poses remain, or values are not finite;
  - a quaternion norm is off by more than 1e-3;
  - the re-read PLY does not match its header.

  Unsorted or repeated timestamps are fixed and noted in `export.json`.
- **Warnings** (in `export.json` and the log): the trajectory ends more than 2 s before the common
  bag, starts more than 10 s after it, or leaves the map's bounding box. `trajectory.coverage`
  gives the exact offsets.

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--results-dir DIR` | results of Step 3 | `results` |
| `--data-dir DIR` | folder holding the dataset folders | `datasets` |
| `--common-dir DIR` | common ROS 1 bags (needed for the Coco-LIC and CLIC maps) | `<data-dir>/common-ros1` |
| `--voxel-size METERS` | map voxel size, `0` keeps every point | `0.05` |
| `--jobs N` | exports at the same time (each needs up to ~4 GB of RAM) | `1` |
| `--force` | redo existing exports | skip existing |
| `ONLY_ALGOS`, `ONLY_SEQUENCES` | restrict the exports | all |

Every export appends `finished_at,sequence,algorithm,status,seconds,output` to
`results/export_summary.csv`, with status `ok`, `failed` or `skipped` (a failed run).
The log of each export is in `results/<sequence>/<id>/logs/export.log`.

## Step 5 Evaluate the trajectories

```shell
./steps/5_evaluate_trajectories/evaluate_trajectories.sh
ONLY_ALGOS="fast-livo2" ./steps/5_evaluate_trajectories/evaluate_trajectories.sh --rpe-delta 20
```

Evaluates every exported trajectory (Step 4) against the ground truth of its dataset (`ground_truth`
in `steps/1_prepare_data/<dataset>_calibration.yaml`):
- COCO: `ground_truth/gt-nc-<sequence>.csv`, 10 Hz, one pose per LiDAR scan, stamped with the scan's
  header time;
- BUNKER: the HDMapping ground-truth session, about 200 Hz, thinned to 10 Hz.

Algorithms that do not support a dataset appear as `n/a`. It runs in the `lvio-eval` helper image (Python, evo 1.38.1, no ROS) and takes
a few seconds for all runs. For each run:

1. **Common body frame.** The algorithms report different body frames: the Ouster IMU, the
   Alphasense IMU, or the LiDAR. Each trajectory is converted to the ground truth's body frame:
   `T_world_gt = T_world_body · T_body_lidar · T_lidar_gt`.
   - `T_body_lidar` is the LiDAR extrinsic the algorithm was configured with (`lidar_extrinsic` in
     its `export.yaml`, read from the run's own config copy where it lives there).
   - `T_lidar_gt` is one value for all algorithms: `base_frame` in
     [coco_calibration.yaml](steps/1_prepare_data/coco_calibration.yaml).
   - The dataset documentation calls the ground-truth frame `Base`. The two URDFs of the rig give
     different `Base` → LiDAR offsets, and the data fits neither; it shows the ground truth is the
     LiDAR (`os_sensor`) pose, within about 1 cm. So `T_lidar_gt` is the identity. The check is
     described in `coco_calibration.yaml`.
2. **Same instants for everyone.** Each trajectory is resampled at the ground-truth stamps:
   - linear interpolation for the position, slerp for the rotation;
   - only inside its own time span, and never across its own gaps longer than `--max-gap` (0.5 s);
   - the algorithms' output rates (5, 10 or 100 Hz) and stamps (scan start or end, image times,
     spline samples) therefore do not matter.
3. **APE** (evo): translation and rotation error after SE(3) Umeyama alignment of the whole
   trajectory (no scale), as in the LIO benchmark's Step 5.
4. **RPE** (evo): translation [%] and rotation [deg/m] over `--rpe-delta` (10 m) segments.
   - The segments are taken along the ground truth, so every algorithm is compared on the same
     pairs.
   - LIO's 1-frame RPE is not used: it depends on the output rate.
5. **Time-shift diagnostic** (not applied): the translation APE for trajectory time shifts of
   −0.2…+0.2 s. On good runs the best shift is 0.00–0.01 s, which confirms the stamps.

```text
results/
├── evaluation/
│   ├── trajectory_summary.csv      one row per (sequence, algorithm): status, coverage, APE, RPE, time shift
│   ├── trajectory_summary.md       tables algorithms x sequences (best per sequence in bold) + notes
│   └── trajectory_summary.tex      APE and RPE tables for LaTeX
└── <sequence>/evaluation/trajectories/
    ├── ground_truth_tum.txt        the ground truth as TUM (exact ns stamps)
    ├── trajectories.png            top (x, y) and side (x, z) view, all algorithms aligned + ground truth
    ├── ape_over_time.png           translation error over time
    └── <id>/
        ├── <id>_base_tum.txt       the trajectory in the ground-truth body frame, at the ground-truth stamps
        ├── <id>_aligned_tum.txt    the same after SE(3) alignment, i.e. in the ground-truth frame
        ├── metrics.json            coverage, alignment, APE, RPE, time shift, frames and extrinsics used
        └── time_shift.csv          APE RMSE per time shift
```

- A run without an export appears as `missing`, with the reason (e.g. `run failed (Step 3)`).
- A run covering less than 99 % of the ground truth is marked † in the tables. Its errors describe
  only the part it covers, and Step 6 gives the details.
- `<id>_base_tum.txt` and `ground_truth_tum.txt` share their stamps, so they can be passed to evo
  directly, e.g. `evo_ape tum ground_truth_tum.txt coin-lio/coin-lio_base_tum.txt -a -p`.
- Seven stairs ground-truth quaternions are printed with too few digits (e.g. `qw = -0.3`) and are
  renormalised; the log says so.

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--results-dir DIR` | results of Steps 3 and 4 | `results` |
| `--data-dir DIR` | folder holding the dataset folders | `datasets` |
| `--max-gap SECONDS` | longest own gap a trajectory is interpolated across | `0.5` |
| `--rpe-delta METERS` | RPE segment length along the ground truth | `10` |
| `ONLY_ALGOS`, `ONLY_SEQUENCES` | re-evaluate only these runs (the summary keeps every run evaluated so far) | all |

## Step 6 Ground-truth coverage

```shell
./steps/6_overlap/overlap.sh
```

How much of the ground truth each exported trajectory covers, per sequence. The LIO benchmark's
Step 6 reports the duration ratio and the node-count ratio. The node ratio depends on the output
rate, so here the coverage is measured on the ground-truth time line:

| Column | Meaning |
| --- | --- |
| Covered | share of the ground-truth stamps inside the trajectory and not in one of its own gaps longer than `--max-gap`: the stamps Step 5 evaluates |
| Start delay | first trajectory pose minus first ground-truth pose |
| Ends early by | last ground-truth pose minus last trajectory pose (> 0: the trajectory stops early, e.g. r3live falling behind real time) |
| Longest gap | longest interval between two trajectory poses |
| Rate, Poses | median output rate and pose count |
| Duration ratio | trajectory duration / ground-truth duration (LIO's "metric 1") |

Output:
- `results/evaluation/overlap_summary.{csv,md,tex}`;
- `results/<sequence>/evaluation/overlap/<id>.json`.

Arguments: `--results-dir`, `--data-dir`, `--max-gap` (as Step 5), `ONLY_ALGOS`, `ONLY_SEQUENCES`.

## Step 7 Register the maps to the ground-truth frame

```shell
./steps/7_register_maps/register_maps.sh
ONLY_ALGOS="fast-livo2" ./steps/7_register_maps/register_maps.sh --bucket-size 0.025
```

Moves every run's Step 4 map into the ground-truth frame (on BUNKER that is also the FARO frame),
as the LIO benchmark's Step 7: same tool, same settings. It runs only on datasets whose
`<dataset>_calibration.yaml` names a ground-truth session (`ground_truth.session`, BUNKER); the other
sequences and the algorithms that do not support a dataset are `n/a`.

**The tool.** HDMapping's `session_to_session_rigid_registration`, built from source at a pinned
commit into the `lvio-registration` image (LIO's Dockerfile; the first build takes about 6 min with 2 jobs, 9.7 GB).
It takes two HDMapping sessions: the ground-truth session (target) and the run's session (source).
1. It pairs each source trajectory node with the first target node at or after its stamp
   (`std::lower_bound`, no interpolation; the ground truth runs at 200 Hz).
2. It fits one rigid transform to the paired positions (100 Gauss-Newton iterations, unweighted).
3. It saves the source session's points, decimated with `--bucket-size` and moved by the
   transform, as `registered.laz`.

**The source session.** The LIO benchmark's algorithms write HDMapping sessions with their own
converters; ours do not, so Step 7 writes one per run in `session/`:
- `scan_lio_0.laz`: the Step 4 map, relative to the first pose. One chunk, since the map is one
  merged cloud. Intensity is the map's (the luminance for FAST-LIVO2's RGB map); there are no point
  times, so the LAZ timestamps are 0.
- `trajectory_lio_0.csv`: the Step 4 trajectory, converted to the ground truth's body frame exactly
  as in Step 5 (`T_world_body · T_body_lidar · T_lidar_gt`).
- `lio_initial_poses.reg`, `poses.reg` and `session.json`, with relative paths, so the session also
  opens in HDMapping.

Two inputs differ from LIO's sessions, so that the tool gets the input it assumes:
- **Only nodes inside the ground-truth time span.** `lower_bound` pairs every node before the first
  ground-truth stamp with the first ground-truth pose. On reg-1 every run starts about 20 s
  (about 200 nodes, up to 4.1 m of motion) before the ground truth. With those nodes, the fit on
  LIO's own fast-lio trajectory gives the 0.35 m residual in LIO's `registration.log`; without
  them it gives 0.146 m RMSE, LIO's evo APE for that run. Nodes after the ground truth ends are
  skipped by the tool anyway.
- **The ground truth's body frame** (the LiDAR) instead of the algorithm's body frame (mostly the
  IMU), so that the fit compares positions of the same point.

**Checks.** As LIO's `validate_registration.py`:
- the exit code, and failure messages in the tool's log (HDMapping can exit 0 after a solver or LAZ
  error);
- the completion line, both sanity-check trajectories and a valid LAZ header with points.

Added:
- the residual of the fit, recomputed from the logged transform (the log's "RMSE" is the mean
  distance);
- the shift of the map points against Step 5's Umeyama alignment of the same trajectory. Both
  should agree to millimetres, because the inputs are the same and only the pairing differs.

On reg-1 (2026-11-21), the fit RMSE of every run equals its Step 5 APE (0.064 / 0.202 / 0.463 /
0.282 m for FAST-LIVO2 / r3live / LVI-SAM / Coco-LIC), and the maps land within 2 mm of where
Step 5's alignment puts them. The registered points are the session points moved by the logged
transform, within the 0.1 mm LAZ resolution. The 5 cm bucket keeps 70–73 % of the (already
5 cm-voxelised) dense maps and 97 % of LVI-SAM's sparse feature map.

```text
results/
├── evaluation/
│   ├── registration_summary.csv    one row per (sequence, algorithm): status, map, nodes, fit, vs Step 5
│   └── registration_summary.md     one table per registered sequence
└── <sequence>/evaluation/registration/<id>/
    ├── session/                    the HDMapping session written from the Step 4 map and trajectory
    ├── registered.laz              the map in the ground-truth frame (bucket-decimated)
    ├── registration.log            the tool's output, with the command line
    ├── sanity_check_trg.txt        ground-truth session positions (written by the tool)
    ├── sanity_check_src.txt        the run's positions after the transform (written by the tool)
    └── registration.json           status, inputs, transform, fit, comparison with Step 5
```

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--results-dir DIR` | results of Steps 3-5 | `results` |
| `--data-dir DIR` | folder holding the dataset folders | `datasets` |
| `--bucket-size METERS` | downsampling bucket of both sessions (as LIO) | `0.05` |
| `HDMAPPING_BUILD_JOBS` | compile jobs of the image build (as LIO; another value rebuilds) | `2` |
| `ONLY_ALGOS`, `ONLY_SEQUENCES` | redo only these runs (the summary keeps every run registered so far) | all |

## Step 8 Evaluate the maps against the reference

```shell
./steps/8_evaluate_maps/evaluate_maps.sh
./steps/8_evaluate_maps/evaluate_maps.sh --voxel-size 0.1 --threshold 0.1
```

Compares every registered map (Step 7) with the reference map of its dataset
(`ground_truth.reference_map`; BUNKER: the FARO scan), with the LIO benchmark's metric code:
MapsHD [point_clouds_evaluation](https://github.com/MapsHD/point_clouds_evaluation)
(`pointcloud_metrics.py`, open3d 0.19 + scipy, installed from its lock file at a pinned commit).
It is called as LIO's Step 8 calls it (`python -m pointcloud_metrics <reference> <map> --threshold T
--voxel-size V`) and returns:

| Metric | Meaning |
| --- | --- |
| Precision | share of map points closer than the threshold to FARO (strict `<`) |
| Recall | share of FARO points closer than the threshold to the map |
| F-score | 2 P R / (P + R) |
| Chamfer | mean of the two mean nearest-neighbour distances; also each direction: map → FARO (accuracy), FARO → map (completeness) |
| Hausdorff | the largest nearest-neighbour distance either way |
| RMSE | FARO → map nearest-neighbour RMSE (the point counts differ) |

Both clouds are voxel-filtered first (open3d, centroid per voxel). As in LIO, the tool's precision
and recall are swapped back: its first cloud is the reference, but its precision helper treats the
first cloud as the prediction.

**Reference** (once per sequence, reused while its inputs are unchanged):
- the FARO points farther than `--reference-radius` (20 m, 3D) from the ground-truth path are left
  out; the maps are never cropped;
- on reg-1 this drops exactly one point, at z = −54 m and 68 m from the path. In LIO's Step 8 that
  one point sets the Hausdorff distance of every algorithm (about 59 m for all);
- the PCD is read directly (no HDMapping `laz_to_ply`); its grey `rgb` becomes the intensity.

**The maps are of different kinds** (`map` in `export.json`, shown in the summary). This affects
recall and FARO → map as much as accuracy does:
- FAST-LIVO2's holds only points seen by the camera;
- LVI-SAM's holds only its features;
- Coco-LIC's is rebuilt from the scans, since Coco-LIC saves no map.

About 6 % of FARO (areas no run observed) is more than 1 m from every map.

reg-1, 2026-11-21 (defaults):

| Algorithm | Map | Precision | Recall | F-score | Chamfer [m] | map → FARO [m] | FARO → map [m] | Hausdorff [m] |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| fast-livo2 | accumulated (camera view) | 0.707 | 0.404 | 0.514 | 0.347 | 0.051 | 0.643 | 13.4 |
| r3live | accumulated | 0.241 | 0.270 | 0.255 | 0.211 | 0.153 | 0.270 | 18.4 |
| lvi-sam | native (features) | 0.199 | 0.055 | 0.086 | 0.365 | 0.258 | 0.472 | 17.0 |
| coco-lic | reconstructed | 0.202 | 0.277 | 0.234 | 0.243 | 0.187 | 0.300 | 18.7 |

The Hausdorff distances of 13-19 m come from map parts outside the area FARO scanned: every map
reaches y ≈ 35 m, while FARO ends at y = 18.9 m. These numbers are not comparable with LIO's Step 8
table, whose registration carries an error (see Step 7) and which was run at 0.10 m.

```text
results/
├── evaluation/
│   └── map_summary.{csv,md,tex}    one row per (sequence, algorithm); md/tex: one table per sequence
└── <sequence>/evaluation/maps/
    ├── reference/faro.ply          the cropped reference (x y z intensity, full resolution, ~450 MB)
    ├── reference/reference.json    its source, crop and point counts
    └── <id>/
        ├── registered.ply          the Step 7 map as PLY (x y z intensity)
        ├── evaluation.log          the metric tool's output, with the command line
        ├── upstream_metrics.json   the tool's own result
        └── metrics.json            status, point counts, settings, metrics (precision/recall swapped back)
```

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--results-dir DIR`, `--data-dir DIR` | as Step 7 | `results`, `datasets` |
| `--voxel-size METERS` | voxel filter of both clouds; `0` = none | `0.05` (as LIO) |
| `--threshold METERS` | precision/recall distance | `0.05` (as LIO) |
| `--reference-radius METERS` | keep the reference within this distance of the ground-truth path; `0` = all (as LIO) | `20` |
| `ONLY_ALGOS`, `ONLY_SEQUENCES` | redo only these runs (the summary keeps every run evaluated so far) | all |

It takes about a minute for reg-1: the reference crop (30 s, once) and about 8 s per map.

## Step 9 Visual comparison

```shell
./steps/9_compare_maps/compare_maps.sh
./steps/9_compare_maps/compare_maps.sh --opencl cpu --resolution 4096
```

Renders the Step 8 reference and every map Step 8 evaluated (`status` ok, in `algorithms.conf`
order) from the same 14 orthographic views, framed on the reference, and builds one mosaic per view.
It uses `cloud_visual_compare`, as the LIO benchmark's Step 9: the same Dockerfile, with the
renderer pinned to a commit of the branch LIO builds, and its default options except
`--resolution`. It computes no metrics.

**OpenCL device** (`--opencl`; as LIO):
- `auto` (the default) tries an NVIDIA GPU, then Intel or AMD GPUs from `/dev/dri`, then the PoCL
  CPU device.
- Unlike LIO, the NVIDIA runtime is first tested with a container start. It can be registered while
  its driver is not loaded, and then every container fails.
- The renderer picks the device with the largest single allocation. On this machine that was PoCL
  on the CPU (16 GiB): reg-1 took 100 s at 8192 px.

r3live's map has no intensity (all 0), so it renders flat.

```text
results/<sequence>/evaluation/visual/      (replaced on every run; about 1.7 GB for reg-1)
├── full/<cloud>_<view>.png               every render: reference_* and <id>_* for 14 views
├── tile/                                 the mosaic tiles
├── mosaic/<view>.png                     reference and maps side by side, one per view
└── compare.log                           the renderer's output (device, framing, timings)
```

| Argument or setting | Purpose | Default |
| --- | --- | --- |
| `--results-dir DIR` | results of Steps 3-8 | `results` |
| `--resolution PX` | size of each render along its longer side (1024-65535) | `8192` (as LIO) |
| `--opencl MODE` | `auto`, `nvidia`, `intel`, `amd` or `cpu` | `auto` |
| `HDMAPPING_BUILD_JOBS` | compile jobs of the image build | `2` |
| `ONLY_ALGOS`, `ONLY_SEQUENCES` | render only these maps / sequences | all |

# 3. Algorithms and their inputs

Each algorithm gets what it uses: an IMU only where it uses one, the camera form it supports, and
the image rate it was designed for. Details and code references: `algorithms/<ALGORITHM>/NOTES.md`.

| Algorithm | LiDAR | IMU | Camera | Image rate |
| --- | --- | --- | --- | --- |
| COIN-LIO | Ouster, organized | Ouster | none (uses LiDAR intensity images) | – |
| FAST-LIVO2 | Ouster | Alphasense | cam0 fisheye (`EquidistantCamera`), raw | 10 Hz (keep 1 of 3) |
| r3live | Ouster | Ouster (r3live has no LiDAR–IMU rotation) | cam0 rectified | 15 Hz (keep 1 of 2) |
| LVI-SAM | XYZIRT | Alphasense, rotated into LVI-SAM's expected axes, + madgwick orientation | cam0 fisheye (`KANNALA_BRANDT`), raw | 30 Hz (internal 20 Hz) |
| Coco-LIC | XYZIRT | Alphasense | cam0 rectified | 10 Hz (uses 1 image per 0.1 s itself) |
| SE3-LIVOM | XYZIRT | Alphasense | cam0 fisheye, raw (undistorted by its own loader) | 10 Hz (keep 1 of 3; the image stamps are its epochs) |
| FAST-LIVO | Ouster | Alphasense | cam0 rectified (its VIO hard-codes a pinhole) | 10 Hz (keep 1 of 3) |
| RI-LIO | Ouster, organized; reflectivity 16 → 8 bit in its container | Ouster | none (uses a LiDAR reflectivity image) | – |
| Instant-LIVO | Ouster | Alphasense | cam0 fisheye (`EquidistantCamera`), raw: its shipped Newer College config | 30 Hz (native, as shipped) |
| Omni-LIVO | Ouster | Alphasense | cam0 fisheye (`EquidistantCamera`), raw: its shipped `NCD1` config, one camera (cam3/cam4 not used) | 10 Hz (keep 1 of 3; its README requires 10 Hz cameras) |
| R2LIVE | Ouster (its Ouster front end ignores the per-point time: no deskew, as shipped) | Ouster (R2LIVE has no LiDAR–IMU rotation, as r3live) | cam0 fisheye (`KANNALA_BRANDT`), raw | 30 Hz in (its tracker publishes 10 Hz) |
| CLIC | XYZIRT | Ouster (its shipped Newer College config) | cam0 fisheye (`KANNALA_BRANDT`), raw, decoded to mono8 by its adapter | 30 Hz (every frame, `freq: 0` as shipped) |
| lviorf | XYZIRT | Alphasense + madgwick orientation (9-axis mode, as its shipped LVI-SAM-dataset config) | cam0 fisheye (`KANNALA_BRANDT`), raw | 30 Hz (its tracker publishes 20 Hz) |
| SR-LIVO | Ouster (`lidar_type 3`, its Ouster reader) | Alphasense | cam0 rectified (pinhole only) | 10 Hz (keep 1 of 3: the image stamps cut its sweeps, so one sweep per Ouster revolution) |

**BUNKER** (`config/bunker/` of each algorithm). The camera is always the D455F colour stream,
undistorted (SE3-LIVOM: raw, it undistorts the image itself); the IMU is always the Livox Mid-360's own.

| Algorithm | LiDAR | IMU | Camera | Image rate |
| --- | --- | --- | --- | --- |
| COIN-LIO | – | – | – | not supported (needs the organized Ouster scan) |
| FAST-LIVO2 | Livox CustomMsg (`lidar_type` 1, 4 lines) | Livox (g, scaled by FAST-LIVO2) | D455F rectified, raw `Pinhole` | 10 Hz (drop 1 of 3) |
| r3live | Livox CustomMsg (`lidar_type` 1); the front end's "x > 0.7 m" filter is patched to a range check | Livox | D455F rectified | 15 Hz (all) |
| LVI-SAM (experimental) | XYZIRT, 4 × 6000 range image (as the LIO benchmark's LIO-SAM Mid-360 config) | Livox × 9.80665, rotated into LVI-SAM's axes, + madgwick | D455F rectified, `PINHOLE` | 15 Hz |
| Coco-LIC | Livox CustomMsg (`is_livox`); its tag filter is patched to accept Mid-360 points | Livox (`if_normalized`) | D455F rectified | 15 Hz in (uses 1 image per 0.1 s) |
| SE3-LIVOM | XYZIRT | Livox (g, scaled by the core) | D455F raw, `plumb_bob` (undistorted by its own loader) | 10 Hz (drop 1 of 3) |
| FAST-LIVO | Livox CustomMsg (`lidar_type` 1; its Mid-360 tag filter needs no patch) | Livox (g, scaled by FAST-LIVO) | D455F rectified, `Pinhole` | 10 Hz (drop 1 of 3) |
| RI-LIO | – | – | – | not supported (needs the organized Ouster scan and its reflectivity) |
| Instant-LIVO | Livox CustomMsg (`lidar_type` 1; its `mid_360.yaml` template) | Livox (g, scaled by Instant-LIVO) | D455F rectified, `Pinhole` | 15 Hz (native) |
| Omni-LIVO | Livox CustomMsg (`lidar_type` 1; its `mid360.yaml` template, the authors' Mid-360 rig) | Livox (g, scaled by Omni-LIVO) | D455F rectified, `Pinhole` | 10 Hz (drop 1 of 3) |
| R2LIVE | Livox CustomMsg (`lidar_type` 1, 4 lines); its tag filter is patched to accept Mid-360 points | Livox (g, `acc_mul_G`) | D455F rectified, `PINHOLE` | 15 Hz in (its tracker publishes 10 Hz) |
| CLIC | Livox CustomMsg (`is_livox`, 4 lines; corners off); its tag filter is patched to accept Mid-360 points | Livox (g × 9.80665 by its adapter) | D455F rectified, `PINHOLE`, decoded to mono8 by its adapter | 15 Hz (every frame) |
| lviorf | XYZIRT, `N_SCAN` 4 (`sensor: livox`, the same reader) | Livox × 9.80665 (LVI-SAM's adapter, no rotation) + madgwick | D455F rectified, `PINHOLE` | 15 Hz |
| SR-LIVO | XYZIRT (`lidar_type 2`, its Velodyne reader: its Livox reader keeps only points with x > 0.7 m) | Livox × 9.80665 (LVI-SAM's adapter, no rotation) | D455F rectified | 15 Hz (all; the image stamps cut its sweeps) |

The extrinsics (Livox IMU ↔ LiDAR from the Mid-360 manual; LiDAR ↔ camera and the camera time
offset of −0.03 s estimated from the data) are in
[bunker_calibration.yaml](steps/1_prepare_data/bunker_calibration.yaml).

The extrinsic chain (cam0 ↔ Alphasense IMU ↔ Ouster IMU ↔ LiDAR) combines three sources:
- the Kalibr camera calibration in `datasets/COCO/cam_calibration`;
- the Kalibr IMU–IMU transform from [ori-drs/halo_description](https://github.com/ori-drs/halo_description);
- the Ouster factory metadata.

The IMU–IMU rotation was checked against the bag data (within 1°).

# 4. Results

```text
results/
├── run_summary.csv                               Step 3: one line per run
├── export_summary.csv                            Step 4: one line per export
├── evaluation/                                   Steps 5-8: trajectory_summary.*, overlap_summary.*,
│                                                 registration_summary.*, map_summary.*
└── <sequence>/
    ├── coin-lio/      recorded-coin-lio.bag      /Odometry, /cloud_registered
    ├── fast-livo2/    recorded-fast-livo2.bag    /aft_mapped_to_init, /cloud_registered
    │                  result/trajectory.txt      FAST-LIVO2's own TUM trajectory (LIO update times)
    ├── r3live/        recorded-r3live.bag        /aft_mapped_to_init, /cloud_registered
    │                  r3live_output/             r3live logs; its RGB map is written here only when
    │                                             's' is pressed in its control panel (not with --no-rviz)
    ├── lvi-sam/       recorded-lvi-sam.bag       /lvi_sam/lidar/mapping/{odometry,path,cloud_registered}
    │                  lvi_sam_map/               PCD map saved on shutdown
    ├── coco-lic/      data/<sequence>_*.txt      TUM trajectory (no map is saved)
    ├── se3-livom/     result/                    the runner's trajectory_imu.tum (frontend),
    │                                             trajectory_backend_imu.tum, map.pcd, timing.csv, summary.txt
    ├── fast-livo/     recorded-fast-livo.bag     /aft_mapped_to_init, /cloud_registered
    │                  result/trajectory_imu.txt  FAST-LIVO's TUM trajectory (patched; + its debug logs)
    ├── ri-lio/        recorded-ri-lio.bag        /Odometry, /cloud_registered (COCO only)
    │                  result/                    RI-LIO's own logs (pos_log.txt, rilio_time_log.csv, ...)
    ├── instant-livo/  recorded-instant-livo.bag  /aft_mapped_to_init, /cloud_registered
    │                  result/<seq_name>.txt      Instant-LIVO's TUM trajectory (NewerCollege_collection_1 / costum)
    ├── omni-livo/     recorded-omni-livo.bag     /aft_mapped_to_init, /cloud_registered
    │                  result/frame_pose.txt      Omni-LIVO's TUM trajectory
    ├── r2live/        recorded-r2live.bag        /aft_mapped_to_init, /cloud_registered, /r2live/odometry
    ├── clic/          data/<sequence>_*_odom_*.txt  TUM trajectory (no map is saved)
    │                  logs/clic/log/             CLIC's glog files
    ├── lviorf/        recorded-lviorf.bag        /lviorf/mapping/{odometry,path,cloud_registered}
    │                  lviorf_map/                PCD map saved on shutdown (GlobalMap.pcd, transformations.pcd, ...)
    └── sr-livo/       recorded-sr-livo.bag       /Odometry_after_opt, /path
                       pose.txt                   SR-LIVO's TUM trajectory (also velocity.txt, bias.txt)
                       rgb_map.pcd                colour map saved on shutdown
```

Every folder also contains:
- `config/`: the exact config used;
- `logs/`: `launch.log`, `play.log`, `record.log`, `recorded_topics.txt` (message count per output
  topic), the ROS logs and `export.log` (Step 4);
- `export/`: the TUM trajectory, PLY map, preview and `export.json` written by
  [Step 4](#step-4-export-trajectories-and-maps).

`results/<sequence>/evaluation/` holds the per-run evaluation of
[Steps 5 and 6](#step-5-evaluate-the-trajectories) and the registration of
[Step 7](#step-7-register-the-maps-to-the-ground-truth-frame). On BUNKER, Step 7 also writes each
run as an HDMapping session (`registration/<id>/session/`).

On BUNKER, Steps 8 and 9 add `maps/` (reference, metrics) and `visual/` (renders) there.

# 5. Adding an algorithm

1. Add a row to [algorithms.conf](algorithms.conf): `distro | dir | id | input | datasets`.
2. Create `algorithms/<dir>/` with:
   - a `Dockerfile` that builds the algorithm (runs as root; the session fixes file ownership);
   - `config/<name>.launch` that accepts the args `rviz`, `input_bag` and `out_dir`, and loads its
     configs from `$(arg out_dir)/config/`;
   - `run.sh`, which exports `LVIO_SETUP`, `LVIO_MODE`, `LVIO_LAUNCH`, `LVIO_PLAY_TOPICS` and
     `LVIO_RECORD_TOPICS` (per dataset: Step 3 sets `LVIO_DATASET`) and calls
     `common/docker_ros1_session.sh` (copy an existing one). Optional:
     - `LVIO_RESULT_GLOB`: a file the algorithm writes itself that must exist afterwards (both modes);
     - `LVIO_NEEDS_DISPLAY=1`: the algorithm opens GUI windows; the image then needs `xvfb`;
     - `LVIO_SHUTDOWN_TIMEOUT`: seconds for a graceful stop, default 180;
     - `LVIO_CONTAINER_HOME`, `LVIO_OUTPUT_SUBDIRS`.

     The list with descriptions is at the top of `common/docker_ros1_session.sh`;
   - `export.yaml` for Steps 4 and 5:
     - where its trajectory and map come from: the sources `odometry`, `tum_file`, `path_last`;
       `accumulate`, `pcd`, `reconstruct`, described at the top of
       `steps/4_export/export_results.py`;
     - its world and body frames;
     - `lidar_extrinsic`: the LiDAR pose in its body frame, as the algorithm is configured.
       Step 5 needs it to compare with the ground truth.

     Copy the closest existing one;
   - `NOTES.md` with the reasons for its inputs and parameters.
3. Build it with `ONLY_ALGOS=<id> ./steps/2_build_images/build_images.sh`, then test it on a
   short common bag (see the quick end-to-end test in Step 3), including Steps 4 and 5.

# 6. Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| `ROSLZ4_DATA_ERROR: malformed data to decompress` | Common bags made by an older version of Step 1 (LZ4, in `datasets/COCO/common/`). Re-run Step 1, which now writes `common-ros1/`, and delete the old `common/` folder. |
| A bag "plays fine" in a manual test but the algorithm gets nothing | `rosbag play` does not read message data when nobody subscribes. Test with a subscriber (e.g. `rosbag record` or `rostopic echo`) running. |
| Step 3 skips a run (`... exists (use --force to redo)`) | The result folder is not empty, e.g. from an earlier failed run. Use `--force` or delete `results/<sequence>/<id>/`. |
| An image build failed | `docker buildx history ls`, then `docker buildx history logs <build id>` show the full log. |
| `REQUIRED process [...] has died! ... exit code -11` after `cannot open display` in `logs/launch.log` | The algorithm opens a GUI window. Set `LVIO_NEEDS_DISPLAY=1` in its `run.sh` and add `xvfb` to its image (as for r3live). |
| A run `failed` | Read the `[lvio] FAILED:` lines, then `logs/launch.log` / `logs/play.log` in its result folder. |
| `ERROR: RViz is shown by default but DISPLAY is not set` | No X session (e.g. over SSH). Run with `--no-rviz` (or `LVIO_RVIZ=0` for a single `run.sh`). |
| `validate.sh` reports `FAIL` | Fix what the line names: Docker access, or a missing or unreadable bag in `datasets/COCO/`. |
| Step 4 skips a run (`... export exists` or `its latest run is 'failed'`) | Use `--force` to redo an export. A failed run has nothing to export; redo the run in Step 3. |
| An export `failed` | Read the `[export] FAILED:` line in `results/<sequence>/<id>/logs/export.log`. |
| Step 5/6 list a run as `missing` | It has no Step 4 export; the reason column says why (`run failed (Step 3)`, `no export (Step 4)`). |
| Step 5 marks a run with † | It covers less than 99 % of the ground truth (see Step 6). Its errors describe only the covered part. |
| `export.json` warns `the trajectory ends N s before the end of the input bag` | The algorithm fell behind real time, and the recorder stopped 10 s after the bag ended (`LVIO_DRAIN_SECONDS` in `common/ros1_session.sh`). It stopped before the algorithm caught up. Seen for r3live on quad-easy and quad-medium. |
