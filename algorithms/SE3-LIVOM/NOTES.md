# SE(3)-LIVOM: notes for the COCO and BUNKER datasets

Repo: `mwlasiuk/mw-se3-livom-comfort`, pinned at `d5ce356` (Dockerfile `SE3LIVOM_COMMIT`). ROS Noetic image
(`ros:noetic-perception`, as upstream), GTSAM 4.1, Sophus `a621ff2`. License GPL-2.0.
Paper: "SE(3)-LIVOM: Adaptive Multi-LiDAR-Inertial-Visual Odometry and Mapping" (arXiv 2611.22047),
the overall winner of the COMFORT Challenge (GrandTour, IROS 2026).
Plan and inspection: `notes/11-se3-livom-plan.md` (git-ignored).

## Summary

SE(3)-LIVOM is LiDAR (one or several) + IMU + camera:
- a **frontend**: an SE(3) iterated Kalman filter (url-kaist/se3-lio) with a VoxelMap and a
  FAST-LIVO2-style sparse-direct photometric update. The downsampling grid adapts so that each scan keeps
  about 2000 LiDAR inliers;
- an optional **online backend**: every 4 keyframes (10 s), a global plane bundle adjustment (HBA) feeds
  an iSAM2 pose graph (GTSAM).

The backend **never feeds back** into the frontend (`se3_lio/pipeline.py` only pushes poses into it). So
one run gives both trajectories, and the frontend trajectory does not depend on the backend.

**It has no ROS node.** It is a C++ core with a pybind11 module (`se3_lio`). Upstream's driver
(`tools/se3lio_run.py`, `se3_lio/datasets/comfort_bag.py`) reads GrandTour bags only: `/boxi/...` topics,
one bag per sensor, the Hesai XT32 layout and `/tf_static` frame names. The benchmark therefore adds its
own runner, the catkin package `se3_livom_lvio` (`lvio/scripts/run_common_bag.py`), which:
- reads the common bag (one pass, split per topic);
- feeds upstream's frame rule `comfort_offline.epoch_frames` and the core `SE3LIO` / `_OnlineBackend`,
  **unchanged**, with the per-frame loop of `OdometryPipeline.run`.

The algorithm source is not patched.

**Epochs = image stamps** (FAST-LIVO2's LIVO rule):
- epoch k holds the LiDAR points in [t_img(k-1), t_img(k));
- the state is propagated to t_img(k), and the pose is stamped with it (image stamp + `img_time_offset`).

**Offline mode**, like Coco-LIC: roslaunch starts the runner (`required`), which reads the bag as fast
as the core runs and exits. Upstream's paced mode (`--online-bag`, 1x) blocks on full queues and never
drops data, and upstream reports it is bit-identical to its offline mode. Pacing would change only the
wall time; `result/timing.csv` keeps the core time per frame.

## Inputs

| Sensor | COCO | BUNKER |
| --- | --- | --- |
| LiDAR | `/lvio/points_xyzirt` (OS0-128) | `/lvio/points_xyzirt` (Mid-360) |
| IMU | `/alphasense_driver_ros/imu`, 200 Hz | `/livox/imu`, 200 Hz, in g |
| Camera | `/alphasense_driver_ros/cam0/compressed`, raw fisheye (equidistant) | `/d455f/color/image_raw/compressed`, raw (plumb_bob) |
| Image rate | 30 → 10 Hz (drop 2 of 3) | 15 → 10 Hz (drop 1 of 3) |
| `img_time_offset` | +0.0018 s (Kalibr) | −0.03 s (estimated, `bunker_calibration.yaml`) |

Why these choices:
- **LiDAR, `/lvio/points_xyzirt`**: the runner needs absolute per-point times. It builds them as header
  stamp (scan start) + `time`, the same layout on both datasets. The Livox and Ouster `ring` values never
  equal 200, upstream's tag for merged Livox points, so every point is LiDAR 0.
- **IMU**: the Alphasense IMU is HW-synced with cam0 and is the Kalibr reference (as FAST-LIVO2, LVI-SAM
  and Coco-LIC). BUNKER has only the Livox IMU. No unit conversion is needed: the core scales
  acceleration by 9.81 / |mean acc of the init window| (`state_predict.cpp:77,179,235`). Both IMUs are
  synced, so `imu_time_offset` is 0 (upstream measures one per mission because GrandTour's STIM320 has
  no hardware sync).
- **Camera: raw.** Upstream's `_ImageLoader` undistorts equidistant (`cv2.fisheye`) and radtan images onto
  their own K. The core then sees a pinhole camera (`dist=[]`, as `se3lio_run.py`). The rectified
  `/lvio/*_rect` streams are not needed.
- **10 Hz**: the epochs follow the image stamps under FAST-LIVO2's rule, so this is the same decision as
  FAST-LIVO2 here, with the same count-based drop as its `topic_tools drop`.

## Configuration (`config/coco.yaml`, `config/bunker/se3_livom.yaml`)

The top-level keys are upstream's `src/se3-lio/config/comfort.yaml`, parsed by upstream's
`load_node_params`. The `lvio:` section is the benchmark's input description: topics, image drop, time
offsets, camera, extrinsics, backend and map voxel.

| Value | Source |
| --- | --- |
| downsample (0.1–0.5 m, target 2000 inliers, start 0.25 m), `max_iter` 5, VoxelMap (0.4 m, plane threshold 0.001), `residual_floor` 0.001, visual (img_point_cov 10000, patch 8, pyramid 4, outlier 500) | `comfort.yaml`, unchanged |
| `visual.grid_size` | FAST-LIVO2 rule height / 17, as `comfort.yaml` (1080 / 17): COCO 32, BUNKER 28 |
| IMU noise (acc 0.5; gyr 0.01 COCO / 0.3 BUNKER; biases 1e-4), LiDAR near cut (0.65 / 0.5 m), extrinsics, time offsets | this benchmark's FAST-LIVO2 config for the dataset. `comfort.yaml` itself copies FAST-LIVO2's `GrandTour.yaml` |
| LiDAR noise: range 0.02 m; angle 0.05° (OS0-128) / 0.15° (Mid-360) | `comfort.yaml`: its Hesai XT32 value for the spinning Ouster, its Mid-360 value for the Mid-360 (GrandTour carries the same LiDAR) |
| `point_filter_num` 1 | `comfort.yaml`: the adaptive grid handles the OS0-128 density |
| backend `threads=4`, LIO `OMP_NUM_THREADS=4` | the COMFORT leaderboard entry (`scripts/run.sh`) |

Extrinsics (FAST-LIVO2 convention):
- `extrinsic_R/T` = T_imu_lidar (p_imu = R p_lidar + T), the core's `lidar_extrinsic`;
- `Rcl/Pcl` = T_cam_lidar;
- the camera extrinsic is T_cam_imu = T_cam_lidar · T_imu_lidar⁻¹, as `se3lio_run.py` computes it.

## Outputs (`result/`)

| What | File |
| --- | --- |
| Trajectory (main, Step 5) | `trajectory_imu.tum`: frontend, IMU pose in the world frame (the first IMU pose; gravity is a separate filter state), one pose per epoch |
| Backend trajectory (extra) | `trajectory_backend_imu.tum`: the backend's estimate when the bag ends, same stamps. Exported as `export/se3-livom_backend_trajectory_tum.txt`, not evaluated |
| Map | `map.pcd`: SE(3)-LIVOM saves no map. The runner places each frame's full deskewed scan (the core's `raw_lidar`, body frame, before downsampling) with its frontend pose, and keeps one centroid per 5 cm voxel |
| Timing | `timing.csv` (core ms, resident memory, grid, LiDAR inliers, tracked visual points per frame), `backend_rounds.csv`, `summary.txt` |

The frontend is the main trajectory because it plays the same role as every other algorithm's main
trajectory (online odometry). LVI-SAM's loop-closed path is an extra in the same way.

## RViz

With RViz on (the default), the runner publishes in frame `world`, so no TF is needed. Config:
`config/se3_livom.rviz`.

| Topic | Content |
| --- | --- |
| `/se3_livom/odometry` | IMU pose |
| `/se3_livom/path` | trajectory, every 50 frames |
| `/se3_livom/cloud_registered` | current deskewed scan, at most ~20k points shown |
| `/se3_livom/map` | 0.25 m map, every 50 frames |
| `/se3_livom/image` | the undistorted gray image the photometric update uses |

On COCO the world frame is the first Alphasense IMU pose, which is z-down, so the map shows upside
down (as FAST-LIVO2's `camera_init`).

## Run directly

```shell
LVIO_DATASET=BUNKER LVIO_RVIZ=0 algorithms/SE3-LIVOM/run.sh datasets/BUNKER/common-ros1/reg-1.bag /tmp/se3-test
# runner only, first 40 s of data:
docker run --rm -v "$PWD/datasets/BUNKER/common-ros1":/lvio/in:ro -v /tmp/se3-test:/lvio/out se3-livom_noetic bash -c \
  "source devel/setup.bash && rosrun se3_livom_lvio run_common_bag.py --bag /lvio/in/reg-1.bag \
   --config /lvio/out/config/bunker/se3_livom.yaml --out /lvio/out/result --max-seconds 40"   # copy config/ to /tmp/se3-test first
```

## Results
First runs, 2026-12-01 (`ONLY_ALGOS=se3-livom`, RViz on; Steps 3–8):

| Sequence | Data / wall | Core ms per frame (mean / p95) | Peak memory | APE [m] | RPE [%] | Coverage |
| --- | --- | --- | --- | --- | --- | --- |
| reg-1 (BUNKER) | 347 s / 76 s (×4.6 real time) | 14.9 / 20.0 | 2.3 GB | **0.050** | 0.38 | 99.9 % |
| quad-easy (COCO) | 199 s / 229 s (×0.87) | 73.4 / 131.9 (16 % > 100 ms) | 5.2 GB | 0.069 | 1.34 | 100 % |

- **reg-1, for comparison** (the 2026-11-21 run): FAST-LIVO2 0.063, r3live 0.166, Coco-LIC 0.268,
  LVI-SAM 0.529 m APE.
- **reg-1, Steps 7–8**:
  - Step 7 registration fit RMSE 0.050 m (= Step 5 APE).
  - Step 8 map vs FARO: precision 0.690, recall 0.648, F 0.669; Chamfer 0.164 m (map → FARO 0.105,
    FARO → map 0.223).
  - Its recall is the highest of all maps, since the map holds every deskewed scan at full density.
- **quad-easy, for comparison** (2026-11-14): COIN-LIO 0.068, FAST-LIVO2 0.070, LVI-SAM 0.074 m APE.
  The OS0-128 scans (~131k points) make the core slower than real time there. In offline mode that
  costs only wall time.
- **Backend trajectory**: exported, not evaluated (Step 5 evaluates the main trajectory only).
