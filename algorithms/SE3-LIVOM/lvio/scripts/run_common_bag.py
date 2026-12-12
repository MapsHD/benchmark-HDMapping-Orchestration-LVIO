#!/usr/bin/env python3
"""SE(3)-LIVOM on one LVIO common bag: the benchmark's adapter (see algorithms/SE3-LIVOM/NOTES.md).

Started by config/se3_livom.launch (roslaunch, offline mode):

    run_common_bag.py --bag <common bag> --config <run>/config/<dataset yaml> --out <run>/result [--rviz true]

Upstream's runner (tools/se3lio_run.py, se3_lio/datasets/comfort_bag.py) reads GrandTour bags. This one reads
the common bag and feeds upstream's frame rule (comfort_offline.epoch_frames) and core (SE3LIO, _OnlineBackend)
unchanged, with the same per-frame loop as se3_lio.pipeline.OdometryPipeline.run:

    LiDAR   lvio.lidar_topic   PointCloud2 x y z intensity ring time (time: s from the header stamp = scan start)
    IMU     lvio.imu_topic     sensor_msgs/Imu
    camera  lvio.image_topic   CompressedImage, decimated by count like 'topic_tools drop X Y' (lvio.image_drop),
                               undistorted onto its own K by upstream's _ImageLoader (equidistant or plumb_bob)

The kept image stamps (+ lvio.img_time_offset) are the epoch ends, as upstream (FAST-LIVO2 rule): epoch k holds
the LiDAR points in [t_img(k-1), t_img(k)) and its pose is stamped t_img(k). The bag is read once, as fast as
the core runs (no 1x pacing: upstream's paced mode never drops data either, so only the wall time differs).

Writes to --out:
    trajectory_imu.tum          frontend poses: IMU pose in the world frame (the first IMU pose)
    trajectory_backend_imu.tum  online backend: its estimate when the bag ends, same stamps (lvio.backend)
    map.pcd                     deskewed scans placed with the frontend poses, one point per lvio.map_voxel
                                (centroid), binary float x y z
    timing.csv                  per frame: core ms, resident memory, downsample grid, LiDAR inliers, tracked
    backend_rounds.csv          per backend round (as upstream)
    summary.txt
A failed run writes nothing. Ctrl-C (SIGINT from roslaunch) stops reading and writes what was processed.
"""

import argparse
import collections
import os
import sys
import time

import numpy as np
import yaml
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

from se3_lio.config import CameraConfig, load_node_params
from se3_lio.datasets.comfort_offline import XT32, _filter, _ImageLoader, _Points, epoch_frames
from se3_lio.pipeline import _rot_to_quat_xyzw, _rss_mb
from se3_lio.se3_lio import SE3LIO

_PF = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}  # PointField datatypes


def log(msg):
    print(f'[se3livom] {msg}', flush=True)


def stamp_s(header):
    return int(header.stamp.sec) + int(header.stamp.nanosec) * 1e-9


# ------------------------------------------------------------------ bag input

class BagStreams:
    """One pass over the bag in bag-time order, split per topic. A topic's stream reads further only when its
    own queue is empty, so the other queues hold just what was read ahead (about one epoch)."""

    def __init__(self, path, topics):
        self._reader = Reader(path)
        self._reader.open()
        self._ts = get_typestore(Stores.ROS1_NOETIC)
        add = {}
        for c in self._reader.connections:
            d = getattr(c.msgdef, 'data', c.msgdef)
            if d:
                add.update(get_types_from_msg(d, c.msgtype))
        self._ts.register(add)
        conns = [c for c in self._reader.connections if c.topic in topics]
        missing = sorted(set(topics) - {c.topic for c in conns})
        if missing:
            raise RuntimeError(f'topic(s) not in {path}: {", ".join(missing)}')
        self._it = self._reader.messages(connections=conns)
        self._q = {t: collections.deque() for t in topics}
        self._end = False

    def _pull(self):
        if self._end:
            return False
        item = next(self._it, None)
        if item is None:
            self._end = True
            return False
        conn, _, raw = item
        self._q[conn.topic].append((conn.msgtype, raw))
        return True

    def stream(self, topic):
        q = self._q[topic]
        while True:
            while not q:
                if not self._pull():
                    return
            msgtype, raw = q.popleft()
            yield self._ts.deserialize_ros1(raw, msgtype)

    def close(self):
        self._reader.close()


def lidar_scans(msgs, min_range, point_filter_num):
    """PointCloud2 (x y z intensity ring time) -> (first raw point time, (t, xyz, ring)) per scan, as
    comfort_bag._hesai does for the XT32 layout: absolute per-point time = header stamp + time."""
    for m in msgs:
        n = int(m.width) * int(m.height)
        if n == 0:
            continue
        src = np.dtype({'names': [f.name for f in m.fields], 'formats': [_PF[f.datatype] for f in m.fields],
                        'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
        pts = np.frombuffer(m.data, dtype=src, count=n)
        pts = pts[np.isfinite(pts['x']) & np.isfinite(pts['y']) & np.isfinite(pts['z'])]
        if not len(pts):
            continue
        a = np.empty(len(pts), dtype=XT32)
        a['x'], a['y'], a['z'] = pts['x'], pts['y'], pts['z']
        a['intensity'] = pts['intensity']
        a['ring'] = pts['ring']   # Ouster 0-127, Livox line 0-3: never upstream's merged-Livox tag 200
        a['timestamp'] = stamp_s(m.header) + pts['time'].astype(np.float64)
        a = a[np.argsort(a['timestamp'], kind='stable')]
        yield float(a['timestamp'][0]), _filter(a, min_range, point_filter_num)


def imu_rows(msgs, dt):
    for m in msgs:
        a, w = m.linear_acceleration, m.angular_velocity
        yield np.array([stamp_s(m.header) + dt, a.x, a.y, a.z, w.x, w.y, w.z])


def image_epochs(msgs, drop, offset, kept):
    """(epoch end, [jpeg bytes]) per kept image. drop = (x, y): drop the first x of every y images, as
    'topic_tools drop x y' (FAST-LIVO2's decimation in this benchmark)."""
    x, y = drop
    for i, m in enumerate(msgs):
        if i % y < x:
            continue
        kept[0] += 1
        yield stamp_s(m.header) + offset, [m.data.tobytes()]


# ------------------------------------------------------------------ map

class VoxelCentroids:
    """Point centroid per voxel, merged in batches (amortised: a merge waits until the pending points
    outnumber the voxels), so memory stays bounded by the number of occupied voxels."""

    BITS, OFF = 21, 1 << 20   # 21 bits per axis: +-2^20 voxels

    def __init__(self, voxel, min_batch=2_000_000):
        self.voxel = voxel
        self._min_batch = min_batch
        self._keys = np.empty(0, np.int64)
        self._sums = np.empty((0, 3))
        self._counts = np.empty(0)
        self._pending, self._n_pending = [], 0

    def add(self, xyz):
        if len(xyz):
            self._pending.append(np.asarray(xyz, dtype=np.float64))
            self._n_pending += len(xyz)
            if self._n_pending > max(self._min_batch, len(self._keys)):
                self._merge()

    def _merge(self):
        if not self._pending:
            return
        pts = np.concatenate(self._pending)
        self._pending, self._n_pending = [], 0
        idx = np.floor(pts / self.voxel).astype(np.int64) + self.OFF
        ok = ((idx >= 0) & (idx < (1 << self.BITS))).all(axis=1)
        pts, idx = pts[ok], idx[ok]
        key = (idx[:, 0] << (2 * self.BITS)) | (idx[:, 1] << self.BITS) | idx[:, 2]
        keys = np.concatenate([self._keys, key])
        sums = np.concatenate([self._sums, pts])
        counts = np.concatenate([self._counts, np.ones(len(pts))])
        self._keys, inv = np.unique(keys, return_inverse=True)
        m = len(self._keys)
        self._sums = np.stack([np.bincount(inv, weights=sums[:, k], minlength=m) for k in range(3)], axis=1)
        self._counts = np.bincount(inv, weights=counts, minlength=m)

    def points(self):
        self._merge()
        return self._sums / self._counts[:, None]


def write_pcd(path, xyz):
    xyz = np.ascontiguousarray(xyz, dtype='<f4')
    n = len(xyz)
    header = ('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
              f'COUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n')
    with open(path + '.partial', 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(xyz.tobytes())
    os.replace(path + '.partial', path)


# ------------------------------------------------------------------ RViz

class RvizPublisher:
    """Odometry, path, current scan, a coarse map and the undistorted image for RViz (config/se3_livom.rviz).
    Only used with --rviz true; frame 'world' is the fixed frame, so no TF is needed."""

    def __init__(self, map_voxel=0.25, every=50):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import Image, PointCloud2, PointField
        self.rospy, self.PoseStamped, self.Odometry, self.Path = rospy, PoseStamped, Odometry, Path
        self.Image, self.PointCloud2, self.PointField = Image, PointCloud2, PointField
        rospy.init_node('se3_livom', disable_signals=True)   # SIGINT stays a KeyboardInterrupt for this script
        self.pub_odom = rospy.Publisher('/se3_livom/odometry', Odometry, queue_size=10)
        self.pub_path = rospy.Publisher('/se3_livom/path', Path, queue_size=1, latch=True)
        self.pub_scan = rospy.Publisher('/se3_livom/cloud_registered', PointCloud2, queue_size=2)
        self.pub_map = rospy.Publisher('/se3_livom/map', PointCloud2, queue_size=1, latch=True)
        self.pub_img = rospy.Publisher('/se3_livom/image', Image, queue_size=2)
        self.map = VoxelCentroids(map_voxel, min_batch=200_000)
        self.every = every
        self.path = Path()
        self.path.header.frame_id = 'world'
        self.n = 0

    def _stamp(self, t):
        return self.rospy.Time.from_sec(t)

    def _cloud(self, t, xyz):
        xyz = np.ascontiguousarray(xyz, dtype='<f4')
        m = self.PointCloud2()
        m.header.stamp, m.header.frame_id = self._stamp(t), 'world'
        m.height, m.width = 1, len(xyz)
        m.fields = [self.PointField(name=c, offset=4 * i, datatype=7, count=1) for i, c in enumerate('xyz')]
        m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * len(xyz), True
        m.data = xyz.tobytes()
        return m

    def publish(self, t, T, world_xyz, gray):
        if self.rospy.is_shutdown():
            return
        self.n += 1
        q, p = _rot_to_quat_xyzw(T[:3, :3]), T[:3, 3]
        odom = self.Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = self._stamp(t), 'world', 'imu'
        pose = odom.pose.pose
        pose.position.x, pose.position.y, pose.position.z = p
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        self.pub_odom.publish(odom)
        ps = self.PoseStamped()
        ps.header = odom.header
        ps.pose = pose
        self.path.poses.append(ps)
        stride = max(1, len(world_xyz) // 20000)   # display only: at most ~20k points per scan
        shown = world_xyz[::stride]
        self.pub_scan.publish(self._cloud(t, shown))
        self.map.add(shown)
        if gray is not None:
            img = self.Image()
            img.header.stamp, img.header.frame_id = odom.header.stamp, 'camera'
            img.height, img.width = gray.shape
            img.encoding, img.is_bigendian, img.step = 'mono8', 0, gray.shape[1]
            img.data = np.ascontiguousarray(gray).tobytes()
            self.pub_img.publish(img)
        if self.n % self.every == 1:
            self.path.header.stamp = odom.header.stamp
            self.pub_path.publish(self.path)
            self.pub_map.publish(self._cloud(t, self.map.points()))


# ------------------------------------------------------------------ config

def load_config(path):
    """Upstream's parameters (load_node_params, comfort.yaml keys) and the benchmark's lvio: section."""
    params = load_node_params(path)
    with open(path) as f:
        lv = yaml.safe_load(f)['lvio']
    T_imu_lidar = np.eye(4)
    T_imu_lidar[:3, :3] = np.array(lv['extrinsic_R'], dtype=float).reshape(3, 3)
    T_imu_lidar[:3, 3] = lv['extrinsic_T']
    T_cam_lidar = np.eye(4)
    T_cam_lidar[:3, :3] = np.array(lv['Rcl'], dtype=float).reshape(3, 3)
    T_cam_lidar[:3, 3] = lv['Pcl']
    cam = lv['camera']
    fx, fy, cx, cy = cam['intrinsics']
    calib = {'model': cam['distortion_model'], 'width': int(cam['resolution'][0]), 'height': int(cam['resolution'][1]),
             'K': [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0], 'D': [float(d) for d in cam['distortion_coeffs']]}
    cfg = params['config']
    if cfg.visual_en:   # as tools/se3lio_run.py: the loader undistorts, the core sees a pinhole camera
        cfg.cameras.append(CameraConfig(
            width=calib['width'], height=calib['height'], fx=fx, fy=fy, cx=cx, cy=cy, dist=[],
            fisheye=calib['model'] == 'equidistant',
            T_cam_imu=(T_cam_lidar @ np.linalg.inv(T_imu_lidar)).tolist()))
    return params, lv, T_imu_lidar, calib


def make_backend(spec):
    """_OnlineBackend from 'k=v,...' (tools/se3lio_run.py --backend), None when spec is None."""
    if spec is None:
        return None
    from se3_lio.pybind.se3_lio_pybind import _BackendParams, _OnlineBackend
    hp = _BackendParams()
    for kv in filter(None, str(spec).split(',')):
        k, v = kv.split('=')
        cur = getattr(hp, k)
        setattr(hp, k, v if isinstance(cur, str) else [float(x) for x in v.split(':')] if isinstance(cur, list)
                else type(cur)(float(v)))
    return _OnlineBackend(hp)


# ------------------------------------------------------------------ outputs

def write_tum(path, stamps, poses):
    with open(path + '.partial', 'w') as f:
        for t, T in zip(stamps, poses):
            p, q = T[:3, 3], _rot_to_quat_xyzw(T[:3, :3])
            f.write(f'{t:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n')
    os.replace(path + '.partial', path)


def main():
    argv = [a for a in sys.argv[1:] if ':=' not in a]   # roslaunch appends __name:= / __log:=
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--bag', required=True)
    ap.add_argument('--config', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--rviz', default='false', help='true: publish odometry, path, scan, map and image for RViz')
    ap.add_argument('--max-seconds', type=float, help='stop after this much data (s from the first LiDAR point)')
    a = ap.parse_args(argv)

    params, lv, T_imu_lidar, calib = load_config(a.config)
    cfg = params['config']
    os.makedirs(a.out, exist_ok=True)
    log(f'bag {a.bag}')
    log(f'config {a.config}: lidar {lv["lidar_topic"]}, imu {lv["imu_topic"]}, camera {lv["image_topic"]} '
        f'(drop {lv["image_drop"][0]} of {lv["image_drop"][1]}, {calib["model"]}), visual {cfg.visual_en}, '
        f'backend {lv.get("backend")!r}, OMP_NUM_THREADS={os.environ.get("OMP_NUM_THREADS", "unset")}')

    bag = BagStreams(a.bag, [lv['lidar_topic'], lv['imu_topic'], lv['image_topic']])
    scans = lidar_scans(bag.stream(lv['lidar_topic']), params['min_range'], params['point_filter_num'])
    first = next(scans, None)
    if first is None:
        raise RuntimeError(f'no LiDAR scan in {lv["lidar_topic"]}')
    start = first[0]   # the first raw LiDAR point opens the run, as in comfort_bag / comfort_offline._boundaries
    kept = [0]
    frames = epoch_frames(start,
                          image_epochs(bag.stream(lv['image_topic']), lv['image_drop'], float(lv['img_time_offset']), kept),
                          imu_rows(bag.stream(lv['imu_topic']), float(lv['imu_time_offset'])),
                          _Points(_chain_first(first[1], scans)),
                          [], [_ImageLoader(calib)] if cfg.visual_en else None, True)

    odom = SE3LIO(cfg, T_imu_lidar)
    backend = make_backend(lv.get('backend'))
    world_map = VoxelCentroids(float(lv['map_voxel']))
    rviz = RvizPublisher() if str(a.rviz).lower() in ('1', 'true', 'yes') else None

    stamps, poses, rows = [], [], []
    wall0, last_log, interrupted = time.perf_counter(), time.perf_counter(), False
    try:
        for frame in frames:
            t0 = time.perf_counter()
            state, cloud = odom.register_frame(frame.points, frame.point_times, frame.imu, frame.stamp,
                                               frame.lidar_idx, frame.end_time, frame.grays)
            done = time.perf_counter()
            T = np.array(state.pose)
            stamps.append(float(state.stamp))
            poses.append(T)
            rows.append((float(state.stamp), (done - t0) * 1e3, _rss_mb(), odom.leaf(), odom.inliers(), odom.num_tracked()))
            if backend is not None:   # as OdometryPipeline.run
                acc = frame.imu[:, 1:4].mean(0) if frame.imu is not None and len(frame.imu) else np.full(3, np.nan)
                backend.push(_rot_to_quat_xyzw(T[:3, :3]), T[:3, 3], cloud, float(state.stamp),
                             acc, np.asarray(state.ba, dtype=float), np.asarray(state.grav, dtype=float))
            world = np.asarray(cloud) @ T[:3, :3].T + T[:3, 3] if len(cloud) else np.empty((0, 3))
            world_map.add(world)
            if rviz is not None:
                rviz.publish(stamps[-1], T, world, frame.grays[0] if frame.grays else None)
            if done - last_log > 10:
                last_log = done
                ms = np.array([r[1] for r in rows[-100:]])
                log(f'{stamps[-1] - start:8.1f} s of data, {len(stamps)} frames, core ms (last 100) mean {ms.mean():.1f} '
                    f'max {ms.max():.1f}, leaf {odom.leaf():.2f} m, inliers {odom.inliers()}, tracked {odom.num_tracked()}, '
                    f'rss {rows[-1][2] / 1024:.1f} GB')
            if a.max_seconds and stamps[-1] - start >= a.max_seconds:
                log(f'--max-seconds {a.max_seconds} reached')
                break
    except KeyboardInterrupt:
        interrupted = True
        log('interrupted: writing what was processed')
    finally:
        bag.close()
    wall = time.perf_counter() - wall0

    if len(stamps) < 2:
        raise RuntimeError(f'only {len(stamps)} pose(s) estimated')
    out = lambda name: os.path.join(a.out, name)
    write_tum(out('trajectory_imu.tum'), stamps, poses)
    with open(out('timing.csv'), 'w') as f:
        f.write('stamp,ms,rss_mb,leaf_m,inliers,tracked\n')
        for r in rows:
            f.write(f'{r[0]:.9f},{r[1]:.3f},{r[2]:.0f},{r[3]:.3f},{r[4]},{r[5]}\n')
    pts = world_map.points()
    write_pcd(out('map.pcd'), pts)
    if backend is not None:
        write_tum(out('trajectory_backend_imu.tum'), stamps, list(backend.finish()))
        st = np.array(backend.stats()).reshape(-1, 8)
        np.savetxt(out('backend_rounds.csv'), st, fmt=['%d', '%d', '%d', '%d', '%.1f', '%.1f', '%d', '%.0f'],
                   delimiter=',', header='round,start_scan,kfs,iters,ba_ms,pgo_ms,done_scan,rss_mb', comments='')

    ms = np.array([r[1] for r in rows])
    pos = np.array([T[:3, 3] for T in poses])
    data_s = stamps[-1] - stamps[0]
    summary = [
        f'frames: {len(stamps)} ({kept[0]} images kept), data {data_s:.1f} s, wall {wall:.1f} s '
        f'(x{data_s / wall:.2f} real time){" - INTERRUPTED" if interrupted else ""}',
        f'path length: {np.linalg.norm(np.diff(pos, axis=0), axis=1).sum():.3f} m, final position {np.round(pos[-1], 3).tolist()}',
        f'core ms/frame: mean {ms.mean():.1f}, p95 {np.percentile(ms, 95):.1f}, max {ms.max():.1f}, '
        f'>100 ms {np.mean(ms > 100) * 100:.2f} %',
        f'visual tracked/frame: median {np.median([r[5] for r in rows]):.0f}',
        f'map: {len(pts)} points ({lv["map_voxel"]} m voxels)',
        f'peak rss: {max(r[2] for r in rows) / 1024:.2f} GB',
    ]
    with open(out('summary.txt'), 'w') as f:
        f.write('\n'.join(summary) + '\n')
    for line in summary:
        log(line)
    log(f'done frames={len(stamps)} -> {out("trajectory_imu.tum")}')
    if interrupted:
        sys.exit(130)


def _chain_first(first, rest):
    """The first scan (already read to find the start), then the rest without their first-point times."""
    yield first
    for _, scan in rest:
        yield scan


if __name__ == '__main__':
    main()
