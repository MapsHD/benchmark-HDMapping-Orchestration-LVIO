#!/usr/bin/env python3
"""LVIO benchmark: write a common bag as OKVIS2-X's extended EuRoC folder (see algorithms/OKVIS2-X/NOTES.md).

    bag_to_okvis2x.py <input.bag> <out_dir> --camera-topic T --imu-topic T --lidar-topic T [--acc-scale S]

Writes (the format of the README "Dataset Format" and of tools/[hilti|vbr]_bag2mrl.py):
    <out>/cam0/data/<t_ns>.jpg  each CompressedImage's bytes, unchanged (OKVIS2-X reads them with cv::imread, grey)
    <out>/cam0/data.csv         '#timestamp [ns],filename' (header stamps)
    <out>/imu0/data.csv         't_ns,w_x,w_y,w_z,a_x,a_y,a_z' in rad/s and m/s^2 (acceleration x --acc-scale:
                                9.80665 for the Livox IMU, which reports g)
    <out>/lidar0/data.csv       't_ns,x,y,z,intensity', one point per line in the LiDAR frame, in global time
                                order (OKVIS2-X reads the file in order up to each image time): t = header stamp
                                (scan start) + the point's 'time' field [s]. All points are kept.

One pass over the bag. Scans are sorted point by point; a point is written once no later scan can precede it
(points of the next scan start at its first point), so overlapping scans stay in order. A point earlier than one
already written would be out of order: it is dropped and counted (none expected).
"""

import argparse
import os
import sys
import time

import numpy as np
import rosbag

NS = 1_000_000_000
PF_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def stamp_ns(header):
    return header.stamp.secs * NS + header.stamp.nsecs


def cloud_arrays(msg, time_field):
    fields = {f.name: f for f in msg.fields}
    for name in ('x', 'y', 'z', time_field):
        if name not in fields:
            raise SystemExit(f'bag_to_okvis2x: field {name!r} not in the cloud (fields: {sorted(fields)})')
    names = ['x', 'y', 'z', time_field] + (['intensity'] if 'intensity' in fields else [])
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': names,
                      'formats': [endian + PF_DTYPES[fields[n].datatype] for n in names],
                      'offsets': [fields[n].offset for n in names],
                      'itemsize': msg.point_step})
    pts = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
    t = stamp_ns(msg.header) + np.rint(pts[time_field].astype(np.float64) * NS).astype(np.int64)
    xyzi = np.empty((len(pts), 4), dtype=np.float64)
    xyzi[:, 0] = pts['x']
    xyzi[:, 1] = pts['y']
    xyzi[:, 2] = pts['z']
    xyzi[:, 3] = pts['intensity'] if 'intensity' in fields else 0.0
    return t, xyzi


class LidarWriter:
    def __init__(self, path):
        self.f = open(path, 'w')
        self.f.write('#timestamp [ns],x,y,z,intensity\n')
        self.pend_t = np.empty(0, dtype=np.int64)
        self.pend_p = np.empty((0, 4))
        self.last = -1
        self.points = 0
        self.late = 0
        self.scans = 0
        self.first = None

    def _write(self, t, p):
        if not len(t):
            return
        rows = zip(t.tolist(), p[:, 0].tolist(), p[:, 1].tolist(), p[:, 2].tolist(), p[:, 3].tolist())
        self.f.write(''.join(['%d,%.6f,%.6f,%.6f,%.1f\n' % r for r in rows]))
        self.points += len(t)
        self.last = int(t[-1])
        if self.first is None:
            self.first = int(t[0])

    def add(self, t, p):
        self.scans += 1
        keep = t >= self.last
        if not keep.all():
            self.late += int((~keep).sum())
            t, p = t[keep], p[keep]
        if not len(t):
            return
        cutoff = t.min()
        all_t = np.concatenate([self.pend_t, t])
        all_p = np.concatenate([self.pend_p, p])
        order = np.argsort(all_t, kind='stable')
        all_t, all_p = all_t[order], all_p[order]
        n = int(np.searchsorted(all_t, cutoff, side='left'))
        self._write(all_t[:n], all_p[:n])
        self.pend_t, self.pend_p = all_t[n:], all_p[n:]

    def close(self):
        self._write(self.pend_t, self.pend_p)
        self.f.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out_dir')
    ap.add_argument('--camera-topic', required=True)
    ap.add_argument('--imu-topic', required=True)
    ap.add_argument('--lidar-topic', required=True)
    ap.add_argument('--time-field', default='time', help="per-point time field [s from the header stamp]")
    ap.add_argument('--acc-scale', type=float, default=1.0, help='IMU acceleration factor (Livox: 9.80665)')
    a = ap.parse_args()

    out = a.out_dir
    os.makedirs(os.path.join(out, 'cam0', 'data'), exist_ok=True)
    os.makedirs(os.path.join(out, 'imu0'), exist_ok=True)
    os.makedirs(os.path.join(out, 'lidar0'), exist_ok=True)

    cam_csv = open(os.path.join(out, 'cam0', 'data.csv'), 'w')
    cam_csv.write('#timestamp [ns],filename\n')
    imu_csv = open(os.path.join(out, 'imu0', 'data.csv'), 'w')
    imu_csv.write('#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],'
                  'a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n')
    lidar = LidarWriter(os.path.join(out, 'lidar0', 'data.csv'))

    n_img = n_imu = 0
    img_t = []
    imu_t = []
    last_img = last_imu = -1
    t0 = time.time()
    with rosbag.Bag(a.bag) as bag:
        topics = [a.camera_topic, a.imu_topic, a.lidar_topic]
        info = bag.get_type_and_topic_info().topics
        for tp in topics:
            if tp not in info:
                raise SystemExit(f'bag_to_okvis2x: topic {tp} not in {a.bag}')
        for topic, msg, _ in bag.read_messages(topics=topics):
            if topic == a.lidar_topic:
                t, p = cloud_arrays(msg, a.time_field)
                lidar.add(t, p)
                if lidar.scans % 500 == 0:
                    print(f'bag_to_okvis2x: {lidar.scans} scans, {lidar.points} points, {n_img} images '
                          f'({time.time() - t0:.0f} s)', flush=True)
            elif topic == a.imu_topic:
                t = stamp_ns(msg.header)
                if t <= last_imu:
                    continue  # EuRoC rows must increase; never seen in the common bags
                last_imu = t
                w, acc = msg.angular_velocity, msg.linear_acceleration
                s = a.acc_scale
                imu_csv.write('%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n'
                              % (t, w.x, w.y, w.z, acc.x * s, acc.y * s, acc.z * s))
                n_imu += 1
                imu_t.append(t)
            else:
                t = stamp_ns(msg.header)
                if t <= last_img:
                    continue
                last_img = t
                name = f'{t}.jpg'
                with open(os.path.join(out, 'cam0', 'data', name), 'wb') as f:
                    f.write(msg.data)
                cam_csv.write(f'{t},{name}\n')
                n_img += 1
                img_t.append(t)
    lidar.close()
    cam_csv.close()
    imu_csv.close()

    def span(ts):
        return f'{ts[0] / NS:.3f} .. {ts[-1] / NS:.3f}' if ts else 'none'
    print(f'bag_to_okvis2x: {n_img} images ({span(img_t)}), {n_imu} IMU samples ({span(imu_t)}, acc x {a.acc_scale}), '
          f'{lidar.points} LiDAR points from {lidar.scans} scans '
          f'({span([lidar.first, lidar.last] if lidar.first is not None else [])}), '
          f'{lidar.late} out-of-order points dropped, {time.time() - t0:.0f} s', flush=True)
    if not n_img or not n_imu or not lidar.points:
        sys.exit('bag_to_okvis2x: missing data')


if __name__ == '__main__':
    main()
