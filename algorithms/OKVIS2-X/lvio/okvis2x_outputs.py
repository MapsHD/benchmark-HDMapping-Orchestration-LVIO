#!/usr/bin/env python3
"""LVIO benchmark: convert OKVIS2-X's outputs for Step 4 (see algorithms/OKVIS2-X/NOTES.md).

    okvis2x_outputs.py <results_dir> <out_dir>

<results_dir> is the folder given to okvis2x_app_synchronous. Its CSV trajectories ('timestamp [ns], p_WS_W (3),
q_WS (x y z w), v, b_g, b_a', the IMU pose T_WS) become TUM files 't tx ty tz qx qy qz qw' in <out_dir>:
    okvis2-<mode>_trajectory.csv           -> okvis2x_trajectory_tum.txt           causal (one row per image)
    okvis2-<mode>-final_trajectory.csv     -> okvis2x_final_trajectory_tum.txt     loop-closed, after the run
    okvis2-<mode>-final-ba_trajectory.csv  -> okvis2x_final_ba_trajectory_tum.txt  after the final BA
(<mode> = slam / vio, with '-calib' when camera extrinsics are calibrated online.) Rows are kept in file order;
a row whose time is not after the previous row's is dropped and counted.

The submap meshes mesh_kf*.ply (ASCII, saved by OKVIS2-X with each submap's final pose T_WK, so in the world
frame) become okvis2x_map.pcd: their vertices (x y z, float32, binary), each mesh's repeated vertices once.
"""

import glob
import os
import re
import sys

import numpy as np

TRAJS = [
    (re.compile(r'^okvis2-[a-z-]+?(?<!-final)(?<!-final-ba)_trajectory\.csv$'), 'okvis2x_trajectory_tum.txt'),
    (re.compile(r'^okvis2-[a-z-]+-final_trajectory\.csv$'), 'okvis2x_final_trajectory_tum.txt'),
    (re.compile(r'^okvis2-[a-z-]+-final-ba_trajectory\.csv$'), 'okvis2x_final_ba_trajectory_tum.txt'),
]


def log(msg):
    print(f'okvis2x_outputs: {msg}', flush=True)


def convert_trajectory(src, dst):
    rows, dropped, last = [], 0, -1
    with open(src) as f:
        for line in f:
            cols = [c.strip() for c in line.split(',')]
            if len(cols) < 8 or not cols[0].isdigit():
                continue  # header
            t_ns = int(cols[0])
            if t_ns <= last:
                dropped += 1
                continue
            last = t_ns
            s = cols[0].rjust(10, '0')
            stamp = f'{s[:-9]}.{s[-9:]}'
            rows.append(' '.join([stamp] + ['%.9f' % float(c) for c in cols[1:8]]))
    with open(dst, 'w') as f:
        f.write('\n'.join(rows) + ('\n' if rows else ''))
    log(f'{os.path.basename(src)}: {len(rows)} poses -> {os.path.basename(dst)}'
        + (f' ({dropped} rows with a non-increasing time dropped)' if dropped else ''))


def ply_vertices(path):
    """Vertices (N,3) of an ASCII PLY written by supereight2 (x y z first; optional extra vertex properties)."""
    with open(path, 'rb') as f:
        n_vert, n_props, in_vertex = 0, 0, False
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f'{path}: no end_header')
            words = line.decode('ascii', 'replace').split()
            if not words:
                continue
            if words[0] == 'format' and words[1] != 'ascii':
                raise ValueError(f'{path}: not an ASCII PLY ({words[1]})')
            if words[0] == 'element':
                in_vertex = words[1] == 'vertex'
                if in_vertex:
                    n_vert = int(words[2])
            elif words[0] == 'property' and in_vertex:
                n_props += 1
            elif words[0] == 'end_header':
                break
        if n_vert == 0:
            return np.empty((0, 3), dtype=np.float32)
        data = np.loadtxt(f, dtype=np.float32, max_rows=n_vert, usecols=(0, 1, 2), ndmin=2)
    if data.shape[0] != n_vert:
        raise ValueError(f'{path}: {data.shape[0]} of {n_vert} vertices read')
    return data


def write_pcd(path, xyz):
    header = ('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
              f'COUNT 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n')
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(np.ascontiguousarray(xyz, dtype='<f4').tobytes())


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    res, out = sys.argv[1], sys.argv[2]
    names = sorted(os.listdir(res)) if os.path.isdir(res) else []
    for pattern, dst in TRAJS:
        matches = [n for n in names if pattern.match(n)]
        if len(matches) != 1:
            log(f'expected one file for {dst}, found {matches}')
            continue
        convert_trajectory(os.path.join(res, matches[0]), os.path.join(out, dst))

    meshes = sorted(glob.glob(os.path.join(res, 'mesh_kf*.ply')))
    if not meshes:
        log('no submap meshes (mesh_kf*.ply): no map')
        return
    parts, total = [], 0
    for m in meshes:
        v = ply_vertices(m)
        total += len(v)
        if len(v):
            parts.append(np.unique(v, axis=0))
    xyz = np.concatenate(parts) if parts else np.empty((0, 3), dtype=np.float32)
    write_pcd(os.path.join(out, 'okvis2x_map.pcd'), xyz)
    log(f'{len(meshes)} submap meshes, {total} vertices, {len(xyz)} after removing repeats -> okvis2x_map.pcd')


if __name__ == '__main__':
    main()
