#!/usr/bin/env python3
"""Step 7: register every run's map to the ground-truth frame, as the LIO benchmark's Step 7.

The LIO benchmark's Step 7 runs HDMapping's session_to_session_rigid_registration on two HDMapping
sessions: the ground-truth session (target) and the algorithm's session (source). The tool pairs every
source trajectory node with the first target node at or after its stamp (std::lower_bound, no
interpolation), fits one rigid transform to the paired positions (Gauss-Newton, 100 iterations,
unweighted), and saves the source session's points (decimated with the bucket size) moved by it as one
LAZ file. Same tool here, run unchanged; this script writes the source sessions and checks the result.

For each selected (sequence, algorithm), on datasets with ground_truth.session in
steps/1_prepare_data/<dataset>_calibration.yaml (BUNKER):
  1. write the run as an HDMapping session, results/<seq>/evaluation/registration/<id>/session/:
       scan_lio_0.laz       the Step 4 map (results/<seq>/<id>/export/<id>_map.ply, the algorithm's world
                            frame) relative to the chunk pose; intensity (RGB maps: luminance); gps_time 0
                            (the map has no point times). One chunk: the map is one cloud, not timed scans.
       trajectory_lio_0.csv the Step 4 trajectory as the pose of the ground-truth body frame
                                T_world_base = T_world_body * T_body_lidar * T_lidar_base   (as Step 5),
                            only the nodes inside the ground-truth time span
       lio_initial_poses.reg, poses.reg (the chunk pose = first node), session.json (relative paths);
  2. run  session_to_session_rigid_registration <GT session> session/session.json registered.laz <bucket>
     in the run's folder (it writes sanity_check_trg.txt and sanity_check_src.txt there);
  3. check the result as the LIO benchmark's validate_registration.py does (exit code, failure messages in
     the log, the completion line, both sanity-check files, a valid LAZ header with points), then
     recompute the fit residual from the transform (mean as the tool prints it, labelled 'RMSE'; and the
     real RMSE) and compare the transform with Step 5's Umeyama alignment (diagnostic).

Two inputs differ from the LIO benchmark's sessions, both so that the tool gets what it assumes:
  - nodes before the first ground-truth stamp are left out: lower_bound pairs each of them with the
    first ground-truth pose. On reg-1 every run starts ~20 s (~200 nodes, up to 4.1 m of motion) before
    the ground truth; LIO's fast-lio session gives the 0.35 m 'RMSE' of LIO's registration.log with them
    and 0.146 m RMSE (= its evo APE) without them (notes/10). Nodes after the last ground-truth stamp are
    skipped by the tool itself; they are left out too.
  - the trajectory is the ground-truth body frame (the LiDAR on BUNKER), not the algorithm's body frame
    (mostly the IMU), so the fit compares positions of the same point.

Writes results/<seq>/evaluation/registration/<id>/{session/, registered.laz, registration.log,
sanity_check_trg.txt, sanity_check_src.txt, registration.json} and rebuilds
results/evaluation/registration_summary.{csv,md} from every registration.json on disk.
Runs in the lvio-registration image (register_maps.sh).
"""

import argparse
import csv
import datetime
import json
import math
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import laspy
import numpy as np
import yaml

# common/lvio_py, on PYTHONPATH (register_maps.sh mounts it)
from lvio_trajectory import (NS, TrajectoryError, format_time_ns, normalize_quats, quat_to_rot, read_gt_csv,
                             read_tum, right_multiply, rigid_from_spec)
from lvio_results import missing_reason, spec_for_dataset, trajectory_path

TOOL = 'session_to_session_rigid_registration'
MIN_NODES = 20
CSV_HEADER = ('timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 '
              'pose20 pose21 pose22 pose23 timestampUnix_nanoseconds om_rad fi_rad ka_rad')
# As the LIO benchmark's validate_registration.py: HDMapping can exit 0 after a solver or LAZ failure.
FAILURE_DIAGNOSTICS = re.compile(
    r'AtPA=AtPB FAILED|DLL ERROR|problem with saving file|Rigid registration failed|ERROR:|'
    r'(^|[^a-zA-Z0-9_])[-+]?(nan|inf|infinity)([^a-zA-Z0-9_]|$)',
    re.IGNORECASE,
)
PLY_TYPES = {'char': 'i1', 'int8': 'i1', 'uchar': 'u1', 'uint8': 'u1', 'short': '<i2', 'int16': '<i2',
             'ushort': '<u2', 'uint16': '<u2', 'int': '<i4', 'int32': '<i4', 'uint': '<u4', 'uint32': '<u4',
             'float': '<f4', 'float32': '<f4', 'double': '<f8', 'float64': '<f8'}


class RegistrationError(ValueError):
    """The registration of one run failed."""


def log(msg):
    print(f'[register] {msg}', flush=True)


# ------------------------------------------------------------------ inputs

def read_ply(path):
    """Binary little-endian PLY vertices (as Step 4 writes them) -> (xyz float64, intensity float64, attribute)."""
    with open(path, 'rb') as f:
        if f.readline().strip() != b'ply':
            raise RegistrationError(f'{path} is not a PLY file')
        props, count, fmt = [], None, None
        while True:
            line = f.readline()
            if not line:
                raise RegistrationError(f'{path}: no end_header')
            words = line.decode('ascii', 'replace').split()
            if not words or words[0] == 'comment':
                continue
            if words[0] == 'format':
                fmt = words[1]
            elif words[:2] == ['element', 'vertex']:
                count = int(words[2])
            elif words[0] == 'property' and count is not None:
                if words[1] == 'list' or words[1] not in PLY_TYPES:
                    raise RegistrationError(f'{path}: unsupported property {" ".join(words[1:])}')
                props.append((words[2], PLY_TYPES[words[1]]))
            elif words[0] == 'end_header':
                break
        if fmt != 'binary_little_endian' or count is None:
            raise RegistrationError(f'{path}: expected a binary_little_endian vertex list, got {fmt}')
        data = np.fromfile(f, dtype=np.dtype(props), count=count)
    if len(data) != count:
        raise RegistrationError(f'{path}: {len(data)} of {count} vertices')
    names = data.dtype.names
    xyz = np.stack([data['x'], data['y'], data['z']], axis=1).astype(np.float64)
    if 'intensity' in names:
        return xyz, data['intensity'].astype(np.float64), 'intensity'
    if all(c in names for c in ('red', 'green', 'blue')):
        lum = 0.299 * data['red'] + 0.587 * data['green'] + 0.114 * data['blue']
        return xyz, lum.astype(np.float64), 'luminance of rgb'
    return xyz, np.zeros(len(xyz)), 'none (0)'


def read_ground_truth(datasets, dataset, sequence, calib):
    """All ground-truth poses (not thinned) and the session path of a dataset's calibration."""
    spec = calib['ground_truth']
    path = datasets / dataset / spec['file'].format(sequence=sequence)
    if spec['format'] == 'tum':
        t, p, _ = read_tum(path)
    elif spec['format'] == 'nc_csv':
        t, p, _ = read_gt_csv(path)
    else:
        raise TrajectoryError(f"unknown ground_truth format {spec['format']!r}")
    order = np.argsort(t, kind='stable')
    return t[order], p[order], path


# ------------------------------------------------------------------ session writer

def tait_bryan_from_matrix(m):
    """om, fi, ka as HDMapping's pose_tait_bryan_from_affine_matrix (and the LIO converters)."""
    if m[0, 2] < 1:
        if m[0, 2] > -1:
            return math.atan2(-m[1, 2], m[2, 2]), math.asin(m[0, 2]), math.atan2(-m[0, 1], m[0, 0])
        return -math.atan2(m[1, 0], m[1, 1]), -math.pi / 2, 0.0
    return math.atan2(m[1, 0], m[1, 1]), math.pi / 2, 0.0


def write_laz(path, xyz, intensity):
    """LAS 1.2 point format 1, 0.1 mm resolution, LAZ-compressed (as the LIO benchmark's PIN-SLAM converter)."""
    header = laspy.LasHeader(version='1.2', point_format=1)
    header.scales = np.array([0.0001, 0.0001, 0.0001])
    header.offsets = np.zeros(3)
    las = laspy.LasData(header)
    las.x, las.y, las.z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    las.intensity = np.clip(np.round(intensity), 0, 65535).astype(np.uint16)
    las.gps_time = np.zeros(len(xyz))
    las.write(str(path))


def write_reg(path, name, pose):
    with open(path, 'w') as f:
        f.write(f'1\n{name}\n')
        for r in range(3):
            f.write(' '.join(f'{pose[r, c]:.17g}' for c in range(4)) + '\n')
        f.write('0 0 0 1\n')


def write_session(folder, t_ns, poses, xyz, intensity):
    """One-chunk HDMapping session: points and trajectory relative to the first pose."""
    folder.mkdir(parents=True)
    pose0 = poses[0]
    inv0 = np.linalg.inv(pose0)
    write_laz(folder / 'scan_lio_0.laz', xyz @ inv0[:3, :3].T + inv0[:3, 3], intensity)
    with open(folder / 'trajectory_lio_0.csv', 'w') as f:
        f.write(CSV_HEADER + '\n')
        for t, T in zip(t_ns, poses):
            rel = inv0 @ T
            om, fi, ka = tait_bryan_from_matrix(T)
            values = ' '.join(f'{rel[r, c]:.17g}' for r in range(3) for c in range(4))
            # trailing space as in the ground-truth session and the LIO converters
            f.write(f'{int(t)} {values} {int(t)} {om:.17g} {fi:.17g} {ka:.17g} \n')
    for name in ('lio_initial_poses.reg', 'poses.reg'):
        write_reg(folder / name, 'scan_lio_0.laz', pose0)
    session = {
        'Session Settings': {
            'folder_name': '.',
            'initial_poses_file_name': 'lio_initial_poses.reg',
            'lidar_odometry_version': 'LVIO benchmark Step 7',
            'offset_x': 0.0, 'offset_y': 0.0, 'offset_z': 0.0,
            'out_folder_name': '.',
            'out_poses_file_name': 'poses.reg',
            'poses_file_name': 'poses.reg',
        },
        'laz_file_names': [{'file_name': 'scan_lio_0.laz'}],
    }
    (folder / 'session.json').write_text(json.dumps(session, indent=2, sort_keys=True) + '\n')


# ------------------------------------------------------------------ checks (as LIO validate_registration.py)

def validate_laz(path):
    """Point count of a LAS/LAZ file after checking its header."""
    with open(path, 'rb') as handle:
        header = handle.read(375)
    if len(header) < 227 or header[:4] != b'LASF':
        raise RegistrationError('missing or truncated LAS header')
    version = tuple(header[24:26])
    minimum_header_size = {(1, 2): 227, (1, 3): 235, (1, 4): 375}.get(version)
    if minimum_header_size is None:
        raise RegistrationError(f'unsupported LAS version {version}')
    if len(header) < minimum_header_size:
        raise RegistrationError('truncated LAS header')
    header_size, data_offset = struct.unpack_from('<HI', header, 94)
    if header_size < minimum_header_size or data_offset < header_size:
        raise RegistrationError('invalid header size or point-data offset')
    if Path(path).stat().st_size <= data_offset:
        raise RegistrationError('no point data follows the header')
    points = struct.unpack_from('<I', header, 107)[0]
    if version == (1, 4):
        points = struct.unpack_from('<Q', header, 247)[0] or points
    if points == 0:
        raise RegistrationError('registered point cloud contains no points')
    scales_and_offsets = struct.unpack_from('<6d', header, 131)
    bounds = struct.unpack_from('<6d', header, 179)
    if not all(math.isfinite(v) for v in scales_and_offsets + bounds):
        raise RegistrationError('nonfinite coordinate metadata')
    if any(scale <= 0 for scale in scales_and_offsets[:3]):
        raise RegistrationError('invalid coordinate scales')
    if any(bounds[i] < bounds[i + 1] for i in (0, 2, 4)):
        raise RegistrationError('invalid coordinate bounds')
    return points


def parse_log(text, laz):
    """Transform, correspondences and the last printed residual of the tool's output."""
    for line in text.splitlines():
        if FAILURE_DIAGNOSTICS.search(line):
            raise RegistrationError(f'the registration log reports a failure: {line.strip()}')
    if f'Rigid registration completed successfully. Output saved to: {laz}' not in text:
        raise RegistrationError('the registration log has no completion line for this output')
    lines = text.splitlines()
    try:
        start = lines.index('Rigid transform: ') + 1
    except ValueError:
        start = next((i + 1 for i, l in enumerate(lines) if l.strip() == 'Rigid transform:'), None)
    if start is None:
        raise RegistrationError('the registration log has no rigid transform')
    T = np.array([[float(v) for v in lines[start + r].split()] for r in range(4)])
    if T.shape != (4, 4) or not np.allclose(T[3], [0, 0, 0, 1]) or abs(np.linalg.det(T[:3, :3]) - 1) > 1e-6:
        raise RegistrationError(f'the logged transform is not rigid: {T.tolist()}')
    found = re.findall(r'^Found (\d+) correspondences\.', text, re.MULTILINE)
    residuals = re.findall(r'^RMSE: (\S+)', text, re.MULTILINE)
    if not found or not residuals:
        raise RegistrationError('the registration log has no correspondence count or residual')
    return T, int(found[-1]), float(residuals[-1]), len(residuals)


# ------------------------------------------------------------------ one run

def register_run(args, seq, dataset, algo, algo_dir, gt, gt_session, out_dir):
    run = args.results / seq / algo
    export_json = run / 'export' / 'export.json'
    tum = trajectory_path(args.results, seq, algo)
    if not export_json.is_file() or not tum.is_file():
        return {'status': 'missing', 'reason': missing_reason(args.results, seq, algo)}
    export = json.loads(export_json.read_text())
    map_name = (export.get('files') or {}).get('map')
    if not map_name or not (run / 'export' / map_name).is_file():
        return {'status': 'missing', 'reason': 'no map in the Step 4 export'}
    map_path = run / 'export' / map_name

    # trajectory of the ground-truth body frame (as Step 5)
    spec_path = args.algorithms / algo_dir / 'export.yaml'
    spec = spec_for_dataset(yaml.safe_load(spec_path.read_text()), dataset)
    if 'lidar_extrinsic' not in spec:
        raise RegistrationError(f'{spec_path} has no lidar_extrinsic')
    T_body_base = rigid_from_spec(spec['lidar_extrinsic'], run) @ args.T_lidar_base
    t_all, p_body, q_body = read_tum(tum)
    p_base, q_base = right_multiply(p_body, normalize_quats(q_body), T_body_base)
    t_gt, p_gt = gt
    inside = (t_all >= t_gt[0]) & (t_all <= t_gt[-1])
    if inside.sum() < MIN_NODES:
        raise RegistrationError(f'only {int(inside.sum())} trajectory nodes lie inside the ground-truth time span')
    t_ns = t_all[inside]
    poses = np.tile(np.eye(4), (len(t_ns), 1, 1))
    poses[:, :3, :3] = quat_to_rot(q_base[inside])
    poses[:, :3, 3] = p_base[inside]

    xyz, intensity, attribute = read_ply(map_path)
    if len(xyz) == 0:
        raise RegistrationError(f'{map_path} has no points')
    write_session(out_dir / 'session', t_ns, poses, xyz, intensity)

    # the tool, unchanged (as the LIO benchmark's register_sessions.sh)
    laz = out_dir / 'registered.laz'
    log_path = out_dir / 'registration.log'
    command = [TOOL, str(gt_session), str(out_dir / 'session' / 'session.json'), str(laz), f'{args.bucket_size:g}']
    with open(log_path, 'w') as f:
        f.write(f'Registration bucket size: {args.bucket_size:g}\n$ {" ".join(command)}\n')
        f.flush()
        proc = subprocess.run(command, cwd=out_dir, stdout=f, stderr=subprocess.STDOUT, text=True)
    text = log_path.read_text()
    if proc.returncode != 0:
        tail = ' | '.join(l for l in text.splitlines()[-3:] if l.strip())
        raise RegistrationError(f'{TOOL} exited with {proc.returncode}: {tail} (see {log_path})')
    T, correspondences, residual_tool, iterations = parse_log(text, laz)
    sanity = {}
    for name in ('sanity_check_trg.txt', 'sanity_check_src.txt'):
        path = out_dir / name
        if not path.is_file() or path.stat().st_size == 0:
            raise RegistrationError(f'missing or empty sanity-check trajectory {path}')
        sanity[name] = sum(1 for _ in open(path))
    if sanity['sanity_check_src.txt'] != len(t_ns):
        raise RegistrationError(f"the tool read {sanity['sanity_check_src.txt']} source nodes, the session has {len(t_ns)}")
    registered_points = validate_laz(laz)

    # the tool's pairing, recomputed: first ground-truth stamp >= the node's stamp
    idx = np.searchsorted(t_gt, t_ns, side='left')
    ok = idx < len(t_gt)
    moved = poses[ok, :3, 3] @ T[:3, :3].T + T[:3, 3]
    residual = np.linalg.norm(moved - p_gt[idx[ok]], axis=1)
    stamp_gap_ms = (t_gt[idx[ok]] - t_ns[ok]) / 1e6
    warnings = []
    if int(ok.sum()) != correspondences:
        warnings.append(f'the tool found {correspondences} correspondences, the recomputation {int(ok.sum())}')
    if abs(residual.mean() - residual_tool) > 0.01:
        warnings.append(f'the recomputed mean residual {residual.mean():.4f} m differs from the logged '
                        f'{residual_tool:.4f} m (the log prints the residual before the last update)')

    doc = {
        'status': 'ok',
        'inputs': {'map': str(map_path.relative_to(args.results)), 'trajectory': str(tum.relative_to(args.results)),
                   'spec': f'algorithms/{algo_dir}/export.yaml', 'map_kind': (export.get('map') or {}).get('kind'),
                   'map_description': (export.get('map') or {}).get('description')},
        'session': {
            'folder': 'session', 'chunks': 1, 'points': int(len(xyz)), 'intensity': attribute,
            'trajectory_frame': 'ground-truth body frame (T_world_body * T_body_lidar * T_lidar_base, as Step 5)',
            'nodes': int(len(t_ns)), 'nodes_in_export': int(len(t_all)),
            'nodes_left_out_before_ground_truth': int((t_all < t_gt[0]).sum()),
            'nodes_left_out_after_ground_truth': int((t_all > t_gt[-1]).sum()),
            'first_node': format_time_ns(t_ns[0]), 'last_node': format_time_ns(t_ns[-1]),
        },
        'target': {'session': str(gt_session.relative_to(args.datasets)), 'nodes': sanity['sanity_check_trg.txt']},
        'tool': {'name': TOOL, 'hdmapping_commit': args.hdmapping_commit, 'bucket_size_m': args.bucket_size,
                 'iterations': iterations},
        'transform': {'matrix': np.round(T, 10).tolist(),
                      'meaning': 'p_ground_truth = R * p_algorithm_world + t (applied to the map and the trajectory)'},
        'fit': {'correspondences': correspondences,
                'mean_residual_m': round(float(residual.mean()), 6),
                'logged_residual_m': residual_tool,
                'rmse_m': round(float(np.sqrt((residual ** 2).mean())), 6),
                'max_residual_m': round(float(residual.max()), 6),
                'pairing': 'each node with the first ground-truth node at or after its stamp (std::lower_bound)',
                'pairing_stamp_gap_ms': {'median': round(float(np.median(stamp_gap_ms)), 3),
                                         'max': round(float(stamp_gap_ms.max()), 3)}},
        'registered': {'laz': 'registered.laz', 'points': int(registered_points)},
        'warnings': warnings,
    }

    # diagnostic: Step 5's Umeyama alignment (same world frames, interpolated at the ground-truth stamps)
    step5 = args.results / seq / 'evaluation' / 'trajectories' / algo / 'metrics.json'
    if step5.is_file():
        m5 = json.loads(step5.read_text())
        if m5.get('status') == 'ok' and m5.get('alignment'):
            R5 = np.asarray(m5['alignment']['rotation'], dtype=np.float64)
            t5 = np.asarray(m5['alignment']['translation'], dtype=np.float64)
            shift = np.linalg.norm(xyz @ (T[:3, :3] - R5).T + (T[:3, 3] - t5), axis=1)
            cos = np.clip((np.trace(T[:3, :3] @ R5.T) - 1) / 2, -1, 1)
            doc['vs_step5_alignment'] = {
                'rotation_deg': round(float(np.degrees(np.arccos(cos))), 4),
                'map_shift_mean_m': round(float(shift.mean()), 4),
                'map_shift_max_m': round(float(shift.max()), 4),
                'step5_ape_rmse_m': (m5.get('ape_translation_m') or {}).get('rmse'),
                'meaning': 'how far the map points land from where Step 5\'s alignment would put them'}
    return doc


# ------------------------------------------------------------------ summary

SUMMARY_FIELDS = ['sequence', 'algorithm', 'status', 'reason', 'map_kind', 'map_points', 'nodes',
                  'nodes_left_out_before_gt', 'correspondences', 'fit_mean_residual_m', 'fit_rmse_m',
                  'registered_points', 'vs_step5_rotation_deg', 'vs_step5_map_shift_mean_m',
                  'vs_step5_map_shift_max_m', 'bucket_size_m', 'registered_laz']


def summary_row(seq, algo, doc):
    s, f, v = doc.get('session', {}), doc.get('fit', {}), doc.get('vs_step5_alignment', {})
    ok = doc.get('status') == 'ok'
    return {
        'sequence': seq, 'algorithm': algo, 'status': doc.get('status'), 'reason': doc.get('reason', ''),
        'map_kind': (doc.get('inputs') or {}).get('map_kind', ''), 'map_points': s.get('points', ''),
        'nodes': s.get('nodes', ''), 'nodes_left_out_before_gt': s.get('nodes_left_out_before_ground_truth', ''),
        'correspondences': f.get('correspondences', ''), 'fit_mean_residual_m': f.get('mean_residual_m', ''),
        'fit_rmse_m': f.get('rmse_m', ''), 'registered_points': (doc.get('registered') or {}).get('points', ''),
        'vs_step5_rotation_deg': v.get('rotation_deg', ''), 'vs_step5_map_shift_mean_m': v.get('map_shift_mean_m', ''),
        'vs_step5_map_shift_max_m': v.get('map_shift_max_m', ''),
        'bucket_size_m': (doc.get('tool') or {}).get('bucket_size_m', ''),
        'registered_laz': f'{seq}/evaluation/registration/{algo}/registered.laz' if ok else '',
    }


def fmt(value, spec):
    return format(value, spec) if isinstance(value, (int, float)) else '–'


def write_summary(results, seqs, algos, has_session):
    rows = []
    for seq, dataset in seqs:
        for algo, _ in algos:
            path = results / seq / 'evaluation' / 'registration' / algo / 'registration.json'
            if not has_session[dataset]:
                doc = {'status': 'n/a', 'reason': f'no ground-truth session for {dataset} '
                                                  f'(ground_truth.session in {dataset.lower()}_calibration.yaml)'}
            elif path.is_file():
                doc = json.loads(path.read_text())
            else:
                doc = {'status': 'not run', 'reason': 'not registered yet (Step 7)'}
            rows.append(summary_row(seq, algo, doc))
    out = results / 'evaluation'
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'registration_summary.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
        writer.writeheader()
        writer.writerows(rows)

    lines = ['# Map registration (Step 7)', '',
             'Each run\'s Step 4 map is registered to the ground-truth frame (the FARO frame on BUNKER) with '
             'HDMapping\'s `session_to_session_rigid_registration`, as in the LIO benchmark\'s Step 7: one rigid '
             'transform fitted to the run\'s trajectory nodes paired with the ground-truth session by stamp '
             '(first ground-truth node at or after the node). The session holds the Step 4 map and the Step 4 '
             'trajectory as the ground-truth body frame, only inside the ground-truth time span.', '',
             '"Fit" = distance of the paired positions after the transform. "vs Step 5" = how far the map '
             'points land from where Step 5\'s Umeyama alignment puts them (a cross-check; both fit the same '
             'trajectory, Step 5 interpolated at the ground-truth stamps).', '']
    for seq, dataset in seqs:
        seq_rows = [r for r in rows if r['sequence'] == seq]
        if not has_session[dataset]:
            continue
        lines += [f'## {seq} ({dataset})', '',
                  '| Algorithm | Status | Map | Map points | Nodes (left out before GT) | Fit mean [m] | Fit RMSE [m] '
                  '| vs Step 5 rot [deg] | vs Step 5 shift mean / max [m] |',
                  '| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |']
        for r in seq_rows:
            status = r['status'] + (f" ({r['reason']})" if r['reason'] else '')
            nodes = f"{r['nodes']} ({r['nodes_left_out_before_gt']})" if r['nodes'] != '' else '–'
            shift = (f"{fmt(r['vs_step5_map_shift_mean_m'], '.3f')} / {fmt(r['vs_step5_map_shift_max_m'], '.3f')}"
                     if r['vs_step5_map_shift_mean_m'] != '' else '–')
            lines.append(f"| {r['algorithm']} | {status} | {r['map_kind'] or '–'} | {fmt(r['map_points'], 'd')} | {nodes} "
                         f"| {fmt(r['fit_mean_residual_m'], '.3f')} | {fmt(r['fit_rmse_m'], '.3f')} "
                         f"| {fmt(r['vs_step5_rotation_deg'], '.3f')} | {shift} |")
        lines.append('')
    skipped = sorted({d for _, d in seqs if not has_session[d]})
    if skipped:
        lines.append(f"Not registered (no ground-truth session): {', '.join(skipped)} sequences.")
        lines.append('')
    lines.append('Per-run details: `results/<sequence>/evaluation/registration/<id>/registration.json`, the tool\'s '
                 'output in `registration.log`, the registered map in `registered.laz`.')
    (out / 'registration_summary.md').write_text('\n'.join(lines) + '\n')


# ------------------------------------------------------------------ main

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--results', type=Path, required=True)
    parser.add_argument('--datasets', type=Path, required=True, help='the datasets/ folder')
    parser.add_argument('--calibration-dir', type=Path, required=True,
                        help='folder with <dataset>_calibration.yaml (ground_truth, base_frame)')
    parser.add_argument('--algorithms', type=Path, required=True, help='the algorithms/ folder (export.yaml)')
    parser.add_argument('--sequences', nargs='+', required=True, help='every sequence as id=DATASET, in order')
    parser.add_argument('--algos', nargs='+', required=True,
                        help='every algorithm as id=dir=DATASET[,DATASET...], in order')
    parser.add_argument('--select-sequences', nargs='*', default=None)
    parser.add_argument('--select-algos', nargs='*', default=None)
    parser.add_argument('--bucket-size', type=float, default=0.05,
                        help='downsampling bucket of both sessions [m] (LIO default 0.05)')
    args = parser.parse_args()
    if not (math.isfinite(args.bucket_size) and args.bucket_size > 0):
        parser.error('--bucket-size must be a positive number')
    if shutil.which(TOOL) is None:
        log(f'ERROR: {TOOL} is not on PATH (use the lvio-registration image)')
        return 1
    commit_file = Path('/workspace/hdmapping_commit.txt')
    args.hdmapping_commit = commit_file.read_text().strip() if commit_file.is_file() else 'unknown'

    seqs = [tuple(a.split('=', 1)) for a in args.sequences]
    algo_rows = [a.split('=', 2) for a in args.algos]
    algos = [(a, d) for a, d, _ in algo_rows]
    supported = {a: set(ds.split(',')) for a, _, ds in algo_rows}
    sel_seqs = set(args.select_sequences or [s for s, _ in seqs])
    sel_algos = set(args.select_algos or [a for a, _ in algos])

    calibs, has_session = {}, {}
    for _, dataset in seqs:
        if dataset not in calibs:
            path = args.calibration_dir / f'{dataset.lower()}_calibration.yaml'
            calibs[dataset] = yaml.safe_load(path.read_text()) if path.is_file() else {}
            has_session[dataset] = bool((calibs[dataset].get('ground_truth') or {}).get('session'))

    failures = 0
    for seq, dataset in seqs:
        if seq not in sel_seqs:
            continue
        if not has_session[dataset]:
            log(f'{seq} ({dataset}): n/a, no ground-truth session (ground_truth.session in '
                f'{dataset.lower()}_calibration.yaml)')
            continue
        calib = calibs[dataset]
        gt_session = args.datasets / dataset / calib['ground_truth']['session']
        if not gt_session.is_file():
            log(f'{seq}: FAILED: missing ground-truth session {gt_session}')
            failures += 1
            continue
        t_gt, p_gt, gt_path = read_ground_truth(args.datasets, dataset, seq, calib)
        args.T_lidar_base = np.linalg.inv(rigid_from_spec(calib['base_frame']['T_gt_lidar'], args.calibration_dir))
        log(f'{seq} ({dataset}): target {gt_session.relative_to(args.datasets)}, ground truth {len(t_gt)} poses '
            f'{format_time_ns(t_gt[0])}..{format_time_ns(t_gt[-1])} ({gt_path.name}), bucket {args.bucket_size:g} m')
        seq_dir = args.results / seq / 'evaluation' / 'registration'
        for algo, algo_dir in algos:
            if algo not in sel_algos:
                continue
            out_dir = seq_dir / algo
            if out_dir.exists():
                shutil.rmtree(out_dir)
            out_dir.mkdir(parents=True)
            doc = {'sequence': seq, 'dataset': dataset, 'algorithm': algo,
                   'created': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds')}
            if dataset not in supported[algo]:
                doc.update(status='n/a', reason=f'not supported on {dataset} (algorithms.conf)')
                log(f'  {algo:11s} n/a: {doc["reason"]}')
            else:
                try:
                    doc.update(register_run(args, seq, dataset, algo, algo_dir, (t_gt, p_gt), gt_session, out_dir))
                    if doc['status'] == 'ok':
                        v = doc.get('vs_step5_alignment')
                        cross = (f", vs Step 5: {v['rotation_deg']:.3f} deg, map shift mean {v['map_shift_mean_m']:.3f} m"
                                 if v else '')
                        log(f"  {algo:11s} ok: {doc['session']['nodes']} nodes "
                            f"({doc['session']['nodes_left_out_before_ground_truth']} before the ground truth left out), "
                            f"fit mean {doc['fit']['mean_residual_m']:.3f} m / RMSE {doc['fit']['rmse_m']:.3f} m, "
                            f"{doc['registered']['points']} points{cross}")
                        for w in doc['warnings']:
                            log(f'  {algo:11s} WARNING: {w}')
                    else:
                        log(f'  {algo:11s} {doc["status"]}: {doc["reason"]}')
                except (RegistrationError, TrajectoryError, OSError, ValueError, KeyError) as err:
                    doc.update(status='failed', reason=str(err))
                    failures += 1
                    log(f'  {algo:11s} FAILED: {err}')
            (out_dir / 'registration.json').write_text(json.dumps(doc, indent=1) + '\n')

    write_summary(args.results, seqs, algos, has_session)
    log(f"summary: {args.results / 'evaluation' / 'registration_summary.md'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
