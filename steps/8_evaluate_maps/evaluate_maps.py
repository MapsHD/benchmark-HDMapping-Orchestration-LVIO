#!/usr/bin/env python3
"""Step 8: point-cloud metrics of every registered map against the reference map, as the LIO benchmark's Step 8.

The LIO benchmark's Step 8 converts the FARO reference and each Step 7 registered.laz to PLY and runs
MapsHD point_clouds_evaluation's CLI on them (python -m pointcloud_metrics <reference> <algorithm>
--threshold T --voxel-size V): open3d voxel filter (centroid per voxel) on both clouds, then nearest
neighbours (scipy cKDTree) both ways:
    Chamfer      mean of the two mean NN distances (and each direction)
    Hausdorff    max NN distance over both directions
    precision    share of map points closer than T to the reference   (strict <)
    recall       share of reference points closer than T to the map  (strict <)
    F-score      2 P R / (P + R)
    RMSE         reference-to-map NN RMSE (the counts differ)
The CLI is reference-first and its precision helper treats the first cloud as the prediction, so its
'precision' is the recall and vice versa; they are swapped back, as in the LIO benchmark.

Here, for each selected sequence whose dataset has ground_truth.reference_map (BUNKER: the FARO map):
  1. reference, once per sequence (results/<seq>/evaluation/maps/reference/): the reference map
     (.pcd or .las/.laz) without the points farther than --reference-radius from the ground-truth
     path (3D), written as faro.ply (x y z intensity, full resolution; Step 9 renders it too).
     On reg-1 the default 20 m drops exactly one FARO point, at z = -54 m and 68 m from the path,
     which otherwise sets the Hausdorff distance of every map (LIO's table: ~59 m for all). The maps
     are never cropped. --reference-radius 0 keeps the whole reference (as LIO).
  2. per run with a Step 7 registration: registered.laz -> registered.ply (x y z intensity), then the
     CLI, unchanged, with the LIO defaults (voxel 0.05 m, threshold 0.05 m).
Writes results/<seq>/evaluation/maps/<id>/{registered.ply, upstream_metrics.json, evaluation.log,
metrics.json} and rebuilds results/evaluation/map_summary.{csv,md,tex} from every metrics.json on disk.
Runs in the lvio-maps image (evaluate_maps.sh).
"""

import argparse
import csv
import datetime
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import laspy
import numpy as np
import yaml
from scipy.spatial import cKDTree

# common/lvio_py, on PYTHONPATH (evaluate_maps.sh mounts it)
from lvio_trajectory import read_gt_csv, read_tum

UPSTREAM_METRIC_MAP = {          # as the LIO benchmark's evaluate_clouds.py
    'chamfer_distance_m': 'chamfer_distance',
    'chamfer_algorithm_to_faro_m': 'chamfer_pc2_to_pc1',
    'chamfer_faro_to_algorithm_m': 'chamfer_pc1_to_pc2',
    'hausdorff_distance_m': 'hausdorff_distance',
    # The CLI is reference-first, but its precision helper treats pc1 as predictions.
    'precision': 'recall',
    'recall': 'precision',
    'fscore': 'fscore',
    'rmse_m': 'rmse',
}
METRIC_FIELDS = tuple(UPSTREAM_METRIC_MAP)
PCD_TYPES = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): 'u1', ('U', 2): '<u2', ('U', 4): '<u4',
             ('I', 1): 'i1', ('I', 2): '<i2', ('I', 4): '<i4'}


class EvaluationError(ValueError):
    """The evaluation of one run (or a reference) failed."""


def log(msg):
    print(f'[maps] {msg}', flush=True)


# ------------------------------------------------------------------ point cloud files

def read_pcd(path):
    """Binary PCD -> (xyz float64, intensity float64). Intensity: the 'intensity' field, else the mean of rgb."""
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise EvaluationError(f'{path}: no DATA line')
            words = line.decode('ascii', 'replace').split()
            if not words or words[0].startswith('#'):
                continue
            header[words[0].upper()] = words[1:]
            if words[0].upper() == 'DATA':
                break
        if header['DATA'][0] != 'binary':
            raise EvaluationError(f"{path}: DATA {header['DATA'][0]} is not supported (binary only)")
        fields, sizes, types = header['FIELDS'], [int(s) for s in header['SIZE']], header['TYPE']
        counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
        if any(c != 1 for c in counts):
            raise EvaluationError(f'{path}: fields with COUNT > 1 are not supported')
        dtype = np.dtype([(n, PCD_TYPES[(t, s)]) for n, t, s in zip(fields, types, sizes)])
        n = int(header['POINTS'][0])
        data = np.fromfile(f, dtype=dtype, count=n)
    if len(data) != n:
        raise EvaluationError(f'{path}: {len(data)} of {n} points')
    xyz = np.stack([data['x'], data['y'], data['z']], axis=1).astype(np.float64)
    if 'intensity' in fields:
        return xyz, data['intensity'].astype(np.float64)
    if 'rgb' in fields:
        packed = data['rgb'].view(np.uint32) if data['rgb'].dtype.kind == 'f' else data['rgb'].astype(np.uint32)
        r, g, b = (packed >> 16) & 255, (packed >> 8) & 255, packed & 255
        return xyz, (r.astype(np.float64) + g + b) / 3.0
    return xyz, np.zeros(len(xyz))


def read_las(path):
    las = laspy.read(str(path))
    return np.stack([las.x, las.y, las.z], axis=1).astype(np.float64), np.asarray(las.intensity, dtype=np.float64)


def read_cloud(path):
    if path.suffix.lower() == '.pcd':
        return read_pcd(path)
    if path.suffix.lower() in ('.las', '.laz'):
        return read_las(path)
    raise EvaluationError(f'unsupported point cloud format: {path}')


def write_ply(path, xyz, intensity, comments=()):
    """Binary PLY with float x y z intensity (what cloud_visual_compare and open3d read)."""
    data = np.empty(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4')])
    data['x'], data['y'], data['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    data['intensity'] = intensity
    header = ['ply', 'format binary_little_endian 1.0', *[f'comment {c}' for c in comments],
              f'element vertex {len(data)}', 'property float x', 'property float y', 'property float z',
              'property float intensity', 'end_header']
    tmp = path.with_name(path.name + '.tmp')
    with open(tmp, 'wb') as f:
        f.write(('\n'.join(header) + '\n').encode('ascii'))
        data.tofile(f)
    tmp.replace(path)


def ply_vertex_count(path):
    with open(path, 'rb') as f:
        for _ in range(64):
            words = f.readline().decode('ascii', 'replace').split()
            if words[:2] == ['element', 'vertex']:
                return int(words[2])
            if words[:1] == ['end_header']:
                break
    raise EvaluationError(f'{path}: no vertex count')


# ------------------------------------------------------------------ reference

def ground_truth_positions(datasets, dataset, sequence, calib):
    spec = calib['ground_truth']
    path = datasets / dataset / spec['file'].format(sequence=sequence)
    if spec['format'] == 'tum':
        _, p, _ = read_tum(path)
    elif spec['format'] == 'nc_csv':
        _, p, _ = read_gt_csv(path)
    else:
        raise EvaluationError(f"unknown ground_truth format {spec['format']!r}")
    return p, path


def prepare_reference(args, seq, dataset, calib, folder):
    """The cropped reference as PLY, reused while its source, ground truth and radius are unchanged."""
    source = args.datasets / dataset / calib['ground_truth']['reference_map']
    if not source.is_file():
        raise EvaluationError(f'missing reference map {source}')
    p_gt, gt_path = ground_truth_positions(args.datasets, dataset, seq, calib)
    stat = source.stat()
    key = {'source': str(source.relative_to(args.datasets)), 'source_bytes': stat.st_size,
           'source_mtime_ns': stat.st_mtime_ns, 'ground_truth': str(gt_path.relative_to(args.datasets)),
           'radius_m': args.reference_radius}
    ply, info_path = folder / 'faro.ply', folder / 'reference.json'
    if ply.is_file() and info_path.is_file():
        info = json.loads(info_path.read_text())
        if info.get('key') == key and ply_vertex_count(ply) == info.get('points'):
            log(f"{seq}: reusing the reference {ply.relative_to(args.results)} ({info['points']} points)")
            return ply, info
    if folder.exists():
        shutil.rmtree(folder)
    folder.mkdir(parents=True)
    started = time.time()
    xyz, intensity = read_cloud(source)
    keep = np.ones(len(xyz), dtype=bool)
    removed = []
    if args.reference_radius > 0:
        dist, _ = cKDTree(p_gt).query(xyz, distance_upper_bound=args.reference_radius, workers=-1)
        keep = np.isfinite(dist)
        far = np.flatnonzero(~keep)
        removed = np.round(xyz[far[:20]], 3).tolist()
    write_ply(ply, xyz[keep], intensity[keep],
              comments=(f'LVIO benchmark Step 8 reference: {key["source"]}',
                        f'cropped to {args.reference_radius:g} m (3D) around the ground-truth path'
                        if args.reference_radius > 0 else 'not cropped'))
    info = {'key': key, 'points_in_source': int(len(xyz)), 'points': int(keep.sum()),
            'removed': int((~keep).sum()), 'removed_examples': removed,
            'bbox_min': np.round(xyz[keep].min(axis=0), 3).tolist(),
            'bbox_max': np.round(xyz[keep].max(axis=0), 3).tolist(),
            'intensity': 'the intensity field' if source.suffix.lower() != '.pcd' else 'mean of the PCD rgb (grey)',
            'seconds': round(time.time() - started, 1)}
    info_path.write_text(json.dumps(info, indent=1) + '\n')
    log(f"{seq}: reference {key['source']}: {info['points_in_source']} points, {info['removed']} farther than "
        f"{args.reference_radius:g} m from the ground-truth path removed {removed[:3]} -> "
        f"{ply.relative_to(args.results)} ({info['seconds']} s)")
    return ply, info


# ------------------------------------------------------------------ one run

def validate_metrics(metrics):
    if set(metrics) != set(METRIC_FIELDS):
        raise EvaluationError(f'unexpected metric fields {sorted(metrics)}')
    for key, value in metrics.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            raise EvaluationError(f'{key} is not a finite non-negative number: {value!r}')
    if any(metrics[k] > 1 for k in ('precision', 'recall', 'fscore')):
        raise EvaluationError('precision, recall or F-score outside [0, 1]')


def evaluate_run(args, seq, algo, reference_ply, reference_points, out_dir):
    reg_dir = args.results / seq / 'evaluation' / 'registration' / algo
    reg_json = reg_dir / 'registration.json'
    if not reg_json.is_file():
        return {'status': 'missing', 'reason': 'not registered (Step 7)'}
    registration = json.loads(reg_json.read_text())
    if registration.get('status') != 'ok':
        return {'status': 'missing', 'reason': f"registration {registration.get('status')} (Step 7)"
                                               + (f": {registration['reason']}" if registration.get('reason') else '')}
    laz = reg_dir / 'registered.laz'
    if not laz.is_file():
        return {'status': 'missing', 'reason': 'no registered.laz (Step 7)'}

    xyz, intensity = read_las(laz)
    if len(xyz) == 0:
        raise EvaluationError(f'{laz} has no points')
    registered_ply = out_dir / 'registered.ply'
    write_ply(registered_ply, xyz, intensity, comments=(f'LVIO benchmark Step 8: {seq}/{algo} registered.laz (Step 7)',))

    upstream_json = out_dir / 'upstream_metrics.json'
    command = [args.metrics_python, '-u', '-m', 'pointcloud_metrics', str(reference_ply), str(registered_ply),
               '--threshold', f'{args.threshold:g}', '--timings', '--output', str(upstream_json)]
    if args.voxel_size > 0:
        command += ['--voxel-size', f'{args.voxel_size:g}']
    log_path = out_dir / 'evaluation.log'
    started = time.time()
    with open(log_path, 'w') as f:
        f.write('$ ' + ' '.join(command) + '\n')
        f.flush()
        proc = subprocess.run(command, cwd=args.metrics_dir, stdout=f, stderr=subprocess.STDOUT, text=True,
                              env={**os.environ, 'PYTHONPATH': str(args.metrics_dir)})
    seconds = time.time() - started
    text = log_path.read_text()
    if proc.returncode != 0:
        tail = ' | '.join(l for l in text.splitlines()[-3:] if l.strip())
        raise EvaluationError(f'pointcloud_metrics exited with {proc.returncode}: {tail} (see {log_path})')
    counts = [int(c) for c in re.findall(r'^  Points: (\d+)$', text, re.MULTILINE)]
    if len(counts) != 2:
        raise EvaluationError(f'pointcloud_metrics did not report two point counts (see {log_path})')
    evaluated_reference, evaluated_algorithm = counts
    for name, evaluated, given in (('reference', evaluated_reference, reference_points),
                                   ('map', evaluated_algorithm, len(xyz))):
        if evaluated <= 0 or evaluated > given or (args.voxel_size == 0 and evaluated != given):
            raise EvaluationError(f'pointcloud_metrics evaluated {evaluated} {name} points of {given}')
    upstream = json.loads(upstream_json.read_text())
    if set(upstream) != set(UPSTREAM_METRIC_MAP.values()):
        raise EvaluationError(f'pointcloud_metrics returned unexpected fields {sorted(upstream)}')
    metrics = {key: upstream[source] for key, source in UPSTREAM_METRIC_MAP.items()}
    validate_metrics(metrics)
    return {
        'status': 'ok',
        'inputs': {'registered_laz': str(laz.relative_to(args.results)),
                   'map_kind': (registration.get('inputs') or {}).get('map_kind'),
                   'registration_fit_rmse_m': (registration.get('fit') or {}).get('rmse_m')},
        'algorithm_input_points': int(len(xyz)), 'reference_input_points': int(reference_points),
        'algorithm_points': evaluated_algorithm, 'reference_points': evaluated_reference,
        'voxel_size_m': args.voxel_size, 'threshold_m': args.threshold,
        'metrics': {k: round(float(v), 6) for k, v in metrics.items()},
        'backend': {'name': 'MapsHD point_clouds_evaluation, python -m pointcloud_metrics (as LIO Step 8)',
                    'commit': args.metrics_commit, 'seconds': round(seconds, 1)},
    }


# ------------------------------------------------------------------ summary

SUMMARY_FIELDS = ['sequence', 'algorithm', 'status', 'reason', 'map_kind', 'algorithm_input_points',
                  'reference_input_points', 'algorithm_points', 'reference_points', 'voxel_size_m', 'threshold_m',
                  *METRIC_FIELDS, 'registration_fit_rmse_m']
MAP_KINDS = {
    'accumulated': 'the registered scans it published',
    'native': 'its own map file',
    'reconstructed': 'rebuilt from the common bag\'s scans with its trajectory (Step 4)',
}


def summary_row(seq, algo, doc):
    m = doc.get('metrics') or {}
    inputs = doc.get('inputs') or {}
    return {'sequence': seq, 'algorithm': algo, 'status': doc.get('status'), 'reason': doc.get('reason', ''),
            'map_kind': inputs.get('map_kind', ''),
            **{k: doc.get(k, '') for k in ('algorithm_input_points', 'reference_input_points', 'algorithm_points',
                                           'reference_points', 'voxel_size_m', 'threshold_m')},
            **{k: m.get(k, '') for k in METRIC_FIELDS},
            'registration_fit_rmse_m': inputs.get('registration_fit_rmse_m', '')}


def fmt(value, spec):
    return format(value, spec) if isinstance(value, (int, float)) and not isinstance(value, bool) else '–'


def latex_escape(text):
    return ''.join({'_': r'\_', '%': r'\%', '&': r'\&', '#': r'\#'}.get(c, c) for c in str(text))


def write_summary(results, seqs, algos, has_reference):
    rows = []
    for seq, dataset in seqs:
        for algo, _ in algos:
            path = results / seq / 'evaluation' / 'maps' / algo / 'metrics.json'
            if not has_reference[dataset]:
                doc = {'status': 'n/a', 'reason': f'no reference map for {dataset}'}
            elif path.is_file():
                doc = json.loads(path.read_text())
            else:
                doc = {'status': 'not run', 'reason': 'not evaluated yet (Step 8)'}
            rows.append(summary_row(seq, algo, doc))
    out = results / 'evaluation'
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'map_summary.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
        writer.writeheader()
        writer.writerows(rows)

    settings = sorted({(r['voxel_size_m'], r['threshold_m']) for r in rows if r['status'] == 'ok'})
    settings_text = '; '.join(f'voxel {v:g} m, threshold {t:g} m' for v, t in settings) or '–'
    lines = ['# Map evaluation (Step 8)', '',
             'Each registered map (Step 7, in the ground-truth = FARO frame) against the FARO reference, with the '
             'LIO benchmark\'s metric code (MapsHD `pointcloud_metrics`): both clouds voxel-filtered, then nearest '
             f'neighbours both ways. Settings: {settings_text}.', '',
             '- **Precision**: share of map points closer than the threshold to FARO; **recall**: share of FARO points '
             'closer than the threshold to the map (strict <); **F-score** from both.',
             '- **Chamfer**: mean of the two mean nearest-neighbour distances; **map → FARO** is the accuracy of the '
             'map, **FARO → map** its completeness (it includes FARO areas the run never saw).',
             '- **Hausdorff**: largest nearest-neighbour distance either way; **RMSE**: FARO → map, as LIO.',
             '- The reference is FARO without its points farther than the crop radius from the ground-truth path '
             '(`maps/reference/reference.json`); the maps are not cropped.',
             '- The maps are of different kinds (column "Map"): FAST-LIVO2\'s holds only points seen by the camera, '
             'LVI-SAM\'s only its features, Coco-LIC\'s is rebuilt from the scans (Coco-LIC saves no map), '
             'SE3-LIVOM\'s is its deskewed scans placed by the benchmark\'s runner (SE3-LIVOM saves no map). '
             'Recall and FARO → map depend on that as much as on accuracy.', '']
    for seq, dataset in seqs:
        if not has_reference[dataset]:
            continue
        seq_rows = [r for r in rows if r['sequence'] == seq]
        ok = [r for r in seq_rows if r['status'] == 'ok']
        best = max((r['fscore'] for r in ok), default=None)
        lines += [f'## {seq} ({dataset})', '',
                  '| Algorithm | Map | Points map / FARO | Precision | Recall | F-score | Chamfer [m] '
                  '| map → FARO [m] | FARO → map [m] | Hausdorff [m] | RMSE [m] | Step 7 fit RMSE [m] |',
                  '| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
        for r in seq_rows:
            if r['status'] != 'ok':
                lines.append(f"| {r['algorithm']} ({r['status']}: {r['reason']}) | – | – | – | – | – | – | – | – | – | – | – |")
                continue
            f_score = fmt(r['fscore'], '.3f')
            if r['fscore'] == best:
                f_score = f'**{f_score}**'
            lines.append(f"| {r['algorithm']} | {r['map_kind'] or '–'} | {r['algorithm_points']} / {r['reference_points']} "
                         f"| {fmt(r['precision'], '.3f')} | {fmt(r['recall'], '.3f')} | {f_score} "
                         f"| {fmt(r['chamfer_distance_m'], '.3f')} | {fmt(r['chamfer_algorithm_to_faro_m'], '.3f')} "
                         f"| {fmt(r['chamfer_faro_to_algorithm_m'], '.3f')} | {fmt(r['hausdorff_distance_m'], '.2f')} "
                         f"| {fmt(r['rmse_m'], '.3f')} | {fmt(r['registration_fit_rmse_m'], '.3f')} |")
        lines.append('')
    skipped = sorted({d for _, d in seqs if not has_reference[d]})
    if skipped:
        lines += [f"Not evaluated (no reference map): {', '.join(skipped)} sequences.", '']
    lines.append('Per-run details: `results/<sequence>/evaluation/maps/<id>/metrics.json` (`evaluation.log`: the '
                 'metric tool\'s output). Map kinds: ' + '; '.join(f'{k} = {v}' for k, v in MAP_KINDS.items()) + '.')
    (out / 'map_summary.md').write_text('\n'.join(lines) + '\n')

    tex = ['% Step 8 map evaluation against FARO (LVIO benchmark); one table per sequence with a reference map.',
           '\\documentclass{article}', '\\usepackage[a4paper,landscape,margin=15mm]{geometry}', '\\begin{document}']
    for seq, dataset in seqs:
        if not has_reference[dataset]:
            continue
        tex += ['\\begin{table}[htbp]', '\\centering', '\\small', '\\setlength{\\tabcolsep}{3pt}',
                '\\begin{tabular}{llrrrrrrrr}', '\\hline',
                'Algorithm & Map & Chamfer (m) & CD $A \\to F$ (m) & CD $F \\to A$ (m) & Hausdorff (m) & Precision '
                '& Recall & F-score & RMSE (m) \\\\', '\\hline']
        for r in rows:
            if r['sequence'] != seq:
                continue
            if r['status'] != 'ok':
                tex.append(f"{latex_escape(r['algorithm'])} & {latex_escape(r['status'])} & - & - & - & - & - & - & - & - \\\\")
                continue
            tex.append(' & '.join([latex_escape(r['algorithm']), latex_escape(r['map_kind'] or '-'),
                                   *[fmt(r[k], '.3f') for k in METRIC_FIELDS]]) + ' \\\\')
        tex += ['\\hline', '\\end{tabular}',
                f'\\caption{{{latex_escape(seq)}: maps against the FARO reference ({latex_escape(settings_text)}). '
                '$A$ = algorithm map, $F$ = FARO; CD = Chamfer distance; precision/recall with a strict threshold.}',
                f'\\label{{tab:maps-{latex_escape(seq)}}}', '\\end{table}']
    tex.append('\\end{document}')
    (out / 'map_summary.tex').write_text('\n'.join(tex) + '\n')


# ------------------------------------------------------------------ main

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--results', type=Path, required=True)
    parser.add_argument('--datasets', type=Path, required=True, help='the datasets/ folder')
    parser.add_argument('--calibration-dir', type=Path, required=True,
                        help='folder with <dataset>_calibration.yaml (ground_truth.reference_map)')
    parser.add_argument('--sequences', nargs='+', required=True, help='every sequence as id=DATASET, in order')
    parser.add_argument('--algos', nargs='+', required=True, help='every algorithm as id=DATASET[,DATASET...], in order')
    parser.add_argument('--select-sequences', nargs='*', default=None)
    parser.add_argument('--select-algos', nargs='*', default=None)
    parser.add_argument('--voxel-size', type=float, default=0.05, help='voxel filter of both clouds [m]; 0 = none')
    parser.add_argument('--threshold', type=float, default=0.05, help='precision/recall distance [m]')
    parser.add_argument('--reference-radius', type=float, default=20.0,
                        help='keep the reference points within this distance of the ground-truth path [m]; 0 = all')
    args = parser.parse_args()
    for name in ('voxel_size', 'reference_radius'):
        if not (math.isfinite(getattr(args, name)) and getattr(args, name) >= 0):
            parser.error(f'--{name.replace("_", "-")} must be a non-negative number')
    if not (math.isfinite(args.threshold) and args.threshold > 0):
        parser.error('--threshold must be a positive number')
    args.metrics_python = os.environ.get('METRICS_PYTHON', '')
    args.metrics_dir = Path(os.environ.get('METRICS_DIR', ''))
    if not args.metrics_python or not (args.metrics_dir / 'pointcloud_metrics.py').is_file():
        log('ERROR: the metric tool is not installed (use the lvio-maps image)')
        return 1
    commit_file = Path('/workspace/metrics_commit.txt')
    args.metrics_commit = commit_file.read_text().strip() if commit_file.is_file() else 'unknown'

    seqs = [tuple(a.split('=', 1)) for a in args.sequences]
    algo_rows = [a.split('=', 1) for a in args.algos]
    algos = [(a, None) for a, _ in algo_rows]
    supported = {a: set(ds.split(',')) for a, ds in algo_rows}
    sel_seqs = set(args.select_sequences or [s for s, _ in seqs])
    sel_algos = set(args.select_algos or [a for a, _ in algos])

    calibs, has_reference = {}, {}
    for _, dataset in seqs:
        if dataset not in calibs:
            path = args.calibration_dir / f'{dataset.lower()}_calibration.yaml'
            calibs[dataset] = yaml.safe_load(path.read_text()) if path.is_file() else {}
            has_reference[dataset] = bool((calibs[dataset].get('ground_truth') or {}).get('reference_map'))

    failures = 0
    for seq, dataset in seqs:
        if seq not in sel_seqs:
            continue
        if not has_reference[dataset]:
            log(f'{seq} ({dataset}): n/a, no reference map (ground_truth.reference_map in '
                f'{dataset.lower()}_calibration.yaml)')
            continue
        maps_dir = args.results / seq / 'evaluation' / 'maps'
        try:
            reference_ply, reference_info = prepare_reference(args, seq, dataset, calibs[dataset], maps_dir / 'reference')
        except (EvaluationError, OSError, ValueError, KeyError) as err:
            log(f'{seq}: FAILED to prepare the reference: {err}')
            failures += 1
            continue
        for algo, _ in algos:
            if algo not in sel_algos:
                continue
            out_dir = maps_dir / algo
            if out_dir.exists():
                shutil.rmtree(out_dir)
            out_dir.mkdir(parents=True)
            doc = {'sequence': seq, 'dataset': dataset, 'algorithm': algo,
                   'created': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
                   'reference': {'ply': str(reference_ply.relative_to(args.results)),
                                 'source': reference_info['key']['source'],
                                 'crop_radius_m': reference_info['key']['radius_m'],
                                 'points_removed_by_crop': reference_info['removed']}}
            if dataset not in supported[algo]:
                doc.update(status='n/a', reason=f'not supported on {dataset} (algorithms.conf)')
                log(f'  {algo:11s} n/a: {doc["reason"]}')
            else:
                try:
                    doc.update(evaluate_run(args, seq, algo, reference_ply, reference_info['points'], out_dir))
                    if doc['status'] == 'ok':
                        m = doc['metrics']
                        log(f"  {algo:11s} P {m['precision']:.3f} R {m['recall']:.3f} F {m['fscore']:.3f}, "
                            f"Chamfer {m['chamfer_distance_m']:.3f} m (map->FARO {m['chamfer_algorithm_to_faro_m']:.3f}, "
                            f"FARO->map {m['chamfer_faro_to_algorithm_m']:.3f}), Hausdorff {m['hausdorff_distance_m']:.2f} m, "
                            f"{doc['algorithm_points']}/{doc['reference_points']} points, {doc['backend']['seconds']} s")
                    else:
                        log(f'  {algo:11s} {doc["status"]}: {doc["reason"]}')
                except (EvaluationError, OSError, ValueError, KeyError) as err:
                    doc.update(status='failed', reason=str(err))
                    failures += 1
                    log(f'  {algo:11s} FAILED: {err}')
            (out_dir / 'metrics.json').write_text(json.dumps(doc, indent=1) + '\n')

    write_summary(args.results, seqs, algos, has_reference)
    log(f"summary: {args.results / 'evaluation' / 'map_summary.md'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
