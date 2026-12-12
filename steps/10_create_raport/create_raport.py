#!/usr/bin/env python3
"""Step 10: one Markdown report of every result of Steps 3-9, written to results/RAPORT.md.

The report holds data only. Every value is copied from the files the earlier steps wrote; runs are
listed in algorithms.conf order and sequences in sequences.conf order. Nothing is ranked,
highlighted or scored. Files read:

  Step 3  run_summary.csv (last row per run), <seq>/<id>/logs/{recorded_topics.txt,launch.log}
  Step 4  export_summary.csv (last row per run), <seq>/<id>/export/export.json, logs/export.log
  Step 5  <seq>/evaluation/trajectories/<id>/metrics.json, ground_truth_tum.txt, the two plots
  Step 6  <seq>/evaluation/overlap/<id>.json
  Step 7  <seq>/evaluation/registration/<id>/registration.json
  Step 8  <seq>/evaluation/maps/<id>/metrics.json, maps/reference/reference.json
  Step 9  <seq>/evaluation/visual/{full,mosaic}/*.png, compare.log
  and the source fork and pinned commit from algorithms/<dir>/Dockerfile.

The Markdown is for developers: links to the results files are relative to the report. The images
it shows (Step 5 plots, Step 4 previews, Step 9 renders; the renders load lazily) are what
md_to_pdf.py embeds in the self-contained PDF, where links to files become plain text. The Step 9
mosaics (tens of MB each) are only linked. Standard library only.
"""

import argparse
import csv
import json
import math
import os
import re
import struct
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from urllib.parse import quote

NONE = '–'
ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
# Lines of a failed run's launch.log that are copied into the report.
ERROR_LINE = re.compile(r'error|exception|abort|terminate|segmentation|core dumped|has died|exit code|fatal|what\(\)',
                        re.IGNORECASE)
PARAM_LINE = re.compile(r'^\s*\*\s+/')   # roslaunch's parameter listing (" * /name: value")
TOPIC_LINE = re.compile(r'^\s*(?:topics:\s*)?(\S+)\s+(\d+)\s+msgs?\s*:\s*(\S+)')
VIEW_LINE = re.compile(r'^\s+(\S+)\s+(\d+) x (\d+) px, ([\d.]+) x ([\d.]+) m, ([\d.]+) m/px, '
                       r'mosaic (\d+) x (\d+) px \((.*)\)\s*$')
CLOUD_LINE = re.compile(r'^\[(\d+)/(\d+)\] (\S+): (\S+)\s*$')
COMMIT_ARG = re.compile(r'^\s*ARG\s+(\w*COMMIT\w*)=([0-9a-fA-F]{7,40})\s*$', re.MULTILINE)
GITHUB_URL = re.compile(r'https://github\.com/([\w.-]+)/([\w.-]+?)(?:\.git)?(?=[\s"\'/]|$)')
VIEW_FALLBACK = ['px', 'nx', 'py', 'ny', 'pz', 'nz', 'nx_ny_nz', 'px_ny_nz', 'nx_py_nz', 'px_py_nz',
                 'nx_ny_pz', 'px_ny_pz', 'nx_py_pz', 'px_py_pz']
GALLERY_COLUMNS = 4
GALLERY_WIDTH = 240       # Step 4 previews in the per-sequence gallery [CSS px]
PREVIEW_WIDTH = 360       # the same preview in each run's section [CSS px]
RENDER_COLUMNS = 2        # Step 9 renders per row
RENDER_BACKGROUND = '#c4d4e4'   # behind the Step 9 renders (grayscale + transparency; intensity 0 is white)


def log(msg):
    print(f'[raport] {msg}', flush=True)


# ---------------------------------------------------------------- formatting

def fmt(value, spec='.3f'):
    """value formatted with spec; None for a missing value. Strings are kept as they are."""
    if value is None or value == '':
        return None
    if isinstance(value, bool):
        return str(value).lower()
    if isinstance(value, (int, float)):
        if isinstance(value, float) and not math.isfinite(value):
            return str(value)
        return format(value, spec) if spec else str(value)
    try:
        return format(float(value), spec) if spec else str(value)
    except (TypeError, ValueError):
        return str(value)


def pct(value, digits=2):
    return None if value is None or value == '' else f'{100 * float(value):.{digits}f}'


def size_text(n):
    if n is None:
        return None
    for unit in ('B', 'kB', 'MB', 'GB'):
        if n < 1000:
            return f'{n:.0f} {unit}' if unit == 'B' else f'{n:.1f} {unit}'
        n /= 1000
    return f'{n:.1f} TB'


def vec(values, spec='.3f'):
    return None if values is None else '[' + ', '.join(fmt(v, spec) for v in values) + ']'


def matrix(rows):
    if not rows:
        return None
    return '`[' + '; '.join(' '.join(fmt(v, '.6g') for v in row) for row in rows) + ']`'


def text(value):
    """Free text from a results file, safe inside Markdown."""
    if value is None:
        return None
    return str(value).replace('<', '&lt;').replace('\n', ' ')


def joined(items, sep='; '):
    items = [text(i) for i in (items or []) if i not in (None, '')]
    return sep.join(items) if items else None


def cell(value):
    if value is None or value == '':
        return NONE
    return str(value).replace('\n', ' ').replace('|', '\\|')


def table(headers, rows, align=None):
    align = align or 'l' + 'r' * (len(headers) - 1)
    out = ['| ' + ' | '.join(headers) + ' |',
           '| ' + ' | '.join('---:' if a == 'r' else '---' for a in align) + ' |']
    out += ['| ' + ' | '.join(cell(c) for c in row) + ' |' for row in rows]
    return out + ['']


def kv_table(items):
    """Two-column Item | Value table; items with a None value are left out."""
    rows = [(k, v) for k, v in items if v not in (None, '')]
    return table(['Item', 'Value'], rows, 'll') if rows else []


def get(doc, *keys):
    for key in keys:
        if not isinstance(doc, dict):
            return None
        doc = doc.get(key)
    return doc


def slug(*parts):
    return re.sub(r'[^a-z0-9-]+', '-', '-'.join(parts).lower()).strip('-')


def heading(level, title, anchor=None):
    """A heading with its anchor inside it, so that a page break before the heading keeps both together."""
    return '#' * level + ' ' + (f'<a id="{anchor}"></a>' if anchor else '') + title


# ---------------------------------------------------------------- files

def png_size(path):
    try:
        with open(path, 'rb') as f:
            head = f.read(24)
    except OSError:
        return None
    if head[:8] != b'\x89PNG\r\n\x1a\n' or len(head) < 24:
        return None
    return struct.unpack('>II', head[16:24])


def path_size(path):
    try:
        if path.is_symlink() or path.is_file():
            return path.lstat().st_size
        total = 0
        for root, _dirs, files in os.walk(path):
            for name in files:
                try:
                    total += os.lstat(os.path.join(root, name)).st_size
                except OSError:
                    pass
        return total
    except OSError:
        return None


def read_last_rows(path):
    """{(sequence, algorithm): (last row, number of rows)} of a Step 3/4 summary CSV."""
    rows = {}
    if path.is_file():
        with open(path, newline='') as f:
            for row in csv.DictReader(f):
                key = (row.get('sequence'), row.get('algorithm'))
                rows[key] = (row, rows.get(key, (None, 0))[1] + 1)
    return rows


def read_tum_positions(path):
    stamps, xyz = [], []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) >= 4 and not parts[0].startswith('#'):
                stamps.append(parts[0])
                xyz.append(tuple(float(v) for v in parts[1:4]))
    return stamps, xyz


def git_info(root):
    def git(*args):
        try:
            out = subprocess.run(['git', '-C', str(root), *args], capture_output=True, text=True, timeout=20)
        except (OSError, subprocess.SubprocessError):
            return None
        return out.stdout.strip() if out.returncode == 0 else None
    commit = git('rev-parse', '--short', 'HEAD')
    if not commit:
        return None
    return {'commit': commit, 'branch': git('rev-parse', '--abbrev-ref', 'HEAD'),
            'date': git('log', '-1', '--format=%cI'), 'subject': git('log', '-1', '--format=%s'),
            'dirty': bool(git('status', '--porcelain'))}


def parse_compare_log(path):
    info = {'views': [], 'clouds': [], 'commit': None, 'device': None, 'drivers': None}
    try:
        lines = path.read_text(errors='replace').splitlines()
    except OSError:
        return info
    cloud = None
    for line in lines:
        line = ANSI.sub('', line)
        if line.startswith('OpenCL drivers:'):
            m = re.search(r'cloud_visual_compare\s+([0-9a-fA-F]{7,40})', line)
            info['commit'] = m.group(1) if m else None
            info['drivers'] = line.split(':', 1)[1].split(';')[0].strip()
        elif line.startswith('OpenCL device:'):
            info['device'] = line.split(':', 1)[1].strip()
        elif VIEW_LINE.match(line):
            m = VIEW_LINE.match(line)
            info['views'].append({'view': m.group(1), 'render': f'{m.group(2)} × {m.group(3)}',
                                  'extent': f'{m.group(4)} × {m.group(5)}', 'm_per_px': m.group(6),
                                  'mosaic': f'{m.group(7)} × {m.group(8)}', 'tiles': m.group(9)})
        elif CLOUD_LINE.match(line):
            m = CLOUD_LINE.match(line)
            cloud = {'name': m.group(3), 'ply': m.group(4)}
            info['clouds'].append(cloud)
        elif cloud is not None:
            stripped = line.strip()
            for key, prefix in (('points', 'points:'), ('bounds_min', 'bounds min:'),
                                ('bounds_max', 'bounds max:'), ('intensity', 'intensity range:')):
                if stripped.startswith(prefix):
                    value = stripped[len(prefix):].strip()
                    cloud[key] = value.split(' (')[0] if key == 'points' else value
    return info


def error_lines(path, limit=12):
    """Lines of a log that name an error (ANSI codes stripped), the last `limit` of them."""
    try:
        raw = path.read_text(errors='replace').splitlines()
    except OSError:
        return []
    out = []
    for line in raw:
        line = ANSI.sub('', line).lstrip('=').rstrip()
        if line and ERROR_LINE.search(line) and not PARAM_LINE.match(line) and (not out or out[-1] != line):
            out.append(line[:400])
    return out[-limit:]


def tail_lines(path, limit=8):
    try:
        raw = [ANSI.sub('', line).rstrip() for line in path.read_text(errors='replace').splitlines()]
    except OSError:
        return []
    return [line[:400] for line in raw if line.strip()][-limit:]


# ---------------------------------------------------------------- model

class Algo:
    def __init__(self, spec, root):
        self.id, self.dir, self.distro, datasets = spec.split('=', 3)
        self.datasets = [d for d in datasets.split(',') if d]
        self.path = root / 'algorithms' / self.dir
        self.fork, self.commits = self._source()

    def _source(self):
        try:
            dockerfile = (self.path / 'Dockerfile').read_text(errors='replace')
        except OSError:
            return None, []
        key = re.sub(r'[^a-z0-9]', '', self.dir.lower())
        fork = None
        for m in GITHUB_URL.finditer(dockerfile):
            if key and key in re.sub(r'[^a-z0-9]', '', m.group(2).lower()):
                fork = (f'{m.group(1)}/{m.group(2)}', f'https://github.com/{m.group(1)}/{m.group(2)}')
                break
        return fork, COMMIT_ARG.findall(dockerfile)


class Sequence:
    def __init__(self, spec):
        self.id, self.dataset, self.bag = spec.split('=', 2)


class Run:
    def __init__(self, rep, seq, algo):
        self.seq, self.algo = seq, algo
        self.supported = seq.dataset in algo.datasets
        self.dir = rep.results / seq.id / algo.id
        self.anchor = slug('run', seq.id, algo.id)
        self.run_row, self.run_rows = rep.run_rows.get((seq.id, algo.id), (None, 0))
        self.export_row, self.export_rows = rep.export_rows.get((seq.id, algo.id), (None, 0))
        ev = rep.results / seq.id / 'evaluation'
        self.export_dir = self.dir / 'export'
        self.traj_dir = ev / 'trajectories' / algo.id
        self.overlap_file = ev / 'overlap' / f'{algo.id}.json'
        self.reg_dir = ev / 'registration' / algo.id
        self.map_dir = ev / 'maps' / algo.id
        self.export = rep.json(self.export_dir / 'export.json')
        self.traj = rep.json(self.traj_dir / 'metrics.json')
        self.overlap = rep.json(self.overlap_file)
        self.reg = rep.json(self.reg_dir / 'registration.json')
        self.maps = rep.json(self.map_dir / 'metrics.json')

    def run_status(self):
        if not self.supported:
            return 'n/a'
        if self.run_row:
            return self.run_row.get('status') or NONE
        return 'folder present, not in run_summary.csv' if self.dir.is_dir() else 'not run'

    def export_status(self):
        if not self.supported:
            return 'n/a'
        if self.export is not None:
            return 'ok'
        if self.export_row:
            return self.export_row.get('status') or NONE
        return 'not exported'

    def reason(self):
        """Why the run has no value in a results table (short)."""
        if not self.supported:
            return 'n/a'
        status = self.run_status()
        if status != 'ok':
            return status if status == 'not run' else f'run {status}'
        if self.export is None:
            return 'export failed' if self.export_status() == 'failed' else 'not exported'
        return 'not evaluated'

    @staticmethod
    def step_status(doc):
        if doc is None:
            return 'no output'
        status = doc.get('status') or NONE
        return f'{status} ({doc["reason"]})' if doc.get('reason') else status


# ---------------------------------------------------------------- report

class Report:
    def __init__(self, args):
        self.results = Path(args.results).resolve()
        self.root = Path(args.root).resolve()
        self.output = Path(args.output).resolve() if args.output else self.results / 'RAPORT.md'
        self.unreadable = []
        self.run_rows = read_last_rows(self.results / 'run_summary.csv')
        self.export_rows = read_last_rows(self.results / 'export_summary.csv')
        self.algos = [Algo(spec, self.root) for spec in args.algos]
        self.seqs = [Sequence(spec) for spec in args.sequences]
        self.datasets = list(dict.fromkeys(s.dataset for s in self.seqs))
        self.runs = {(s.id, a.id): Run(self, s, a) for s in self.seqs for a in self.algos}
        self._visual = {}
        self.lines = []

    # ---- helpers
    def json(self, path):
        if not path.is_file():
            return None
        try:
            return json.loads(path.read_text())
        except (OSError, ValueError) as e:
            self.unreadable.append((path, str(e)))
            log(f'cannot read {path}: {e}')
            return None

    def add(self, *lines):
        self.lines.extend(lines)

    def rel(self, path):
        return quote(os.path.relpath(path, self.output.parent).replace(os.sep, '/'))

    def link(self, label, path, size=False):
        """[label](path) if path exists, else None. size=True appends the file size."""
        path = Path(path)
        if not path.exists():
            return None
        out = f'[{label}]({self.rel(path)})'
        return f'{out} ({size_text(path_size(path))})' if size else out

    def links(self, items, sep=' · '):
        found = [self.link(label, path, size) for label, path, size in items]
        found = [f for f in found if f]
        return sep.join(found) if found else None

    def results_name(self):
        """The results folder, relative to the repository when inside it."""
        try:
            return f'{self.results.relative_to(self.root).as_posix()}/'
        except ValueError:
            return f'{self.results.as_posix()}/'

    def visual_views(self, seq):
        """(parsed compare.log, Step 9 views in compare.log order) of a sequence."""
        if seq.id not in self._visual:
            visual = self.results / seq.id / 'evaluation' / 'visual'
            info = parse_compare_log(visual / 'compare.log')
            views = [v['view'] for v in info['views']]
            if not views:   # no log: the views of the mosaics on disk
                found = {p.stem for p in (visual / 'mosaic').glob('*.png')}
                views = [v for v in VIEW_FALLBACK if v in found] + sorted(found - set(VIEW_FALLBACK))
            self._visual[seq.id] = (info, views)
        return self._visual[seq.id]

    def algo_cell(self, run):
        name = f'[{run.algo.id}](#{run.anchor})'
        has_data = run.supported and run.run_status() == 'ok' and run.export is not None
        return name if has_data else f'{name} ({run.reason()})'

    def seq_runs(self, seq):
        return [self.runs[(seq.id, a.id)] for a in self.algos if self.runs[(seq.id, a.id)].supported]

    def gt(self, seq):
        """Ground-truth facts of a sequence: Step 5's ground_truth_tum.txt and metrics.json."""
        info = {}
        for algo in self.algos:
            meta = get(self.runs[(seq.id, algo.id)].traj, 'ground_truth')
            if meta:
                info.update(meta)
                break
        path = self.results / seq.id / 'evaluation' / 'trajectories' / 'ground_truth_tum.txt'
        if path.is_file():
            stamps, xyz = read_tum_positions(path)
            if stamps:
                info['tum'] = path
                info['tum_poses'] = len(stamps)
                info['start'], info['end'] = stamps[0], stamps[-1]
                info['duration_s'] = float(stamps[-1]) - float(stamps[0])
                info['length_m'] = sum(math.dist(a, b) for a, b in zip(xyz, xyz[1:]))
        return info

    # ---- sections
    def header(self):
        now = datetime.now().astimezone().strftime('%Y-%m-%d %H:%M:%S %z')
        self.add('# LVIO benchmark report', '',
                 f'Generated {now} by `steps/10_create_raport/create_raport.py` from `{self.results_name()}`. '
                 'Every value below is copied from the files that Steps 3–9 wrote there; each section names '
                 'its source files. Algorithms are listed in `algorithms.conf` order, sequences in '
                 '`sequences.conf` order.', '')
        g = git_info(self.root)
        if g:
            self.add(f'Repository: commit `{g["commit"]}` ({text(g["subject"])}, {g["date"]}) on branch '
                     f'`{g["branch"]}`; working tree {"with uncommitted changes" if g["dirty"] else "clean"}.', '')
        self.add(f'{len(self.algos)} algorithms, {len(self.datasets)} datasets, {len(self.seqs)} sequences, '
                 f'{sum(r.supported for r in self.runs.values())} supported (sequence, algorithm) pairs.', '')

    def contents(self):
        self.add(heading(2, 'Contents', 'contents'), '',
                 '- [Algorithms](#algorithms)',
                 '- [Datasets and sequences](#datasets-and-sequences)',
                 '- [Settings recorded in the results](#settings)',
                 '- [Run and export status](#status)',
                 '- [Results across sequences](#across)')
        for dataset in self.datasets:
            self.add(f'- [{dataset}](#{slug("dataset", dataset)})')
            for seq in (s for s in self.seqs if s.dataset == dataset):
                runs = ' · '.join(f'[{r.algo.id}](#{r.anchor})' for r in self.seq_runs(seq))
                self.add(f'  - [{seq.id}](#{slug("seq", seq.id)}): {runs}')
        if self.unreadable:
            self.add('- [Files that could not be read](#unreadable)')
        self.add('')

    def algorithms(self):
        self.add(heading(2, 'Algorithms', 'algorithms'), '',
                 'Source: `algorithms.conf`. Fork and commit: the source the algorithm\'s image is built from '
                 '("not pinned": the fork\'s default branch when the image was built).', '')
        rows = []
        for i, a in enumerate(self.algos, 1):
            fork = f'[{a.fork[0]}]({a.fork[1]})' if a.fork else None
            commits = ', '.join(f'`{sha}`' for _name, sha in a.commits) or 'not pinned'
            rows.append((i, a.dir, f'`{a.id}`', a.distro, ', '.join(a.datasets), fork, commits))
        self.add(*table(['#', 'Algorithm', 'Id', 'ROS', 'Datasets', 'Fork', 'Commit'], rows, 'rllllll'))

    def datasets_section(self):
        self.add(heading(2, 'Datasets and sequences', 'datasets-and-sequences'), '',
                 'Source: `sequences.conf`; ground truth from Step 5 (`metrics.json` → `ground_truth`, and '
                 '`ground_truth_tum.txt`: the ground-truth poses at the stamps Step 5 evaluates).', '')
        rows = []
        for seq in self.seqs:
            g = self.gt(seq)
            supported = sum(r.supported for r in self.seq_runs(seq))
            rows.append((f'[{seq.id}](#{slug("seq", seq.id)})', seq.dataset, f'`{seq.bag}`',
                         f'`{g["file"]}`' if g.get('file') else None, fmt(g.get('raw_poses'), 'd'),
                         self.link(str(g['tum_poses']), g['tum']) if g.get('tum') else None,
                         g.get('start'), fmt(g.get('duration_s'), '.3f'), fmt(g.get('length_m'), '.3f'),
                         f'{supported} / {len(self.algos)}'))
        self.add(*table(['Sequence', 'Dataset', 'Original bag', 'Ground truth file', 'GT poses (file)',
                         'GT poses (Step 5)', 'GT start [s]', 'GT duration [s]', 'GT path length [m]',
                         'Algorithms supported'], rows, 'llllrrrrrr'))
        refs = []
        for seq in self.seqs:
            ref_dir = self.results / seq.id / 'evaluation' / 'maps' / 'reference'
            ref = self.json(ref_dir / 'reference.json')
            if ref:
                refs.append((seq.id, f'`{get(ref, "key", "source")}`', fmt(get(ref, 'key', 'radius_m'), '.1f'),
                             fmt(ref.get('points_in_source'), 'd'), fmt(ref.get('points'), 'd'),
                             fmt(ref.get('removed'), 'd'), vec(ref.get('bbox_min')), vec(ref.get('bbox_max')),
                             text(ref.get('intensity'))))
        if refs:
            self.add('Reference maps (Step 8, `evaluation/maps/reference/reference.json`):', '')
            self.add(*table(['Sequence', 'Source', 'Crop radius [m]', 'Points in source', 'Points kept',
                             'Points removed', 'Bounds min [m]', 'Bounds max [m]', 'Intensity'],
                            refs, 'llrrrrlll'))

    def settings(self):
        values = {}

        def note(step, name, value, source):
            if value not in (None, '', []):
                values.setdefault((step, name, source), set()).add(fmt(value, ''))

        for run in self.runs.values():
            note('4', 'Map voxel size [m]', get(run.export, 'map', 'voxel_size_m'), 'export.json')
            t = run.traj
            note('5', 'Max own gap interpolated across [s]', get(t, 'max_gap_s'), 'metrics.json')
            note('5', 'Alignment', get(t, 'alignment', 'method'), 'metrics.json')
            note('5', 'Alignment scale', get(t, 'alignment', 'scale'), 'metrics.json')
            note('5', 'RPE segment length [m]', get(t, 'rpe', 'delta_m'), 'metrics.json')
            note('5', 'RPE pairs from', get(t, 'rpe', 'pairs_from'), 'metrics.json')
            note('5', 'RPE all pairs', get(t, 'rpe', 'all_pairs'), 'metrics.json')
            note('5', 'Time-shift range [s]', vec(get(t, 'time_shift', 'range_s'), '.2f'), 'metrics.json')
            note('5', 'Time-shift step [s]', get(t, 'time_shift', 'step_s'), 'metrics.json')
            note('6', 'Max own gap counted as covered [s]', get(run.overlap, 'max_gap_s'), 'overlap/<id>.json')
            r = run.reg
            note('7', 'Tool', get(r, 'tool', 'name'), 'registration.json')
            note('7', 'HDMapping commit', get(r, 'tool', 'hdmapping_commit'), 'registration.json')
            note('7', 'Bucket size [m]', get(r, 'tool', 'bucket_size_m'), 'registration.json')
            note('7', 'Iterations', get(r, 'tool', 'iterations'), 'registration.json')
            note('7', 'Pairing', get(r, 'fit', 'pairing'), 'registration.json')
            m = run.maps
            note('8', 'Voxel size [m]', get(m, 'voxel_size_m'), 'maps/<id>/metrics.json')
            note('8', 'Threshold [m]', get(m, 'threshold_m'), 'maps/<id>/metrics.json')
            note('8', 'Reference crop radius [m]', get(m, 'reference', 'crop_radius_m'), 'maps/<id>/metrics.json')
            note('8', 'Metric backend', get(m, 'backend', 'name'), 'maps/<id>/metrics.json')
            note('8', 'Metric backend commit', get(m, 'backend', 'commit'), 'maps/<id>/metrics.json')
        for seq in self.seqs:
            info = self.visual_views(seq)[0]
            note('9', 'cloud_visual_compare commit', info['commit'], 'compare.log')
            note('9', 'OpenCL device', info['device'], 'compare.log')
            note('9', 'OpenCL drivers in the image', info['drivers'], 'compare.log')
            if info['views']:
                note('9', 'Render size, longer side [px]',
                     max(max(int(v) for v in view['render'].split(' × ')) for view in info['views']), 'compare.log')
        self.add(heading(2, 'Settings recorded in the results', 'settings'), '',
                 'Every distinct value found in the results files (several values: the runs differ).', '')
        rows = [(f'Step {step}', name, ', '.join(f'`{v}`' for v in sorted(vals)), f'`{source}`')
                for (step, name, source), vals in sorted(values.items(), key=lambda kv: int(kv[0][0]))]
        self.add(*table(['Step', 'Setting', 'Value', 'Source'], rows, 'llll'))

    def matrix_table(self, value_of, spec_note=None):
        headers = ['Algorithm'] + [f'{s.id} ({s.dataset})' for s in self.seqs]
        rows = []
        for a in self.algos:
            row = [f'`{a.id}`']
            for s in self.seqs:
                run = self.runs[(s.id, a.id)]
                value = value_of(run) if run.supported else None
                row.append(value if value is not None else run.reason())
            rows.append(row)
        return table(headers, rows)

    def status(self):
        self.add(heading(2, 'Run and export status', 'status'), '')
        self.add('#### Step 3 runs', '',
                 'Last row per run in `run_summary.csv`: status and wall time [s].', '')
        self.add(*self.matrix_table(
            lambda r: f'{r.run_row["status"]} ({r.run_row["seconds"]} s)' if r.run_row else None))
        self.add('#### Step 4 exports', '', 'Last row per run in `export_summary.csv`: status and time [s].', '')
        self.add(*self.matrix_table(
            lambda r: (f'{r.export_row["status"]} ({r.export_row["seconds"]} s)' if r.export_row else
                       ('ok' if r.export is not None else None))))
        problems = [r for r in self.runs.values()
                    if r.supported and (r.run_status() != 'ok' or r.export_status() not in ('ok', 'n/a'))]
        if problems:
            self.add('#### Runs without an export', '',
                     'The log lines of each are in its run section.', '')
            rows = [(f'[{r.seq.id} / {r.algo.id}](#{r.anchor})', r.run_status(), fmt(get(r.run_row, 'seconds'), ''),
                     r.export_status()) for r in problems]
            self.add(*table(['Run', 'Step 3', 'Step 3 [s]', 'Step 4'], rows, 'llrl'))

    def across(self):
        self.add(heading(2, 'Results across sequences', 'across'), '',
                 'One value per (algorithm, sequence); the cell names the reason when there is none. Sources: '
                 'Step 5 `metrics.json`, Step 6 `overlap/<id>.json`, Step 4 `export.json`.', '')
        tables = [
            ('APE translation RMSE [m] (Step 5)', lambda r: fmt(get(r.traj, 'ape_translation_m', 'rmse'))),
            ('APE translation max [m] (Step 5)', lambda r: fmt(get(r.traj, 'ape_translation_m', 'max'))),
            ('APE rotation RMSE [deg] (Step 5)', lambda r: fmt(get(r.traj, 'ape_rotation_deg', 'rmse'))),
            ('RPE translation mean [%] (Step 5)', lambda r: fmt(get(r.traj, 'rpe', 'translation_pct', 'mean'))),
            ('RPE rotation mean [deg/m] (Step 5)',
             lambda r: fmt(get(r.traj, 'rpe', 'rotation_deg_per_m', 'mean'), '.4f')),
            ('Poses evaluated (Step 5)', lambda r: fmt(get(r.traj, 'poses_evaluated'), 'd')),
            ('Ground-truth coverage [%] (Step 6)', lambda r: pct(get(r.overlap, 'covered_fraction'))),
            ('Time shift with the lowest APE [s] (Step 5)', lambda r: fmt(get(r.traj, 'time_shift', 'best_s'), '+.2f')),
            ('Trajectory length [m] (Step 4, whole trajectory)', lambda r: fmt(get(r.export, 'trajectory', 'length_m'))),
            ('Trajectory start-to-end distance [m] (Step 4)',
             lambda r: fmt(get(r.export, 'trajectory', 'start_to_end_m'))),
            ('Trajectory duration [s] (Step 4)', lambda r: fmt(get(r.export, 'trajectory', 'duration_s'))),
            ('Trajectory rate [Hz] (Step 4)', lambda r: fmt(get(r.export, 'trajectory', 'rate_hz'), '.2f')),
            ('Map points (Step 4)', lambda r: fmt(get(r.export, 'map', 'points_out'), 'd')),
            ('Map kind (Step 4)', lambda r: get(r.export, 'map', 'kind')),
        ]
        for title, value_of in tables:
            self.add(f'#### {title}', '')
            self.add(*self.matrix_table(value_of))

    def sequence(self, seq):
        runs = self.seq_runs(seq)
        ev = self.results / seq.id / 'evaluation'
        unsupported = [a.id for a in self.algos if not self.runs[(seq.id, a.id)].supported]
        g = self.gt(seq)
        self.add(heading(3, seq.id, slug('seq', seq.id)), '')
        facts = [('Dataset', seq.dataset), ('Original bag', f'`{seq.bag}`'),
                 ('Ground truth file', f'`{g["file"]}`' if g.get('file') else None),
                 ('Ground-truth poses (file / Step 5 stamps)',
                  f'{fmt(g.get("raw_poses"), "d") or NONE} / {fmt(g.get("tum_poses"), "d") or NONE}'),
                 ('Ground-truth duration [s] / path length [m]',
                  f'{fmt(g.get("duration_s")) or NONE} / {fmt(g.get("length_m")) or NONE}'),
                 ('Not supported (algorithms.conf)', ', '.join(f'`{a}`' for a in unsupported) or None)]
        self.add(*kv_table(facts))

        self.add(f'#### {seq.id}: status per step', '')
        rows = []
        visual_full = ev / 'visual' / 'full'
        for r in runs:
            renders = len(list(visual_full.glob(f'{r.algo.id}_*.png'))) if visual_full.is_dir() else 0
            rows.append((self.algo_cell(r), r.run_status(), fmt(get(r.run_row, 'seconds'), ''),
                         get(r.run_row, 'finished_at'), r.export_status(), Run.step_status(r.traj),
                         Run.step_status(r.overlap), Run.step_status(r.reg), Run.step_status(r.maps),
                         f'{renders} renders' if renders else 'no output'))
        self.add(*table(['Algorithm', 'Step 3', 'Step 3 [s]', 'Step 3 finished', 'Step 4', 'Step 5', 'Step 6',
                         'Step 7', 'Step 8', 'Step 9'], rows, 'llrlllllll'))

        plots = [(name, ev / 'trajectories' / f'{name}.png') for name in ('trajectories', 'ape_over_time')]
        plots = [(n, p) for n, p in plots if p.is_file()]
        if plots:
            self.add(f'#### {seq.id}: trajectory plots (Step 5)', '')
            for name, path in plots:
                self.add(f'`{name}.png`:', '', f'![{seq.id} {name}]({self.rel(path)})', '')

        previews = [(r, r.export_dir / f'{r.algo.id}_preview.png') for r in runs]
        previews = [(r, p) for r, p in previews if p.is_file()]
        if previews:
            self.add(f'#### {seq.id}: map and trajectory previews (Step 4)', '',
                     'Top (world x, y) and side (world x, z) view of each map with its trajectory, each run in '
                     'its own world frame (`export/<id>_preview.png`).', '')
            self.add('<table class="gallery">')
            for i in range(0, len(previews), GALLERY_COLUMNS):
                self.add('<tr>')
                for r, p in previews[i:i + GALLERY_COLUMNS]:
                    src = self.rel(p)
                    self.add(f'<td align="center"><a href="{src}"><img src="{src}" width="{GALLERY_WIDTH}" '
                             f'alt="{r.algo.id}"></a><br><a href="#{r.anchor}">{r.algo.id}</a></td>')
                self.add('</tr>')
            self.add('</table>', '')

        self.export_tables(seq, runs)
        self.trajectory_tables(seq, runs)
        self.overlap_table(seq, runs)
        if any(r.reg for r in runs):
            self.registration_table(seq, runs)
        if any(r.maps for r in runs):
            self.map_table(seq, runs)
        if (ev / 'visual').is_dir():
            self.visual(seq, ev / 'visual')
        if not any(r.reg or r.maps for r in runs) and not (ev / 'visual').is_dir():
            self.add(f'Steps 7–9: no outputs for {seq.id}.', '')

        self.add(f'#### {seq.id}: runs', '')
        for r in runs:
            self.run_details(r)

    def export_tables(self, seq, runs):
        self.add(f'#### {seq.id}: exported trajectories and maps (Step 4)', '',
                 'From `export/export.json`. Times relative to the common bag of the sequence.', '')
        rows = []
        for r in runs:
            t, m = get(r.export, 'trajectory'), get(r.export, 'map')
            rows.append((self.algo_cell(r), fmt(get(t, 'poses'), 'd'), fmt(get(t, 'coverage', 'starts_after_bag_s')),
                         fmt(get(t, 'coverage', 'ends_before_bag_s')), fmt(get(t, 'duration_s')),
                         fmt(get(t, 'rate_hz'), '.2f'), fmt(get(t, 'length_m')), fmt(get(t, 'start_to_end_m')),
                         get(m, 'kind'), fmt(get(m, 'points_in'), 'd'), fmt(get(m, 'points_out'), 'd'),
                         fmt(get(m, 'voxel_size_m'), '')))
        self.add(*table(['Algorithm', 'Poses', 'Starts after bag start [s]', 'Ends before bag end [s]',
                         'Duration [s]', 'Rate [Hz]', 'Length [m]', 'Start-to-end [m]', 'Map kind',
                         'Map points in', 'Map points out', 'Map voxel [m]'], rows, 'lrrrrrrrlrrr'))
        rows = []
        for r in runs:
            for name, t in (get(r.export, 'extra_trajectories') or {}).items():
                rows.append((self.algo_cell(r), f'`{name}`', text(t.get('source')), fmt(t.get('poses'), 'd'),
                             fmt(t.get('duration_s')), fmt(t.get('rate_hz'), '.2f'), fmt(t.get('length_m')),
                             fmt(t.get('start_to_end_m'))))
        if rows:
            self.add(f'Extra trajectories (exported, not evaluated in Step 5):', '')
            self.add(*table(['Algorithm', 'Name', 'Source', 'Poses', 'Duration [s]', 'Rate [Hz]', 'Length [m]',
                             'Start-to-end [m]'], rows, 'lllrrrrr'))

    def trajectory_tables(self, seq, runs):
        self.add(f'#### {seq.id}: trajectory errors (Step 5)', '',
                 'From `evaluation/trajectories/<id>/metrics.json` (evo): APE after the alignment named in '
                 '[Settings](#settings), RPE over segments of the ground truth.', '')
        stats = ('rmse', 'mean', 'median', 'std', 'min', 'max')
        blocks = [('APE translation [m]', ('ape_translation_m',), '.4f', 'poses_evaluated'),
                  ('APE rotation [deg]', ('ape_rotation_deg',), '.3f', 'poses_evaluated'),
                  ('RPE translation [%]', ('rpe', 'translation_pct'), '.3f', 'pairs'),
                  ('RPE rotation [deg/m]', ('rpe', 'rotation_deg_per_m'), '.4f', 'pairs')]
        for title, keys, spec, count in blocks:
            rows = []
            for r in runs:
                doc = get(r.traj, *keys)
                n = get(r.traj, 'poses_evaluated') if count == 'poses_evaluated' else get(r.traj, 'rpe', 'pairs')
                rows.append([self.algo_cell(r), fmt(n, 'd')] + [fmt(get(doc, s), spec) for s in stats])
            label = 'Poses' if count == 'poses_evaluated' else 'Pairs'
            self.add(f'{title}:', '')
            self.add(*table(['Algorithm', label, 'RMSE', 'Mean', 'Median', 'Std', 'Min', 'Max'], rows))
        rows = []
        for r in runs:
            ts = get(r.traj, 'time_shift')
            rows.append((self.algo_cell(r), fmt(get(ts, 'best_s'), '+.2f'), fmt(get(ts, 'ape_rmse_at_best_m'), '.4f'),
                         fmt(get(ts, 'ape_rmse_at_zero_m'), '.4f'), joined(get(r.traj, 'warnings'))))
        self.add('Time-shift diagnostic (APE translation RMSE over trajectory time shifts; not applied) and '
                 'Step 5 warnings:', '')
        self.add(*table(['Algorithm', 'Shift with the lowest APE [s]', 'APE RMSE at that shift [m]',
                         'APE RMSE at 0 s [m]', 'Warnings (metrics.json)'], rows, 'lrrrl'))

    def overlap_table(self, seq, runs):
        self.add(f'#### {seq.id}: ground-truth coverage (Step 6)', '', 'From `evaluation/overlap/<id>.json`.', '')
        rows = []
        for r in runs:
            o = r.overlap if get(r.overlap, 'status') == 'ok' else None
            rows.append((self.algo_cell(r), pct(get(o, 'covered_fraction')), fmt(get(o, 'gt_poses_covered'), 'd'),
                         fmt(get(o, 'gt_poses'), 'd'), fmt(get(o, 'start_delay_s'), '+.3f'),
                         fmt(get(o, 'end_shortfall_s'), '+.3f'), fmt(get(o, 'longest_gap_s')),
                         fmt(get(o, 'rate_hz'), '.2f'), fmt(get(o, 'poses'), 'd'), pct(get(o, 'duration_ratio'))))
        self.add(*table(['Algorithm', 'Covered [%]', 'GT poses covered', 'GT poses', 'Start delay [s]',
                         'Ends early by [s]', 'Longest gap [s]', 'Rate [Hz]', 'Poses', 'Duration ratio [%]'], rows))

    def registration_table(self, seq, runs):
        self.add(f'#### {seq.id}: map registration to the ground-truth frame (Step 7)', '',
                 'From `evaluation/registration/<id>/registration.json`.', '')
        rows = []
        for r in runs:
            g = r.reg if get(r.reg, 'status') == 'ok' else None
            rows.append((self.algo_cell(r), Run.step_status(r.reg), get(g, 'inputs', 'map_kind'),
                         fmt(get(g, 'session', 'points'), 'd'), fmt(get(g, 'session', 'nodes'), 'd'),
                         fmt(get(g, 'session', 'nodes_left_out_before_ground_truth'), 'd'),
                         fmt(get(g, 'fit', 'correspondences'), 'd'), fmt(get(g, 'fit', 'mean_residual_m'), '.4f'),
                         fmt(get(g, 'fit', 'rmse_m'), '.4f'), fmt(get(g, 'fit', 'max_residual_m'), '.4f'),
                         fmt(get(g, 'fit', 'pairing_stamp_gap_ms', 'median'), '.3f'),
                         fmt(get(g, 'fit', 'pairing_stamp_gap_ms', 'max'), '.3f'),
                         fmt(get(g, 'registered', 'points'), 'd'), fmt(get(g, 'vs_step5_alignment', 'rotation_deg'), '.4f'),
                         fmt(get(g, 'vs_step5_alignment', 'map_shift_mean_m'), '.4f'),
                         fmt(get(g, 'vs_step5_alignment', 'map_shift_max_m'), '.4f')))
        self.add(*table(['Algorithm', 'Status', 'Map kind', 'Session points', 'Nodes', 'Nodes before GT (left out)',
                         'Correspondences', 'Fit mean [m]', 'Fit RMSE [m]', 'Fit max [m]', 'Pairing gap median [ms]',
                         'Pairing gap max [ms]', 'Registered points', 'vs Step 5 rotation [deg]',
                         'vs Step 5 shift mean [m]', 'vs Step 5 shift max [m]'], rows, 'lll' + 'r' * 13))

    def map_table(self, seq, runs):
        self.add(f'#### {seq.id}: maps against the reference map (Step 8)', '',
                 'From `evaluation/maps/<id>/metrics.json`. "ref" = the reference map of the sequence.', '')
        rows = []
        for r in runs:
            m = r.maps if get(r.maps, 'status') == 'ok' else None
            x = get(m, 'metrics')
            rows.append((self.algo_cell(r), Run.step_status(r.maps), get(m, 'inputs', 'map_kind'),
                         fmt(get(m, 'algorithm_input_points'), 'd'), fmt(get(m, 'algorithm_points'), 'd'),
                         fmt(get(m, 'reference_points'), 'd'), fmt(get(x, 'precision'), '.4f'),
                         fmt(get(x, 'recall'), '.4f'), fmt(get(x, 'fscore'), '.4f'),
                         fmt(get(x, 'chamfer_distance_m'), '.4f'), fmt(get(x, 'chamfer_algorithm_to_faro_m'), '.4f'),
                         fmt(get(x, 'chamfer_faro_to_algorithm_m'), '.4f'), fmt(get(x, 'hausdorff_distance_m'), '.3f'),
                         fmt(get(x, 'rmse_m'), '.4f'), fmt(get(m, 'inputs', 'registration_fit_rmse_m'), '.4f')))
        self.add(*table(['Algorithm', 'Status', 'Map kind', 'Map points (registered)', 'Map points (after voxel)',
                         'Ref points (after voxel)', 'Precision', 'Recall', 'F-score', 'Chamfer [m]',
                         'Chamfer map → ref [m]', 'Chamfer ref → map [m]', 'Hausdorff [m]', 'RMSE [m]',
                         'Step 7 fit RMSE [m]'], rows, 'lll' + 'r' * 12))

    def visual(self, seq, visual):
        info, views = self.visual_views(seq)
        full, mosaic = visual / 'full', visual / 'mosaic'
        self.add(heading(4, f'{seq.id}: visual comparison (Step 9)', slug('vis', seq.id)), '',
                 'Renders of the reference map and every registered map (Step 7, ground-truth frame) from the same '
                 'orthographic views (`evaluation/visual/`), one section per view below. The renders are grayscale '
                 f'with transparency; they are shown on blue-grey (`{RENDER_BACKGROUND}`, the pixels without points), '
                 'so that points drawn white (intensity 0) stay visible.', '')
        self.add(*kv_table([('Renderer', f'cloud_visual_compare `{info["commit"]}`' if info['commit'] else None),
                            ('OpenCL device', text(info['device'])),
                            ('Log', self.link('compare.log', visual / 'compare.log'))]))
        by_view = {v['view']: v for v in info['views']}
        rows = []
        for view in views:
            v = by_view.get(view, {})
            path = mosaic / f'{view}.png'
            dims = png_size(path)
            rows.append((f'`{view}`', v.get('render'), v.get('extent'), v.get('m_per_px'), v.get('tiles'),
                         f'{dims[0]} × {dims[1]}' if dims else v.get('mosaic'),
                         self.link(f'{view}.png', path, True) or f'no file `mosaic/{view}.png`'))
        self.add('Views (from `compare.log`) and the mosaic files (reference and maps side by side, one per '
                 'view; not part of this report):', '')
        self.add(*table(['View', 'Render [px]', 'Extent [m]', 'm/px', 'Mosaic tiles', 'Mosaic [px]', 'Mosaic file'],
                        rows, 'lllrlll'))
        if info['clouds']:
            rows = [(f'`{c["name"]}`', c.get('points'), c.get('bounds_min'), c.get('bounds_max'), c.get('intensity'))
                    for c in info['clouds']]
            self.add('Clouds rendered (`compare.log`):', '')
            self.add(*table(['Cloud', 'Points', 'Bounds min [m]', 'Bounds max [m]', 'Intensity range'], rows, 'lrlll'))
        names = ['reference'] + [r.algo.id for r in self.seq_runs(seq)]
        for view in views:
            renders = [(name, full / f'{name}_{view}.png') for name in names]
            renders = [(name, path) for name, path in renders if path.is_file()]
            if not renders:
                continue
            v = by_view.get(view, {})
            facts = ', '.join(f for f in (f'{v["extent"]} m' if v.get('extent') else None,
                                          f'{v["m_per_px"]} m/px in `full/`' if v.get('m_per_px') else None) if f)
            self.add(heading(5, f'{seq.id}: view `{view}`', slug('vis', seq.id, view)), '',
                     f'`full/<cloud>_{view}.png`' + (f', {facts}' if facts else '') + '. Missing: '
                     + (', '.join(f'`{n}`' for n in names if n not in dict(renders)) or 'none') + '.', '')
            self.add('<table class="renders">')
            for i in range(0, len(renders), RENDER_COLUMNS):
                self.add('<tr>')
                for name, path in renders[i:i + RENDER_COLUMNS]:
                    src = self.rel(path)
                    self.add(f'<td><code>{name}</code><br><a href="{src}"><img src="{src}" alt="{name} {view}" '
                             f'loading="lazy" style="width: 100%; background: {RENDER_BACKGROUND}"></a></td>')
                self.add('</tr>')
            self.add('</table>', '')

    def run_details(self, r):
        a, seq = r.algo, r.seq
        self.add(heading(5, f'{seq.id} / {a.id}', r.anchor), '')
        logs = r.dir / 'logs'
        self.add(*kv_table([
            ('Algorithm', f'{a.dir} (`{a.id}`), ROS {a.distro}'),
            ('Step 3 run', f'{r.run_status()}' + (f', {r.run_row["seconds"]} s, finished {r.run_row["finished_at"]}'
                                                  if r.run_row else '')),
            ('Rows in run_summary.csv', str(r.run_rows) if r.run_rows else None),
            ('Step 4 export', r.export_status() + (f', {r.export_row["seconds"]} s, finished '
                                                   f'{r.export_row["finished_at"]}' if r.export_row else '')),
        ]))
        preview = r.export_dir / f'{a.id}_preview.png'
        if r.export is not None and preview.is_file():
            src = self.rel(preview)
            self.add(f'Map and trajectory preview (`export/{preview.name}`):', '',
                     f'<a href="{src}"><img class="run-preview" src="{src}" alt="{seq.id} {a.id} preview" '
                     f'width="{PREVIEW_WIDTH}"></a>', '')

        topics = []
        try:
            for line in (logs / 'recorded_topics.txt').read_text(errors='replace').splitlines():
                m = TOPIC_LINE.match(line)
                if m:
                    topics.append((f'`{m.group(1)}`', m.group(2), f'`{m.group(3)}`'))
        except OSError:
            pass
        if topics:
            self.add('Recorded topics (`logs/recorded_topics.txt`):', '')
            self.add(*table(['Topic', 'Messages', 'Type'], topics, 'lrl'))

        if r.run_status() not in ('ok', 'not run'):
            lines = error_lines(logs / 'launch.log')
            if lines:
                self.add('Lines of `logs/launch.log` that name an error:', '', '```text', *lines, '```', '')
        if r.run_status() == 'ok' and r.export is None and (logs / 'export.log').is_file():
            self.add('Last lines of `logs/export.log`:', '', '```text', *tail_lines(logs / 'export.log'), '```', '')

        if r.export is not None:
            self.run_export(r)
        if r.traj is not None:
            self.run_trajectory(r)
        if get(r.overlap, 'status') == 'ok':
            o = r.overlap
            self.add(f'**Step 6 coverage** ({self.link(r.overlap_file.name, r.overlap_file)}):', '')
            self.add(*table(['Covered [%]', 'GT poses covered / GT poses', 'Start delay [s]', 'Ends early by [s]',
                             'Longest gap [s]', 'Rate [Hz]', 'Poses', 'Duration ratio [%]', 'Max gap [s]'],
                            [(pct(o.get('covered_fraction')), f'{o.get("gt_poses_covered")} / {o.get("gt_poses")}',
                              fmt(o.get('start_delay_s'), '+.3f'), fmt(o.get('end_shortfall_s'), '+.3f'),
                              fmt(o.get('longest_gap_s')), fmt(o.get('rate_hz'), '.2f'), fmt(o.get('poses'), 'd'),
                              pct(o.get('duration_ratio')), fmt(o.get('max_gap_s'), ''))], 'r' * 9))
        if r.reg is not None and r.reg.get('status') != 'n/a':
            self.run_registration(r)
        if r.maps is not None and r.maps.get('status') != 'n/a':
            self.run_maps(r)
        full = self.results / seq.id / 'evaluation' / 'visual' / 'full'
        views = [v for v in self.visual_views(seq)[1] if (full / f'{a.id}_{v}.png').is_file()]
        if views:
            self.add(f'**Step 9 renders**: ' + ' · '.join(f'[`{v}`](#{slug("vis", seq.id, v)})' for v in views)
                     + f' (in [{seq.id}: visual comparison](#{slug("vis", seq.id)}))', '')

    def run_export(self, r):
        e, d = r.export, r.export_dir
        files = e.get('files') or {}
        t, m = e.get('trajectory') or {}, e.get('map') or {}
        cov = t.get('coverage') or {}
        self.add(f'**Step 4 export** ({self.link("export.json", d / "export.json")}):', '')
        self.add(*kv_table([
            ('Trajectory file', self.link(files.get('trajectory', ''), d / files['trajectory'], True)
             if files.get('trajectory') else None),
            ('Trajectory source', text(t.get('source'))),
            ('World frame', text(get(e, 'frames', 'world'))),
            ('Body frame', text(get(e, 'frames', 'body'))),
            ('Poses', fmt(t.get('poses'), 'd')),
            ('First / last stamp [s]', f'{t.get("start")} / {t.get("end")}' if t.get('start') else None),
            ('Common bag first / last stamp [s]', f'{cov.get("bag_start")} / {cov.get("bag_end")}'
             if cov.get('bag_start') else None),
            ('Starts after bag start / ends before bag end [s]',
             f'{fmt(cov.get("starts_after_bag_s"))} / {fmt(cov.get("ends_before_bag_s"))}' if cov else None),
            ('Duration [s]', fmt(t.get('duration_s'))),
            ('Rate [Hz]', fmt(t.get('rate_hz'), '.2f')),
            ('Length [m]', fmt(t.get('length_m'))),
            ('Start-to-end distance [m]', fmt(t.get('start_to_end_m'))),
            ('Trajectory notes', joined(t.get('notes'))),
            ('Map file', self.link(files.get('map', ''), d / files['map'], True) if files.get('map') else None),
            ('Map kind', m.get('kind')),
            ('Map description', text(m.get('description'))),
            ('Map source', text(m.get('source'))),
            ('Map attribute', text(m.get('attribute')) or 'none'),
            ('Map voxel size [m]', fmt(m.get('voxel_size_m'), '')),
            ('Map points in / out', f'{m.get("points_in")} / {m.get("points_out")}' if m else None),
            ('Map bounds min / max [m]', f'{vec(m.get("bbox_min"))} / {vec(m.get("bbox_max"))}'
             if m.get('bbox_min') else None),
            ('Map notes', joined(m.get('notes'))),
            ('Warnings', joined(e.get('warnings'))),
        ]))
        extras = e.get('extra_trajectories') or {}
        if extras:
            rows = []
            for name, x in extras.items():
                fname = files.get(f'trajectory_{name}')
                rows.append((f'`{name}`', self.link(fname, d / fname) if fname else None, text(x.get('source')),
                             fmt(x.get('poses'), 'd'), x.get('start'), x.get('end'), fmt(x.get('duration_s')),
                             fmt(x.get('rate_hz'), '.2f'), fmt(x.get('length_m')), fmt(x.get('start_to_end_m')),
                             joined(x.get('notes'))))
            self.add('Extra trajectories:', '')
            self.add(*table(['Name', 'File', 'Source', 'Poses', 'First stamp [s]', 'Last stamp [s]', 'Duration [s]',
                             'Rate [Hz]', 'Length [m]', 'Start-to-end [m]', 'Notes'], rows, 'lllrllrrrrl'))

    def run_trajectory(self, r):
        t, d = r.traj, r.traj_dir
        a = r.algo.id
        files = self.links([('metrics.json', d / 'metrics.json', False),
                            (f'{a}_base_tum.txt', d / f'{a}_base_tum.txt', False),
                            (f'{a}_aligned_tum.txt', d / f'{a}_aligned_tum.txt', False),
                            ('time_shift.csv', d / 'time_shift.csv', False)])
        self.add(f'**Step 5 trajectory evaluation** ({files}):', '')
        if t.get('status') != 'ok':
            self.add(*kv_table([('Status', Run.step_status(t))]))
            return
        al = t.get('alignment') or {}
        self.add(*kv_table([
            ('Status', 'ok'),
            ('Evaluated trajectory', f'`{get(t, "inputs", "trajectory")}`' if get(t, 'inputs', 'trajectory') else None),
            ('Ground truth', f'`{get(t, "ground_truth", "file")}`, {get(t, "ground_truth", "poses")} poses at the '
                             f'evaluated stamps ({get(t, "ground_truth", "raw_poses")} in the file), calibration '
                             f'`{get(t, "ground_truth", "calibration")}`' if get(t, 'ground_truth', 'file') else None),
            ('Frames (world / body)', f'{text(get(t, "frames", "world"))} / {text(get(t, "frames", "body"))}'
             if t.get('frames') else None),
            ('T_body_lidar', matrix(t.get('T_body_lidar'))),
            ('T_lidar_base', matrix(t.get('T_lidar_base'))),
            ('Poses evaluated', fmt(t.get('poses_evaluated'), 'd')),
            ('Alignment', f'{al.get("method")}, scale {fmt(al.get("scale"), "")}' if al else None),
            ('Alignment rotation', matrix(al.get('rotation'))),
            ('Alignment translation [m]', vec(al.get('translation'), '.6f')),
            ('Alignment meaning', f'`{al.get("meaning")}`' if al.get('meaning') else None),
            ('RPE', f'{fmt(get(t, "rpe", "delta_m"), "")} m segments, {get(t, "rpe", "pairs")} pairs from the '
                    f'{get(t, "rpe", "pairs_from")}' if t.get('rpe') else None),
            ('Time shift with the lowest APE [s]', fmt(get(t, 'time_shift', 'best_s'), '+.2f')),
            ('APE RMSE at that shift / at 0 s [m]',
             f'{fmt(get(t, "time_shift", "ape_rmse_at_best_m"), ".5f")} / '
             f'{fmt(get(t, "time_shift", "ape_rmse_at_zero_m"), ".5f")}' if t.get('time_shift') else None),
            ('Warnings', joined(t.get('warnings'))),
        ]))
        rows = []
        for label, keys, spec in (('APE translation [m]', ('ape_translation_m',), '.6f'),
                                  ('APE rotation [deg]', ('ape_rotation_deg',), '.6f'),
                                  ('RPE translation [%]', ('rpe', 'translation_pct'), '.4f'),
                                  ('RPE rotation [deg/m]', ('rpe', 'rotation_deg_per_m'), '.6f')):
            doc = get(t, *keys)
            if doc:
                rows.append([label] + [fmt(doc.get(s), spec) for s in ('rmse', 'mean', 'median', 'std', 'min', 'max',
                                                                       'sse')])
        if rows:
            self.add(*table(['Metric', 'RMSE', 'Mean', 'Median', 'Std', 'Min', 'Max', 'SSE'], rows))

    def run_registration(self, r):
        g, d = r.reg, r.reg_dir
        files = self.links([('registration.json', d / 'registration.json', False),
                            ('registration.log', d / 'registration.log', False),
                            ('registered.laz', d / 'registered.laz', True)])
        self.add(f'**Step 7 registration** ({files}):', '')
        s, f, v = g.get('session') or {}, g.get('fit') or {}, g.get('vs_step5_alignment') or {}
        tr = get(g, 'transform', 'matrix')
        self.add(*kv_table([
            ('Status', Run.step_status(g)),
            ('Map kind / description', f'{get(g, "inputs", "map_kind")} / {text(get(g, "inputs", "map_description"))}'
             if get(g, 'inputs', 'map_kind') else None),
            ('Session points / chunks / intensity', f'{s.get("points")} / {s.get("chunks")} / {text(s.get("intensity"))}'
             if s else None),
            ('Session trajectory frame', text(s.get('trajectory_frame'))),
            ('Nodes used / in export / left out before / after GT',
             f'{s.get("nodes")} / {s.get("nodes_in_export")} / {s.get("nodes_left_out_before_ground_truth")} / '
             f'{s.get("nodes_left_out_after_ground_truth")}' if s else None),
            ('First / last node [s]', f'{s.get("first_node")} / {s.get("last_node")}' if s.get('first_node') else None),
            ('Target session / nodes', f'`{get(g, "target", "session")}` / {get(g, "target", "nodes")}'
             if get(g, 'target', 'session') else None),
            ('Correspondences', fmt(f.get('correspondences'), 'd')),
            ('Fit mean / RMSE / max residual [m]',
             f'{fmt(f.get("mean_residual_m"), ".6f")} / {fmt(f.get("rmse_m"), ".6f")} / '
             f'{fmt(f.get("max_residual_m"), ".6f")}' if f else None),
            ('Residual in the tool log [m]', fmt(f.get('logged_residual_m'), '.6f')),
            ('Pairing stamp gap median / max [ms]', f'{get(f, "pairing_stamp_gap_ms", "median")} / '
                                                    f'{get(f, "pairing_stamp_gap_ms", "max")}'
             if f.get('pairing_stamp_gap_ms') else None),
            ('Transform', matrix(tr)),
            ('Transform meaning', f'`{get(g, "transform", "meaning")}`' if get(g, 'transform', 'meaning') else None),
            ('Registered points', fmt(get(g, 'registered', 'points'), 'd')),
            ('vs Step 5: rotation [deg] / map shift mean / max [m] / Step 5 APE RMSE [m]',
             f'{v.get("rotation_deg")} / {v.get("map_shift_mean_m")} / {v.get("map_shift_max_m")} / '
             f'{v.get("step5_ape_rmse_m")}' if v else None),
            ('Warnings', joined(g.get('warnings'))),
        ]))

    def run_maps(self, r):
        m, d = r.maps, r.map_dir
        files = self.links([('metrics.json', d / 'metrics.json', False),
                            ('upstream_metrics.json', d / 'upstream_metrics.json', False),
                            ('evaluation.log', d / 'evaluation.log', False),
                            ('registered.ply', d / 'registered.ply', True)])
        self.add(f'**Step 8 map evaluation** ({files}):', '')
        x = m.get('metrics') or {}
        self.add(*kv_table([
            ('Status', Run.step_status(m)),
            ('Reference', f'`{get(m, "reference", "source")}`, crop radius {get(m, "reference", "crop_radius_m")} m, '
                          f'{get(m, "reference", "points_removed_by_crop")} point(s) removed by the crop'
             if get(m, 'reference', 'source') else None),
            ('Map kind', get(m, 'inputs', 'map_kind')),
            ('Points in: map / reference', f'{m.get("algorithm_input_points")} / {m.get("reference_input_points")}'
             if m.get('algorithm_input_points') is not None else None),
            ('Points after voxel filter: map / reference', f'{m.get("algorithm_points")} / {m.get("reference_points")}'
             if m.get('algorithm_points') is not None else None),
            ('Voxel size / threshold [m]', f'{m.get("voxel_size_m")} / {m.get("threshold_m")}'
             if m.get('voxel_size_m') is not None else None),
            ('Precision / recall / F-score', f'{fmt(x.get("precision"), ".6f")} / {fmt(x.get("recall"), ".6f")} / '
                                             f'{fmt(x.get("fscore"), ".6f")}' if x else None),
            ('Chamfer / map → ref / ref → map [m]',
             f'{fmt(x.get("chamfer_distance_m"), ".6f")} / {fmt(x.get("chamfer_algorithm_to_faro_m"), ".6f")} / '
             f'{fmt(x.get("chamfer_faro_to_algorithm_m"), ".6f")}' if x else None),
            ('Hausdorff [m]', fmt(x.get('hausdorff_distance_m'), '.6f')),
            ('RMSE [m]', fmt(x.get('rmse_m'), '.6f')),
            ('Step 7 fit RMSE [m]', fmt(get(m, 'inputs', 'registration_fit_rmse_m'), '.6f')),
            ('Metric backend', f'{text(get(m, "backend", "name"))}, commit `{get(m, "backend", "commit")}`, '
                               f'{get(m, "backend", "seconds")} s' if m.get('backend') else None),
        ]))

    def unreadable_files(self):
        if self.unreadable:
            self.add(heading(2, 'Files that could not be read', 'unreadable'), '')
            self.add(*table(['File', 'Error'], [(f'`{self.rel(p)}`', text(e)) for p, e in self.unreadable], 'll'))

    def build(self):
        self.header()
        self.contents()
        self.algorithms()
        self.datasets_section()
        self.settings()
        self.status()
        self.across()
        for dataset in self.datasets:
            self.add(heading(2, dataset, slug('dataset', dataset)), '')
            for seq in (s for s in self.seqs if s.dataset == dataset):
                log(f'{seq.id} ({dataset})')
                self.sequence(seq)
        self.unreadable_files()
        return '\n'.join(self.lines).rstrip() + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--results', required=True, help='results folder of Steps 3-9')
    ap.add_argument('--root', required=True, help='repository root (algorithms/<dir>/)')
    ap.add_argument('--sequences', nargs='+', required=True, metavar='ID=DATASET=BAG',
                    help='every sequences.conf row, in order')
    ap.add_argument('--algos', nargs='+', required=True, metavar='ID=DIR=DISTRO=DATASETS',
                    help='every algorithms.conf row, in order')
    ap.add_argument('--output', help='report file (default: <results>/RAPORT.md)')
    args = ap.parse_args()

    rep = Report(args)
    if not rep.results.is_dir():
        log(f'ERROR: no results folder {rep.results}')
        return 1
    content = rep.build()
    rep.output.parent.mkdir(parents=True, exist_ok=True)
    partial = rep.output.with_name(rep.output.name + '.partial')
    partial.write_text(content)
    os.replace(partial, rep.output)
    log(f'wrote {rep.output} ({len(content.splitlines())} lines, {size_text(len(content.encode()))})')
    if rep.unreadable:
        log(f'ERROR: {len(rep.unreadable)} file(s) could not be read (listed at the end of the report)')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
