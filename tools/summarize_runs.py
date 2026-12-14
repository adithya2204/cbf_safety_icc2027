#!/usr/bin/env python3
"""Combine analysed runs into one table: median [min - max] (n runs) per metric.

    python3 icc2027/tools/summarize_runs.py icc2027/results/e1/run* -o icc2027/results/e1

Reads RUN/analysis/results.json (from analyze_run.py) and writes OUT/summary_table.md,
summary_table.csv and summary_table.tex (a booktabs tabular for the slides). All runs are
reported; none is dropped. A metric missing in some runs shows its own n.
"""

import argparse
import csv
import json
import os

import numpy as np


def _get(d, *path):
    for p in path:
        if d is None:
            return None
        d = d.get(p) if isinstance(d, dict) else None
    return d


def _role_topic(res, role, field):
    for b in (res.get('bandwidth') or {}).values():
        if b['role'] == role:
            return b.get(field)
    return None


def _eq(res, resolution, field):
    for e in _get(res, 'storage', 'equivalent_grids') or []:
        if abs(e['resolution'] - resolution) < 1e-9:
            return e[field]
    return None


def metrics(res):
    """{metric name: (value, unit)} for one run."""
    m = {
        'tracer map, JSON': (_get(res, 'storage', 'tracer', 'bytes_json'), 'kB'),
        'tracer map, gzip': (_get(res, 'storage', 'tracer', 'bytes_gzip'), 'kB'),
        'tracer primitives + outline': (_get(res, 'storage', 'tracer', 'core', 'bytes'), 'kB'),
        'tracer primitives + outline, gzip': (_get(res, 'storage', 'tracer', 'core',
                                                   'bytes_gzip'), 'kB'),
        'tracer map points K': (_get(res, 'storage', 'tracer', 'points_total'), ''),
        'tracer objects': (_get(res, 'storage', 'tracer', 'objects'), ''),
        'grid over same box, 0.01 m': (_eq(res, 0.01, 'bytes'), 'kB'),
        'reduction vs 0.01 m box grid': (_eq(res, 0.01, 'reduction_percent'), '%'),
        'reduction vs 0.05 m box grid': (_eq(res, 0.05, 'reduction_percent'), '%'),
        'SLAM grid (1 B/cell)': (_get(res, 'storage', 'slam', 'grid', 'cells_bytes'), 'kB'),
        'SLAM grid, gzip': (_get(res, 'storage', 'slam', 'grid', 'cells_gzip_bytes'), 'kB'),
        'SLAM saved state': (_get(res, 'storage', 'slam', 'state_bytes_total'), 'kB'),
        'SLAM map traffic, total': (_role_topic(res, 'slam', 'bytes_total'), 'kB'),
        'SLAM map traffic, rate': (_role_topic(res, 'slam', 'bytes_per_s'), 'kB/s'),
        'tracer map traffic, total': (_role_topic(res, 'tracer', 'bytes_total'), 'kB'),
        'odometry drift seen by SLAM': (_get(res, 'odometry_drift_seen_by_slam', 'cm'), 'cm'),
    }
    for k, c in (res.get('compute') or {}).items():
        m[f"CPU mean, {c['label']} ({c.get('host') or k.split(':')[0]})"] = \
            (_get(c, 'cpu_percent', 'mean'), '% core')
    for name, b in (res.get('barrier') or {}).items():
        if isinstance(b, dict):
            m[f'D_min, {name} point'] = (100 * b['D_min_m'], 'cm')
            m[f'scans with h < 0, {name}'] = (b['scans_h_negative'], '')
    for r in res.get('accuracy') or []:
        for who in ('tracer', 'slam'):
            e = r.get(who)
            m[f"{r['name']} centre error, {who}"] = (e['centre_error_cm'] if e else None, 'cm')
    return m


def fmt(v, unit):
    if unit in ('kB', 'kB/s'):
        return f'{v / 1024:.1f}'
    if unit == '':
        return f'{v:.0f}'
    return f'{v:.1f}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('runs', nargs='+')
    ap.add_argument('-o', '--out', required=True)
    a = ap.parse_args()
    per_run, order, units = [], [], {}
    for r in a.runs:
        p = os.path.join(r, 'analysis', 'results.json')
        if not os.path.exists(p):
            print(f'skip {r}: no analysis/results.json (run analyze_run.py first)')
            continue
        with open(p) as f:
            res = json.load(f)
        mm = metrics(res)
        per_run.append((os.path.basename(os.path.normpath(r)), mm))
        for k, (v, u) in mm.items():
            if k not in order:
                order.append(k)
            units[k] = u
    rows = []
    for k in order:
        vals = [mm[k][0] for _, mm in per_run if k in mm and mm[k][0] is not None]
        if not vals:
            continue
        u = units[k]
        med = float(np.median(vals))
        rows.append({'metric': k, 'unit': u, 'n': len(vals), 'median': fmt(med, u),
                     'min': fmt(min(vals), u), 'max': fmt(max(vals), u),
                     'runs': ' '.join(fmt(v, u) for v in vals)})
    os.makedirs(a.out, exist_ok=True)
    names = ', '.join(n for n, _ in per_run)
    md = [f'Runs: {names}', '', '| metric | unit | median | min - max | n | per run |',
          '|---|---|---|---|---|---|']
    md += [f"| {r['metric']} | {r['unit']} | {r['median']} | {r['min']} - {r['max']} | "
           f"{r['n']} | {r['runs']} |" for r in rows]
    with open(os.path.join(a.out, 'summary_table.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')
    with open(os.path.join(a.out, 'summary_table.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ['metric'])
        w.writeheader()
        w.writerows(rows)
    tex = ['\\begin{tabular}{lrrr}', '\\toprule',
           'Metric & Median & Range & $n$ \\\\', '\\midrule']
    for r in rows:
        name = r['metric'].replace('%', '\\%')
        if r['unit']:
            name += ' (' + r['unit'].replace('%', '\\%') + ')'
        tex.append(f"{name} & {r['median']} & {r['min']}--{r['max']} & {r['n']} \\\\")
    tex += ['\\bottomrule', '\\end{tabular}']
    with open(os.path.join(a.out, 'summary_table.tex'), 'w') as f:
        f.write('\n'.join(tex) + '\n')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
