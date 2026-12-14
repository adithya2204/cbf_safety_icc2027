#!/usr/bin/env python3
"""Analyse one run folder: storage, bandwidth, compute, barrier and map accuracy of the
tracer against the SLAM node that ran on the same data. No ROS needed.

    python3 icc2027/tools/analyze_run.py RUN_DIR --config icc2027/config/analysis_e1.yaml

RUN_DIR holds what the run produced (see icc2027/README.md, "After each run"):
  monitor_*.jsonl.gz, summary_*.json          from bench_monitor.py (one per machine)
  last_*.pgm/.yaml/.json/.cdr                 last messages kept by the monitor
  cbf_map_FINAL_*.json                        V58's saved map (V35 saves none)
  *.pbstream / *.posegraph / *.data           SLAM state saved by save_slam_state.sh
  run.yaml                                    run facts (start pose in the truth frame, ...)

Writes RUN_DIR/analysis/results.json, summary.md and figures/*.png.
Every number in summary.md says where it comes from; nothing is fitted to a target.
"""

import argparse
import glob
import json
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import monitor_core as mc  # noqa: E402

# Colours: one fixed colour per entity in every figure (categorical slots 1-3).
C_TRACER, C_SLAM, C_OTHER = '#257de0', '#f47230', '#00b894'
C_TEXT, C_MUTED, C_GRID = '#191919', '#666666', '#e3e3e3'


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------

def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def resolve(path, base):
    """A relative path is taken relative to `base` (the run folder or the config folder)."""
    return path if os.path.isabs(path) else os.path.normpath(os.path.join(base, path))


def first_glob(run_dir, patterns):
    if isinstance(patterns, str):
        patterns = [patterns]
    for p in patterns:
        hits = sorted(glob.glob(os.path.join(run_dir, p)))
        if hits:
            return hits[-1]
    return None


def load_monitors(run_dir):
    mons = []
    for path in sorted(glob.glob(os.path.join(run_dir, 'monitor_*.jsonl*'))):
        recs = mc.read_jsonl(path)
        meta = next((r for r in recs if r.get('k') == 'meta'), {})
        mons.append({'path': path, 'label': meta.get('label', os.path.basename(path)),
                     'host': meta.get('host'), 'recs': recs})
    return mons


def load_tracer_map(run_dir, tcfg):
    """(map dict, description of where it came from, file bytes or None)."""
    path = first_glob(run_dir, tcfg.get('json_glob', 'cbf_map_FINAL_*.json'))
    if path:
        with open(path) as f:
            raw = f.read()
        return json.loads(raw), f'saved map file {os.path.basename(path)}', len(raw.encode())
    path = first_glob(run_dir, tcfg.get('markers_glob', 'last_cbf_map_markers.json'))
    if path:
        with open(path) as f:
            markers = mc.markers_to_plain(json.load(f)['markers'])
        mm = tcfg.get('marker_map', {})
        m = mc.map_from_markers(markers, **mm)
        return m, (f'rebuilt from the last marker message ({os.path.basename(path)}), '
                   'points rounded to 4 decimals as in the V57/V58 JSON'), None
    return None, 'no tracer map found', None


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------

def t0_of(mons):
    ts = [r['t'] for m in mons for r in m['recs'] if 't' in r and r.get('k') != 'meta']
    return min(ts) if ts else 0.0


def topic_records(mons, topic):
    """(t array, bytes array, monitor label) from the first monitor that logged this topic."""
    for m in mons:
        rows = [(r['t'], r['n']) for r in m['recs'] if r.get('k') == 'msg' and
                r.get('topic') == topic]
        if rows:
            a = np.asarray(rows, float)
            return a[:, 0], a[:, 1], m['label']
    return None


def bandwidth(mons, groups):
    out = {}
    for role, topics in groups.items():
        for topic in topics:
            tr = topic_records(mons, topic)
            if tr is None:
                continue
            t, n, lab = tr
            dur = float(t[-1] - t[0]) if len(t) > 1 else None
            out[topic] = {'role': role, 'monitor': lab, 'msgs': int(len(n)),
                          'bytes_total': int(n.sum()),
                          'bytes_per_msg': mc.stats(n.tolist()),
                          'interval_s_median': (float(np.median(np.diff(t)))
                                                if len(t) > 1 else None),
                          'duration_s': dur,
                          'bytes_per_s': (float(n.sum()) / dur) if dur else None}
    return out


def network(mons):
    out = {}
    for m in mons:
        rows = [r for r in m['recs'] if r.get('k') == 'net']
        if len(rows) < 2:
            continue
        dt = rows[-1]['t'] - rows[0]['t']
        for iface in rows[-1]['if']:
            if iface not in rows[0]['if']:
                continue
            s0, r0 = rows[0]['if'][iface]
            s1, r1 = rows[-1]['if'][iface]
            out[f"{m['label']}:{iface}"] = {'sent_B_per_s': (s1 - s0) / dt,
                                            'recv_B_per_s': (r1 - r0) / dt, 'duration_s': dt}
    return out


def compute(mons):
    out = {}
    for m in mons:
        per = {}
        for r in m['recs']:
            if r.get('k') != 'proc':
                continue
            agg = {}
            for label, _pid, cpu, rss, _th in r['p']:   # sum over processes with one label
                a = agg.setdefault(label, [0.0, 0.0])
                a[0] += cpu
                a[1] += rss
            for label, (cpu, rss) in agg.items():
                per.setdefault(label, []).append((r['t'], cpu, rss))
        for label, rows in per.items():
            a = np.asarray(rows, float)
            out[f"{m['label']}:{label}"] = {
                'host': m['host'], 'label': label, 'samples': int(len(a)),
                'cpu_percent': mc.stats(a[:, 1].tolist()),
                'rss_mb': mc.stats(a[:, 2].tolist()), '_series': a}
    return out


def rtf(mons):
    """Real-time factor (ROS time / wall time) from 'sys' records; 1.0 on hardware."""
    for m in mons:
        rows = [(r['t'], r['rt']) for r in m['recs'] if r.get('k') == 'sys' and 'rt' in r]
        if len(rows) > 2:
            a = np.asarray(rows, float)
            dw, dr = a[-1, 0] - a[0, 0], a[-1, 1] - a[0, 1]
            if dw > 0 and dr > 0:
                return float(dr / dw)
    return None


def barrier(mons, bcfg):
    if not bcfg:
        return None, None
    rows = [r for m in mons for r in m['recs'] if r.get('k') == 'bar']
    if not rows:
        return None, None
    d_safe = float(bcfg['d_safe'])
    out, series = {'d_safe': d_safe, 'scans': len(rows)}, {}
    for name in rows[0]['d']:
        a = np.asarray([(r['t'], r['d'][name][0]) for r in rows if r['d'].get(name)], float)
        if a.size == 0:
            continue
        h = a[:, 1] ** 2 - d_safe ** 2
        k = int(np.argmin(h))
        out[name] = {'D_min_m': float(a[:, 1].min()), 'h_min': float(h[k]),
                     'h_min_at_s': float(a[k, 0]), 'scans_h_negative': int((h < 0).sum()),
                     'fraction_h_negative': float((h < 0).mean())}
        series[name] = np.column_stack([a[:, 0], h])
    return out, series


def intervention(mons, icfg):
    if not icfg:
        return None
    safe = [(r['t'], r['v'], r['w']) for m in mons for r in m['recs']
            if r.get('k') == 'tw' and r['topic'] == icfg['safe_topic']]
    nom = [(r['t'], r['v'], r['w']) for m in mons for r in m['recs']
           if r.get('k') == 'tw' and r['topic'] == icfg['nominal_topic']]
    if not safe or not nom:
        return None
    s, n = np.asarray(sorted(safe), float), np.asarray(sorted(nom), float)
    idx = np.searchsorted(n[:, 0], s[:, 0], side='right') - 1
    ok = idx >= 0
    s, nn = s[ok], n[idx[ok]]
    moving = (np.abs(nn[:, 1]) > icfg.get('min_nominal_v', 0.0)) | \
        (np.abs(nn[:, 2]) > icfg.get('min_nominal_w', 0.0))
    dv = np.abs(s[:, 1] - nn[:, 1]) > icfg.get('eps_v', 0.01)
    dw = np.abs(s[:, 2] - nn[:, 2]) > icfg.get('eps_w', 0.05)
    m = moving.sum()
    return {'cycles': int(m), 'speed_changed_fraction': float((dv & moving).sum() / m),
            'turn_changed_fraction': float((dw & moving).sum() / m),
            'eps_v': icfg.get('eps_v', 0.01), 'eps_w': icfg.get('eps_w', 0.05)}


def tf_first_last(mons, parent, child):
    rows = [r for m in mons for r in m['recs'] if r.get('k') == 'tf' and
            r['parent'] == parent and r['child'] == child]
    if not rows:
        return None, None
    rows.sort(key=lambda r: r['t'])
    return rows[0], rows[-1]


# ---------------------------------------------------------------------------
# Storage
# ---------------------------------------------------------------------------

def storage(run_dir, tracer_map, tracer_file_bytes, cfg, grid):
    out = {'tracer': None, 'slam': {}, 'equivalent_grids': []}
    if tracer_map is not None:
        parts, geo = mc.tracer_map_parts(tracer_map)
        js = json.dumps(tracer_map, separators=(',', ':')).encode()
        out['tracer'] = {
            'bytes_json': tracer_file_bytes if tracer_file_bytes else len(js),
            'bytes_json_compact': len(js), 'bytes_gzip': mc.gzip_bytes(js),
            'points_total': mc.count_points(parts),
            'objects': len(geo['objects']),
            'parts': {k: {'bytes': mc.compact_json_bytes(v), 'points': mc.count_points(v)}
                      for k, v in parts.items()}}
        core_keys = [k for k in ('primitives (centroid, radius)', 'boundary polygon')
                     if k in parts]
        if len(core_keys) == 2:
            # the object-level map without the contours and raw points kept for checking
            cb = json.dumps({k: parts[k] for k in core_keys}, separators=(',', ':')).encode()
            out['tracer']['core'] = {'what': ' + '.join(core_keys), 'bytes': len(cb),
                                     'bytes_gzip': mc.gzip_bytes(cb)}
        xy = mc.all_xy(geo)
        for res in cfg.get('grid_resolutions', [0.05, 0.01]):
            g = mc.equivalent_grid_bytes(xy, res, cfg.get('bytes_per_cell', 1))
            if g:
                g['tracer_share_percent'] = 100.0 * out['tracer']['bytes_json'] / g['bytes']
                g['reduction_percent'] = 100.0 - g['tracer_share_percent']
                out['equivalent_grids'].append(g)
    if grid is not None:
        img, res, origin, info = grid
        raw = np.ascontiguousarray(img).tobytes()
        out['slam']['grid'] = {'width': img.shape[1], 'height': img.shape[0],
                               'resolution': res, 'cells_bytes': int(img.size),
                               'cells_gzip_bytes': mc.gzip_bytes(raw),
                               'known_cells': int((img != 205).sum()), **info}
    scfg = cfg.get('slam', {})
    files = {}
    for pat in scfg.get('state_globs', ['*.pbstream', '*.posegraph', '*.data']):
        for p in glob.glob(os.path.join(run_dir, pat)):
            files[os.path.basename(p)] = os.path.getsize(p)
    if files:
        out['slam']['state_files'] = files
        out['slam']['state_bytes_total'] = int(sum(files.values()))
    return out


# ---------------------------------------------------------------------------
# Ground truth and accuracy
# ---------------------------------------------------------------------------

def move_objects(T, dyaw_deg, objs):
    """Apply the planar transform T to truth objects (rectangles also turn by dyaw_deg)."""
    out = []
    for o in objs:
        c = mc.apply_se2(T, [o['x'], o['y']])[0]
        q = dict(o, x=float(c[0]), y=float(c[1]))
        if o['kind'] == 'rect':
            q['yaw_deg'] = o.get('yaw_deg', 0.0) + dyaw_deg
        out.append(q)
    return out


def truth_in_start_frame(truth, start_pose):
    """Truth objects moved into the robot's start frame (= odometry origin)."""
    T = np.linalg.inv(mc.se2(start_pose[0], start_pose[1], math.radians(start_pose[2])))
    return move_objects(T, -start_pose[2], truth.get('objects', []))


def circle_fit(xy):
    xy = np.asarray(xy, float)
    if len(xy) < 3:
        return None
    A = np.column_stack([2 * xy[:, 0], 2 * xy[:, 1], np.ones(len(xy))])
    b = (xy ** 2).sum(axis=1)
    sol = np.linalg.lstsq(A, b, rcond=None)[0]
    r2 = sol[2] + sol[0] ** 2 + sol[1] ** 2
    return float(sol[0]), float(sol[1]), float(math.sqrt(max(r2, 0.0)))


def extents_along(xy, yaw_deg, lo=2.0, hi=98.0):
    xy = np.asarray(xy, float)
    a = math.radians(yaw_deg)
    u = np.array([math.cos(a), math.sin(a)])
    v = np.array([-math.sin(a), math.cos(a)])
    pu, pv = xy @ u, xy @ v
    return (float(np.percentile(pu, hi) - np.percentile(pu, lo)),
            float(np.percentile(pv, hi) - np.percentile(pv, lo)))


def estimate(obj, pts, centroid=None):
    """Centre and size of `obj` estimated from points (and an optional given centroid)."""
    if len(pts) == 0 and centroid is None:
        return None
    est = {'points': int(len(pts))}
    if obj['kind'] == 'circle':
        cf = circle_fit(pts) if len(pts) >= 3 else None
        c = centroid if centroid is not None else (cf[:2] if cf else np.mean(pts, axis=0))
        est.update(x=float(c[0]), y=float(c[1]), r=(cf[2] if cf else None))
        if est['r'] is not None:
            est['r_error_cm'] = 100.0 * (est['r'] - obj['r'])
    else:
        c = centroid if centroid is not None else np.mean(pts, axis=0)
        est.update(x=float(c[0]), y=float(c[1]))
        if len(pts) >= 3:
            w, h = extents_along(pts, obj.get('yaw_deg', 0.0))
            est.update(w=w, h=h, w_error_cm=100 * (w - obj['w']), h_error_cm=100 * (h - obj['h']))
    est['centre_error_cm'] = 100.0 * math.hypot(est['x'] - obj['x'], est['y'] - obj['y'])
    return est


def accuracy(truth_objs, geo, grid_pts, acfg):
    match_r = float(acfg.get('match_radius', 0.30))
    margin = float(acfg.get('grid_window_margin', 0.10))
    cands = []
    for o in geo['objects']:
        pts = np.asarray(o['contour'] or [], float).reshape(-1, 2)
        c = o['centroid'] if o['centroid'] is not None else (
            pts.mean(axis=0).tolist() if len(pts) else None)
        if c is not None:
            cands.append((np.asarray(c, float), pts, o['centroid']))
    rows = []
    for obj in truth_objs:
        tc = np.array([obj['x'], obj['y']])
        row = {'name': obj['name'], 'kind': obj['kind'], 'truth': obj}
        best = min(cands, key=lambda c: np.linalg.norm(c[0] - tc), default=None)
        if best is not None and np.linalg.norm(best[0] - tc) <= match_r:
            row['tracer'] = estimate(obj, best[1], best[2])
        if grid_pts is not None and len(grid_pts):
            half = obj['r'] if obj['kind'] == 'circle' else 0.5 * math.hypot(obj['w'], obj['h'])
            sel = grid_pts[np.linalg.norm(grid_pts - tc, axis=1) <= half + margin]
            if len(sel):
                row['slam'] = estimate(obj, sel)
        rows.append(row)
    return rows


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------

def _style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(C_MUTED)
    ax.tick_params(colors=C_MUTED, labelcolor=C_TEXT, labelsize=9)
    ax.grid(True, color=C_GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def fig_storage(st, path, names):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = []
    if st['tracer']:
        rows.append((f"{names['tracer']} map (JSON)", st['tracer']['bytes_json'], C_TRACER))
        rows.append((f"{names['tracer']} map (gzip)", st['tracer']['bytes_gzip'], C_TRACER))
        if st['tracer'].get('core'):
            rows.append((f"{names['tracer']} primitives + outline", st['tracer']['core']['bytes'],
                         C_TRACER))
    g = st['slam'].get('grid')
    if g:
        rows.append((f"{names['slam']} grid, {g['resolution']:.2f} m (1 B/cell)",
                     g['cells_bytes'], C_SLAM))
        rows.append((f"{names['slam']} grid (gzip)", g['cells_gzip_bytes'], C_SLAM))
    if st['slam'].get('state_bytes_total'):
        rows.append((f"{names['slam']} saved state", st['slam']['state_bytes_total'], C_SLAM))
    for e in st['equivalent_grids']:
        rows.append((f"grid over the same box, {e['resolution']:.2f} m", e['bytes'], C_MUTED))
    if not rows:
        return
    fig, ax = plt.subplots(figsize=(7.5, 0.42 * len(rows) + 1.0), dpi=200)
    y = np.arange(len(rows))[::-1]
    ax.barh(y, [r[1] for r in rows], color=[r[2] for r in rows], height=0.6)
    ax.set_xscale('log')
    ax.set_yticks(y, [r[0] for r in rows])
    for yi, r in zip(y, rows):
        ax.text(r[1] * 1.08, yi, f'{r[1] / 1024:.1f} kB', va='center', fontsize=8, color=C_TEXT)
    ax.set_xlabel('bytes (log scale)', color=C_TEXT)
    ax.set_xlim(right=max(r[1] for r in rows) * 6)
    _style(ax)
    ax.grid(axis='y', visible=False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_bandwidth(mons, bw, t0, path, names):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=200)
    drew = False
    for topic, b in bw.items():
        if b['role'] not in ('slam', 'tracer'):
            continue
        t, n, _ = topic_records(mons, topic)
        c = C_SLAM if b['role'] == 'slam' else C_TRACER
        ax.step(t - t0, np.cumsum(n), where='post', color=c, linewidth=2)
        ax.text(t[-1] - t0, n.sum() * 1.15, f"{names[b['role']]} {topic}", color=C_TEXT,
                fontsize=8, ha='right')
        drew = True
    if not drew:
        plt.close(fig)
        return
    ax.set_yscale('log')
    ax.set_xlabel('time since monitor start (s)', color=C_TEXT)
    ax.set_ylabel('map bytes sent so far', color=C_TEXT)
    _style(ax)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_compute(comp, roles, t0, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.5, 3.4), dpi=200)
    drew = False
    for key, c in comp.items():
        role = roles.get(c['label'], 'other')
        col = {'tracer': C_TRACER, 'slam': C_SLAM}.get(role, C_OTHER)
        a = c['_series']
        ax.plot(a[:, 0] - t0, a[:, 1], color=col, linewidth=2, label=f"{key}")
        drew = True
    if not drew:
        plt.close(fig)
        return
    ax.set_xlabel('time since monitor start (s)', color=C_TEXT)
    ax.set_ylabel('CPU (% of one core)', color=C_TEXT)
    ax.legend(frameon=False, fontsize=8)
    _style(ax)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_barrier(series, d_safe, t0, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    n = len(series)
    fig, axs = plt.subplots(n, 1, figsize=(7.5, 1.9 * n + 0.6), dpi=200, sharex=True,
                            squeeze=False)
    for ax, (name, a) in zip(axs[:, 0], series.items()):
        ax.plot(a[:, 0] - t0, a[:, 1], color=C_TRACER, linewidth=1.5)
        ax.axhline(0.0, color='#ec4647', linewidth=1.2)
        ax.set_ylabel(f'h, {name}', color=C_TEXT)
        _style(ax)
    axs[-1, 0].set_xlabel(f'time since monitor start (s);  h = D^2 - {d_safe:.2f}^2',
                          color=C_TEXT)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_overlay(grid, geo_map, truth_map, path, names, T0_note):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    fig, ax = plt.subplots(figsize=(6.5, 6.5), dpi=200)
    if grid is not None:
        img, res, origin, _ = grid
        h, w = img.shape
        ext = [origin[0], origin[0] + w * res, origin[1], origin[1] + h * res]
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=ext, interpolation='nearest')
    if geo_map is not None:
        for o in geo_map['objects']:
            c = np.asarray(o['contour'] or [], float).reshape(-1, 2)
            if len(c):
                ax.plot(c[:, 0], c[:, 1], color=C_TRACER, linewidth=1.2)
            if o['centroid'] is not None:
                ax.plot(*o['centroid'], 'o', color=C_TRACER, markersize=4)
                if o.get('radius'):
                    ax.add_patch(Circle(o['centroid'], o['radius'], fill=False,
                                        edgecolor=C_TRACER, linewidth=2))
        for s in geo_map.get('boundary_strips', []):
            c = np.asarray(s, float).reshape(-1, 2)
            if len(c):
                ax.plot(c[:, 0], c[:, 1], color=C_TRACER, linewidth=1.2)
        b = np.asarray(geo_map['boundary'] or [], float).reshape(-1, 2)
        if len(b):
            bb = np.vstack([b, b[:1]])
            ax.plot(bb[:, 0], bb[:, 1], color=C_TRACER, linewidth=2)
        r = np.asarray(geo_map['boundary_raw'] or [], float).reshape(-1, 2)
        if len(r) and not geo_map.get('boundary_strips'):
            ax.plot(r[:, 0], r[:, 1], '.', color=C_TRACER, markersize=1.5)
    for o in truth_map or []:
        if o['kind'] == 'circle':
            ax.add_patch(Circle((o['x'], o['y']), o['r'], fill=False, edgecolor=C_TEXT,
                                linestyle='--', linewidth=1, zorder=5))
        else:
            a = math.radians(o.get('yaw_deg', 0.0))
            u = np.array([math.cos(a), math.sin(a)]) * o['w'] / 2
            v = np.array([-math.sin(a), math.cos(a)]) * o['h'] / 2
            c = np.array([o['x'], o['y']])
            ax.add_patch(Polygon([c + u + v, c - u + v, c - u - v, c + u - v], fill=False,
                                 edgecolor=C_TEXT, linestyle='--', linewidth=1, zorder=5))
    ax.set_aspect('equal')
    ax.set_xlabel('x (m), ' + T0_note, color=C_TEXT, fontsize=8)
    ax.set_ylabel('y (m)', color=C_TEXT)
    ax.set_title(f"grey: {names['slam']} grid   blue: {names['tracer']} map   "
                 "dashed: ground truth", fontsize=9, color=C_TEXT)
    _style(ax)
    ax.grid(False)
    if geo_map is not None:
        xy = mc.all_xy(geo_map)
        if len(xy):
            lo, hi = xy.min(axis=0) - 0.4, xy.max(axis=0) + 0.4
            ax.set_xlim(lo[0], hi[0])
            ax.set_ylim(lo[1], hi[1])
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def transform_geo(T, geo):
    def tr(pts):
        a = np.asarray(pts or [], float).reshape(-1, 2)
        return mc.apply_se2(T, a).tolist() if len(a) else []
    out = {'objects': [], 'boundary': tr(geo['boundary']),
           'boundary_raw': tr(geo['boundary_raw'])}
    if 'boundary_strips' in geo:
        out['boundary_strips'] = [tr(s) for s in geo['boundary_strips']]
    for o in geo['objects']:
        out['objects'].append({'centroid': (tr([o['centroid']])[0] if o['centroid'] is not None
                                            else None),
                               'radius': o['radius'], 'contour': tr(o['contour'])})
    return out


def analyse(run_dir, cfg, make_figures=True):
    run = load_yaml(os.path.join(run_dir, 'run.yaml')) if \
        os.path.exists(os.path.join(run_dir, 'run.yaml')) else {}
    names = {'tracer': run.get('tracer', cfg.get('tracer', {}).get('name', 'tracer')),
             'slam': run.get('slam', cfg.get('slam', {}).get('name', 'SLAM'))}
    res = {'run_dir': os.path.abspath(run_dir), 'run': run, 'notes': []}
    mons = load_monitors(run_dir)
    res['monitors'] = [{'label': m['label'], 'host': m['host'], 'records': len(m['recs'])}
                       for m in mons]
    starts = [min((r['t'] for r in m['recs'] if 't' in r), default=None) for m in mons]
    starts = [s for s in starts if s is not None]
    if len(starts) > 1 and max(starts) - min(starts) > 120:
        res['notes'].append('monitor clocks/start times differ by > 2 min: check `date` on '
                            'both machines; time axes are not comparable across machines')
    t0 = t0_of(mons)

    tmap, tsrc, tbytes = load_tracer_map(run_dir, cfg.get('tracer', {}))
    res['tracer_map_source'] = tsrc
    gpath = first_glob(run_dir, cfg.get('slam', {}).get('grid_glob', 'last_map.yaml'))
    grid = None
    if gpath:
        img, gres, origin = mc.load_grid(gpath)
        grid = (img, gres, origin, {'file': os.path.basename(gpath)})

    res['storage'] = storage(run_dir, tmap, tbytes, cfg, grid)
    groups = cfg.get('map_topics', {})
    res['bandwidth'] = bandwidth(mons, groups)
    res['network'] = network(mons)
    comp = compute(mons)
    res['compute'] = {k: {kk: vv for kk, vv in v.items() if kk != '_series'}
                      for k, v in comp.items()}
    res['real_time_factor'] = rtf(mons)
    bar, bar_series = barrier(mons, cfg.get('barrier'))
    res['barrier'] = bar
    res['intervention'] = intervention(mons, cfg.get('intervention'))

    # alignment: odom (= start frame) -> SLAM map frame, from the first map->odom transform
    pf, cf = cfg.get('slam', {}).get('tf_pair', ['map', 'odom'])
    first, last = tf_first_last(mons, pf, cf)
    T0 = np.eye(3)
    if first:
        T0 = mc.se2(first['x'], first['y'], first['yaw'])
        res['map_from_odom_first'] = first
        res['map_from_odom_last'] = last
        res['odometry_drift_seen_by_slam'] = {
            'cm': 100.0 * math.hypot(last['x'] - first['x'], last['y'] - first['y']),
            'deg': math.degrees(last['yaw'] - first['yaw'])}
    else:
        res['notes'].append(f'no {pf}->{cf} transform logged: tracer drawn over the SLAM grid '
                            'without alignment (identity)')

    # ground truth
    truth_path = None
    if run.get('truth'):
        truth_path = resolve(run['truth'], run_dir)
    elif cfg.get('truth'):
        truth_path = resolve(cfg['truth'], cfg.get('_config_dir', '.'))
    start = run.get('start_pose') or None
    truth_map = None
    geo = mc.tracer_map_parts(tmap)[1] if tmap is not None else None
    if truth_path and start is None:
        start = load_yaml(truth_path).get('start_pose')
    if truth_path and start is not None:
        tdoc = load_yaml(truth_path)
        if tdoc.get('verified') is False:
            res['notes'].append(f'truth file {truth_path} is marked verified: false')
        truth_start = truth_in_start_frame(tdoc, start)
        truth_map = move_objects(T0, math.degrees(first['yaw']) if first else 0.0, truth_start)
        grid_pts = None
        if grid is not None:
            gp = mc.occupied_points(grid[0], grid[1], grid[2])
            grid_pts = mc.apply_se2(np.linalg.inv(T0), gp)          # into the start frame
        res['accuracy'] = accuracy(truth_start, geo, grid_pts, cfg.get('accuracy', {})) \
            if geo is not None else None
        res['truth'] = {'file': truth_path, 'start_pose': start}
    elif truth_path:
        res['notes'].append('truth file given but no start pose (run.yaml start_pose): '
                            'accuracy skipped')

    # swarm arithmetic (one robot measured; N robots extrapolated)
    sw = cfg.get('swarm')
    slam_topic = next((t for t, b in res['bandwidth'].items() if b['role'] == 'slam'), None)
    if sw and slam_topic and res['storage']['tracer']:
        b = res['bandwidth'][slam_topic]
        period = b['interval_s_median'] or 1.0
        grid_msg = b['bytes_per_msg']['p50']
        tr_b = res['storage']['tracer']['bytes_json']
        res['swarm'] = {
            'note': ('from one measured robot, assuming each of N robots sends its whole '
                     'map once per SLAM publish period'),
            'period_s': period, 'slam_msg_bytes': grid_msg, 'tracer_map_bytes': tr_b,
            'rows': [{'robots': n, 'slam_B_per_s': n * grid_msg / period,
                      'tracer_B_per_s': n * tr_b / period} for n in sw.get('robots', [])]}

    if make_figures:
        fdir = os.path.join(run_dir, 'analysis', 'figures')
        os.makedirs(fdir, exist_ok=True)
        roles = {}
        for role, labels in cfg.get('process_roles', {}).items():
            for lab in labels:
                roles[lab] = role
        fig_storage(res['storage'], os.path.join(fdir, 'storage.png'), names)
        fig_bandwidth(mons, res['bandwidth'], t0, os.path.join(fdir, 'map_bytes_over_time.png'),
                      names)
        fig_compute(comp, roles, t0, os.path.join(fdir, 'cpu_over_time.png'))
        if bar_series:
            fig_barrier(bar_series, bar['d_safe'], t0, os.path.join(fdir, 'barrier.png'))
        if grid is not None or geo is not None:
            note = ('tracer map moved into the SLAM frame by the first map->odom transform'
                    if first else 'no map->odom transform logged: frames assumed equal')
            fig_overlay(grid, transform_geo(T0, geo) if geo else None, truth_map,
                        os.path.join(fdir, 'overlay.png'), names, note)
    return res


def fmt_kb(b):
    return '-' if b is None else f'{b / 1024:.1f} kB'


def summary_md(res):
    L = [f"# Run {res['run'].get('id', os.path.basename(res['run_dir']))}", '']
    for n in res['notes']:
        L.append(f'> note: {n}')
    st = res['storage']
    L += ['## Storage', '', f"Tracer map: {res['tracer_map_source']}.", '']
    if st['tracer']:
        t = st['tracer']
        L.append(f"- tracer map: {fmt_kb(t['bytes_json'])} JSON, {fmt_kb(t['bytes_gzip'])} gzip; "
                 f"{t['points_total']} points (K), {t['objects']} objects")
        for k, v in t['parts'].items():
            L.append(f"  - {k}: {fmt_kb(v['bytes'])}, {v['points']} points")
        if t.get('core'):
            L.append(f"- object-level map only ({t['core']['what']}): {fmt_kb(t['core']['bytes'])}"
                     f" JSON, {fmt_kb(t['core']['bytes_gzip'])} gzip")
        for e in st['equivalent_grids']:
            L.append(f"- grid over the tracer map's bounding box ({e['area_m2']:.1f} m2) at "
                     f"{e['resolution']:.2f} m: {fmt_kb(e['bytes'])}; tracer map = "
                     f"{e['tracer_share_percent']:.1f} % of it "
                     f"({e['reduction_percent']:.1f} % smaller)")
    g = st['slam'].get('grid')
    if g:
        L.append(f"- SLAM grid {g['width']} x {g['height']} at {g['resolution']:.3f} m: "
                 f"{fmt_kb(g['cells_bytes'])} (1 byte/cell), {fmt_kb(g['cells_gzip_bytes'])} gzip")
    if st['slam'].get('state_files'):
        L.append(f"- SLAM saved state: {fmt_kb(st['slam']['state_bytes_total'])} "
                 f"({', '.join(st['slam']['state_files'])})")
    L += ['', '## Map traffic (serialized message bytes)', '',
          '| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |',
          '|---|---|---|---|---|---|---|']
    for topic, b in res['bandwidth'].items():
        L.append(f"| {topic} | {b['role']} | {b['msgs']} | {fmt_kb(b['bytes_total'])} | "
                 f"{fmt_kb(b['bytes_per_msg']['p50'])} | "
                 f"{b['interval_s_median'] or 0:.2f} s | "
                 f"{(b['bytes_per_s'] or 0) / 1024:.2f} kB/s |")
    if res['network']:
        L += ['', 'Whole network interface (everything, not only maps):']
        for k, v in res['network'].items():
            L.append(f"- {k}: sent {v['sent_B_per_s'] / 1024:.1f} kB/s, received "
                     f"{v['recv_B_per_s'] / 1024:.1f} kB/s over {v['duration_s']:.0f} s")
    L += ['', '## Compute (100 % = one core)', '',
          '| machine:process | CPU mean | CPU p95 | CPU max | RSS max |', '|---|---|---|---|---|']
    for k, c in res['compute'].items():
        cp, rs = c['cpu_percent'], c['rss_mb']
        L.append(f"| {k} | {cp['mean']:.1f} % | {cp['p95']:.1f} % | {cp['max']:.1f} % | "
                 f"{rs['max']:.0f} MB |")
    if res.get('real_time_factor') and abs(res['real_time_factor'] - 1) > 0.05:
        L.append(f"\nReal-time factor {res['real_time_factor']:.2f}: rates above are per "
                 'wall-clock second.')
    if res.get('barrier'):
        b = res['barrier']
        L += ['', f"## Barrier from the scan (d_safe = {b['d_safe']:.2f} m, {b['scans']} scans)",
              '']
        for k, v in b.items():
            if isinstance(v, dict):
                L.append(f"- {k}: D_min {100 * v['D_min_m']:.1f} cm, h_min {v['h_min']:.4f}, "
                         f"{v['scans_h_negative']} scans with h < 0")
        L.append('\nComputed offline from /scan with the configured d_safe; the node itself '
                 'changes d_safe by state, so this is a check, not the node\'s own value.')
    if res.get('intervention'):
        i = res['intervention']
        L.append(f"\nFilter changed the speed in {100 * i['speed_changed_fraction']:.0f} % and "
                 f"the turn rate in {100 * i['turn_changed_fraction']:.0f} % of "
                 f"{i['cycles']} cycles.")
    if res.get('odometry_drift_seen_by_slam'):
        d = res['odometry_drift_seen_by_slam']
        L.append(f"\nSLAM's map->odom correction changed by {d['cm']:.1f} cm and "
                 f"{d['deg']:.1f} deg over the run (odometry drift as SLAM sees it).")
    if res.get('accuracy'):
        L += ['', '## Objects against ground truth (centre error; size error)', '',
              'Grid sizes are measured between occupied cell centres, so they are '
              'quantised by the cell size.', '',
              '| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |',
              '|---|---|---|---|---|']
        for r in res['accuracy']:
            def cell(e, kind):
                if not e:
                    return 'not found', '-'
                size = '-'
                if kind == 'circle' and e.get('r_error_cm') is not None:
                    size = f"r {e['r_error_cm']:+.1f} cm"
                elif kind == 'rect' and 'w_error_cm' in e:
                    size = f"{e['w_error_cm']:+.1f} / {e['h_error_cm']:+.1f} cm"
                return f"{e['centre_error_cm']:.1f} cm", size
            a, b = cell(r.get('tracer'), r['kind'])
            c, d = cell(r.get('slam'), r['kind'])
            L.append(f"| {r['name']} | {a} | {b} | {c} | {d} |")
    if res.get('swarm'):
        s = res['swarm']
        L += ['', '## N robots', '', f"Arithmetic, not measured: {s['note']}.", '',
              '| robots | SLAM grids | tracer maps |', '|---|---|---|']
        for r in s['rows']:
            L.append(f"| {r['robots']} | {r['slam_B_per_s'] / 1024:.1f} kB/s | "
                     f"{r['tracer_B_per_s'] / 1024:.2f} kB/s |")
    return '\n'.join(L) + '\n'


def json_default(o):
    """NumPy numbers as numbers; anything else (e.g. a date from run.yaml) as text."""
    if isinstance(o, (np.integer, np.floating)):
        return o.item()
    return str(o)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run_dir')
    ap.add_argument('--config', required=True)
    ap.add_argument('--no-figures', action='store_true')
    a = ap.parse_args()
    cfg = load_yaml(a.config)
    cfg['_config_dir'] = os.path.dirname(os.path.abspath(a.config))
    res = analyse(a.run_dir, cfg, not a.no_figures)
    out = os.path.join(a.run_dir, 'analysis')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'results.json'), 'w') as f:
        json.dump(res, f, indent=1, default=json_default)
    md = summary_md(res)
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write(md)
    print(md)


if __name__ == '__main__':
    main()
