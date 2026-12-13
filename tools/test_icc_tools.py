#!/usr/bin/env python3
"""Offline checks of the icc2027 tools on a synthetic run with known answers (no ROS).

    python3 icc2027/tools/test_icc_tools.py          # prints PASS/FAIL per check

The synthetic run: a 3 x 2 m room with one 0.2 x 0.2 m box; the robot starts at (1, 1)
heading +90 deg in the truth frame; SLAM's map frame is shifted 2 cm from odom; V35-style
markers trace the box; a fake SLAM grid holds the box and the walls.
"""

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyze_run as ar  # noqa: E402
import gazebo_truth as gt  # noqa: E402
import monitor_core as mc  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(('PASS ' if cond else 'FAIL ') + name + (f'  ({detail})' if detail else ''))
    if not cond:
        FAILS.append(name)


def test_grid_roundtrip(tmp):
    w, h = 4, 3
    data = [-1] * (w * h)
    data[0] = 100          # row 0 (bottom), col 0 -> bottom-left pixel of the image
    data[w * (h - 1) + 3] = 0   # top-right is free
    info = mc.save_grid(os.path.join(tmp, 'g'), w, h, 0.5, [1.0, 2.0, 0.0], data)
    img, res, origin = mc.load_grid(os.path.join(tmp, 'g.yaml'))
    check('grid: bottom row of the grid is the last image row', img[h - 1, 0] == 0)
    check('grid: free cell is 254, unknown 205', img[0, 3] == 254 and img[0, 0] == 205)
    pts = mc.occupied_points(img, res, origin)
    check('grid: occupied cell centre in world', np.allclose(pts, [[1.25, 2.25]]), str(pts))
    check('grid: counts', info['known_cells'] == 2 and info['occupied_cells'] == 1)


def test_scan_dmin():
    # one return straight ahead at 1.0 m, one behind at 0.5 m; laser 0.05 m behind the axle
    ranges = [float('inf')] * 360
    ranges[0] = 1.0
    ranges[180] = 0.5
    d = mc.scan_dmin(ranges, 0.0, math.radians(1.0), 0.12, 3.5, -0.05,
                     [{'name': 'front', 'L': 0.15, 'sector': 'front'},
                      {'name': 'rear', 'L': -0.10, 'sector': 'rear'}])
    check('barrier: front D = 1.0 - 0.05 - 0.15', abs(d['front'][0] - 0.80) < 1e-6, str(d))
    check('barrier: rear D = 0.5 + 0.05 - 0.10', abs(d['rear'][0] - 0.45) < 1e-6, str(d))
    rev = mc.scan_dmin(ranges[::-1], 0.0, math.radians(1.0), 0.12, 3.5, -0.05,
                       [{'name': 'front', 'L': 0.15, 'sector': 'front'}])
    check('barrier: reversed ray order gives the same D', abs(rev['front'][0] - 0.80) < 0.02,
          str(rev))


def test_markers_and_parts():
    sq = [[0, 0], [0.2, 0], [0.2, 0.2], [0, 0.2]]
    ms = [{'ns': 'contours', 'id': 1000, 'type': 4, 'action': 0, 'pos': [0, 0],
           'points': sq},
          {'ns': 'centroids', 'id': 0, 'type': 2, 'action': 0, 'pos': [0.1, 0.1], 'points': []},
          {'ns': 'contours', 'id': 1001, 'type': 4, 'action': 0, 'pos': [0, 0],
           'points': [[1.123456, 2.0], [3.0, 4.0]]}]
    m = mc.map_from_markers(mc.markers_to_plain(ms))
    check('markers: one object and one boundary',
          [o['type'] for o in m['objects']] == ['PILLAR', 'BOUNDARY'])
    check('markers: rounding to 4 decimals', m['objects'][1]['contour'][0][0] == 1.1235)
    parts, geo = mc.tracer_map_parts(m)
    check('parts: point count', mc.count_points(parts) == 4 + 1 + 2, str(mc.count_points(parts)))
    v58 = {'pillars': [{'centroid': [1, 1], 'radius': 0.15, 'match_radius': 0.3,
                        'contour': [[1.15, 1], [1, 1.15]]}],
           'boundary_polygon': [[0, 0], [3, 0], [3, 2]], 'boundary_raw_pts': [[0, 1]]}
    parts, geo = mc.tracer_map_parts(v58)
    check('parts: V58 format split', set(parts) == {
        'primitives (centroid, radius)', 'object contours', 'boundary polygon',
        'boundary raw points'})
    e = mc.equivalent_grid_bytes(np.array([[0, 0], [1.0, 0.5]]), 0.01)
    check('equivalent grid: 100 x 50 cells', e['bytes'] == 5000, str(e))


def test_sdf(tmp):
    sdf = """<sdf version='1.6'><model name='w'><pose>1 0 0 0 0 0</pose>
      <link name='p1'><pose>0.5 0 0 0 0 1.5707963</pose>
        <collision name='c'><pose>0.1 0 0 0 0 0</pose>
          <geometry><cylinder><radius>0.15</radius><length>1</length></cylinder></geometry>
        </collision></link>
      <link name='wall'><collision name='c'>
          <geometry><box><size>2 0.1 0.5</size></box></geometry></collision></link>
    </model></sdf>"""
    p = os.path.join(tmp, 'w.sdf')
    with open(p, 'w') as f:
        f.write(sdf)
    objs = gt.objects_from_sdf(p, ('circle', 'rect'))
    c = [o for o in objs if o['kind'] == 'circle'][0]
    check('sdf: poses composed (link turned 90 deg moves the collision along +y)',
          abs(c['x'] - 1.5) < 1e-6 and abs(c['y'] - 0.1) < 1e-6, str(c))
    check('sdf: box found', any(o['kind'] == 'rect' and o['w'] == 2.0 for o in objs))


def make_run(tmp):
    """Synthetic E1-like run. Returns (run_dir, config path)."""
    run = os.path.join(tmp, 'run01')
    os.makedirs(run)
    # truth: box centre (2.0, 1.5) in the room frame; robot starts at (1, 1) heading +90 deg,
    # so in the start frame (x forward = room +y) the box is at (0.5, -1.0).
    truth = {'frame': 'room', 'verified': True, 'objects': [
        {'name': 'box', 'kind': 'rect', 'x': 2.0, 'y': 1.5, 'w': 0.2, 'h': 0.2, 'yaw_deg': 0}]}
    with open(os.path.join(tmp, 'truth.yaml'), 'w') as f:
        yaml.safe_dump(truth, f)
    with open(os.path.join(run, 'run.yaml'), 'w') as f:
        yaml.safe_dump({'id': 'synthetic', 'tracer': 'V35', 'slam': 'FakeSLAM',
                        'start_pose': [1.0, 1.0, 90.0]}, f)
    # tracer markers: box outline in the start (odom) frame, traced 1 cm too far right (-y)
    cx, cy = 0.5, -1.01
    ss = np.linspace(0, 1, 40, endpoint=False)
    outline = ([[cx - 0.1 + 0.2 * s, cy - 0.1] for s in ss] +
               [[cx + 0.1, cy - 0.1 + 0.2 * s] for s in ss] +
               [[cx + 0.1 - 0.2 * s, cy + 0.1] for s in ss] +
               [[cx - 0.1, cy + 0.1 - 0.2 * s] for s in ss])
    room = [[-1, 1], [1, 1], [1, -2], [-1, -2], [-1, 1]]
    markers = [{'ns': 'contours', 'id': 1000, 'type': 4, 'action': 0, 'frame': 'odom',
                'pos': [0, 0], 'points': outline},
               {'ns': 'centroids', 'id': 0, 'type': 2, 'action': 0, 'frame': 'odom',
                'pos': [cx, cy], 'points': []},
               {'ns': 'contours', 'id': 1001, 'type': 4, 'action': 0, 'frame': 'odom',
                'pos': [0, 0], 'points': room}]
    with open(os.path.join(run, 'last_cbf_map_markers.json'), 'w') as f:
        json.dump({'markers': markers}, f)
    # SLAM grid in the map frame = odom shifted by (+0.02, 0): box drawn at its true place
    res = 0.05
    ox, oy = -1.5, -2.5
    w, h = 60, 80
    g = np.full((h, w), -1, int)
    T0 = mc.se2(0.02, 0.0, 0.0)
    for (px, py) in mc.apply_se2(T0, [[cx + dx, -1.0 + dy] for dx in np.arange(-0.1, 0.11, 0.05)
                                      for dy in (-0.1, 0.1)] +
                                 [[0.5 + dx, -1.0 + dy] for dy in np.arange(-0.1, 0.11, 0.05)
                                  for dx in (-0.1, 0.1)]):
        g[int((py - oy) / res), int((px - ox) / res)] = 100
    mc.save_grid(os.path.join(run, 'last_map'), w, h, res, [ox, oy, 0.0], g.ravel().tolist())
    with open(os.path.join(run, 'cartographer.pbstream'), 'wb') as f:
        f.write(b'\0' * 12345)
    # monitor log
    log = mc.JsonlWriter(os.path.join(run, 'monitor_laptop_x.jsonl.gz'))
    log.write({'k': 'meta', 't': 1000.0, 'host': 'lap', 'label': 'laptop', 'config': {}})
    for i in range(13):                       # /map every 5 s, 20 kB each
        log.write({'k': 'msg', 't': 1000.0 + 5 * i, 'topic': '/map', 'n': 20000})
    for i, n in enumerate((3000, 6000, 9000)):
        log.write({'k': 'msg', 't': 1010.0 + 20 * i, 'topic': '/cbf_map_markers', 'n': n})
    for i in range(61):
        log.write({'k': 'proc', 't': 1000.0 + i, 'p': [['slam', 11, 40.0 + (i % 3), 120.0, 8],
                                                       ['rviz', 12, 15.0, 300.0, 20]]})
        log.write({'k': 'sys', 't': 1000.0 + i, 'rt': 1000.0 + i, 'cpu': 30.0})
        log.write({'k': 'net', 't': 1000.0 + i, 'if': {'wlan0': [1000 * i, 5000 * i]}})
        log.write({'k': 'bar', 't': 1000.0 + i, 'd': {'front': [0.301 - 0.002 * i, 0.0],
                                                      'rear': [0.5, 180.0]}})
    log.write({'k': 'tf', 't': 1000.0, 'parent': 'map', 'child': 'odom', 'x': 0.02, 'y': 0.0,
               'yaw': 0.0})
    log.write({'k': 'tf', 't': 1060.0, 'parent': 'map', 'child': 'odom', 'x': 0.05, 'y': 0.04,
               'yaw': 0.01})
    log.close()
    cfg = {'tracer': {'name': 'V35', 'markers_glob': 'last_cbf_map_markers.json',
                      'marker_map': {'contour_ns': 'contours', 'centroid_ns': 'centroids',
                                     'centroid_id_offset': -1000}},
           'slam': {'name': 'FakeSLAM', 'grid_glob': 'last_map.yaml',
                    'state_globs': ['*.pbstream'], 'tf_pair': ['map', 'odom']},
           'grid_resolutions': [0.05, 0.01], 'bytes_per_cell': 1,
           'map_topics': {'slam': ['/map'], 'tracer': ['/cbf_map_markers']},
           'process_roles': {'slam': ['slam']}, 'barrier': {'d_safe': 0.20},
           'truth': 'truth.yaml', 'accuracy': {'match_radius': 0.3, 'grid_window_margin': 0.1},
           'swarm': {'robots': [1, 4]}}
    cpath = os.path.join(tmp, 'analysis.yaml')
    with open(cpath, 'w') as f:
        yaml.safe_dump(cfg, f)
    return run, cpath


def test_analysis(tmp):
    run, cpath = make_run(tmp)
    out = subprocess.run([sys.executable, os.path.join(HERE, 'analyze_run.py'), run,
                          '--config', cpath], capture_output=True, text=True)
    check('analyze_run exits 0', out.returncode == 0, out.stderr[-600:])
    if out.returncode != 0:
        return run
    with open(os.path.join(run, 'analysis', 'results.json')) as f:
        res = json.load(f)
    st = res['storage']
    m = ar.load_tracer_map(run, {'markers_glob': 'last_cbf_map_markers.json'})[0]
    check('storage: tracer bytes = compact JSON of the rebuilt map',
          st['tracer']['bytes_json'] == mc.compact_json_bytes(m))
    check('storage: K = outline + centroid + room points',
          st['tracer']['points_total'] == 160 + 1 + 5, str(st['tracer']['points_total']))
    check('storage: SLAM grid 60 x 80 = 4800 B', st['slam']['grid']['cells_bytes'] == 4800)
    check('storage: SLAM state file size', st['slam']['state_bytes_total'] == 12345)
    b = res['bandwidth']['/map']
    check('bandwidth: /map 13 msgs, 260000 B, 4333 B/s',
          b['msgs'] == 13 and b['bytes_total'] == 260000 and abs(b['bytes_per_s'] - 260000 / 60)
          < 1e-6, str(b))
    check('bandwidth: tracer total 18000 B',
          res['bandwidth']['/cbf_map_markers']['bytes_total'] == 18000)
    c = res['compute']['laptop:slam']['cpu_percent']
    check('compute: SLAM CPU mean ~41 %', abs(c['mean'] - 41.0) < 0.1, str(c))
    n = res['network']['laptop:wlan0']
    check('network: 1000 B/s sent, 5000 B/s received',
          abs(n['sent_B_per_s'] - 1000) < 1e-6 and abs(n['recv_B_per_s'] - 5000) < 1e-6)
    fb = res['barrier']['front']
    check('barrier: front D_min 0.181 m, h < 0 in the last scans',
          abs(fb['D_min_m'] - 0.181) < 1e-9 and fb['scans_h_negative'] == 10, str(fb))
    d = res['odometry_drift_seen_by_slam']
    check('drift: 5 cm from map->odom change', abs(d['cm'] - 5.0) < 1e-6, str(d))
    acc = res['accuracy'][0]
    check('accuracy: tracer centre 1.0 cm off (traced 1 cm right)',
          abs(acc['tracer']['centre_error_cm'] - 1.0) < 1e-6, str(acc['tracer']))
    check('accuracy: tracer box size ~0.2 m', abs(acc['tracer']['w_error_cm']) < 1.5 and
          abs(acc['tracer']['h_error_cm']) < 1.5, str(acc['tracer']))
    check('accuracy: SLAM grid centre within half a cell after map->odom alignment',
          acc['slam']['centre_error_cm'] < 2.5, str(acc['slam']))
    sw = res['swarm']['rows']
    check('swarm: 4 robots = 4 x 20000 B / 5 s', abs(sw[1]['slam_B_per_s'] - 16000) < 1e-6)
    for fig in ('storage', 'map_bytes_over_time', 'cpu_over_time', 'barrier', 'overlay'):
        check(f'figure {fig}.png written',
              os.path.exists(os.path.join(run, 'analysis', 'figures', fig + '.png')))
    return run


def test_summary(tmp, run):
    run2 = os.path.join(tmp, 'run02')
    shutil.copytree(run, run2)
    out = subprocess.run([sys.executable, os.path.join(HERE, 'summarize_runs.py'), run, run2,
                          '-o', tmp], capture_output=True, text=True)
    check('summarize_runs exits 0', out.returncode == 0, out.stderr[-400:])
    for ext in ('md', 'csv', 'tex'):
        check(f'summary_table.{ext} written',
              os.path.exists(os.path.join(tmp, f'summary_table.{ext}')))
    with open(os.path.join(tmp, 'summary_table.md')) as f:
        txt = f.read()
    check('summary: n = 2 runs reported', '| 2 |' in txt)


def main():
    tmp = tempfile.mkdtemp(prefix='icc2027_test_')
    try:
        test_grid_roundtrip(tmp)
        test_scan_dmin()
        test_markers_and_parts()
        test_sdf(tmp)
        run = test_analysis(tmp)
        test_summary(tmp, run)
        if '--keep' in sys.argv:
            print('kept', tmp)
    finally:
        if '--keep' not in sys.argv:
            shutil.rmtree(tmp, ignore_errors=True)
    print(f'\n{len(FAILS)} failed' if FAILS else '\nall passed')
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
