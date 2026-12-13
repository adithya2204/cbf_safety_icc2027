"""Pure helpers for bench_monitor.py and the analysis scripts (no ROS imports).

Everything here works on plain Python or NumPy data, so it can be tested
without ROS (see test_icc_tools.py). bench_monitor.py converts ROS messages to
these plain forms and calls the functions below.
"""

import gzip
import json
import math
import os

import numpy as np


# ---------------------------------------------------------------------------
# Log file: one JSON object per line, gzip-compressed
# ---------------------------------------------------------------------------

class JsonlWriter:
    """Append-only gzip JSONL log. Flushes every `flush_every` records."""

    def __init__(self, path, flush_every=50):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.path = path
        self._f = gzip.open(path, 'wt')
        self._n = 0
        self._flush_every = int(flush_every)

    def write(self, rec):
        self._f.write(json.dumps(rec, separators=(',', ':')) + '\n')
        self._n += 1
        if self._n % self._flush_every == 0:
            self._f.flush()

    def close(self):
        if self._f is not None:
            self._f.close()
            self._f = None


def read_jsonl(path):
    """Read a JSONL file written by JsonlWriter. A truncated last line is skipped."""
    out = []
    opener = gzip.open if path.endswith('.gz') else open
    with opener(path, 'rt') as f:
        try:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    out.append(json.loads(line))
                except json.JSONDecodeError:
                    break
        except EOFError:
            pass          # file not closed cleanly (monitor killed): keep what was read
    return out


# ---------------------------------------------------------------------------
# Summary statistics
# ---------------------------------------------------------------------------

def stats(values):
    """n, mean, min, p50, p95, max of a list of numbers (None if empty)."""
    v = np.asarray([x for x in values if x is not None], float)
    if v.size == 0:
        return None
    return {'n': int(v.size), 'mean': float(v.mean()), 'min': float(v.min()),
            'p50': float(np.percentile(v, 50)), 'p95': float(np.percentile(v, 95)),
            'max': float(v.max())}


# ---------------------------------------------------------------------------
# Processes
# ---------------------------------------------------------------------------

def match_process(cmdline, name, rules):
    """Return the label of the first rule that matches this process, else None.

    rules: list of {'label': str, 'match': [substr, ...], 'exclude': [substr, ...]}.
    A rule matches when any 'match' substring occurs in the command line or the
    process name, and no 'exclude' substring occurs in the command line.
    """
    text = (cmdline or '') + ' ' + (name or '')
    for r in rules:
        if any(s in text for s in r.get('match', [])) and \
                not any(s in (cmdline or '') for s in r.get('exclude', [])):
            return r['label']
    return None


class ProcSampler:
    """Samples CPU % (100 = one full core) and resident memory of matched processes."""

    def __init__(self, rules, own_pid=None):
        import psutil  # imported here so the rest of this module needs no psutil
        self._psutil = psutil
        self.rules = rules
        self.own_pid = own_pid if own_pid is not None else os.getpid()
        self._procs = {}          # pid -> (label, psutil.Process)

    def _rescan(self):
        ps = self._psutil
        for p in ps.process_iter(['pid', 'name', 'cmdline']):
            pid = p.info['pid']
            if pid == self.own_pid or pid in self._procs:
                continue
            cmd = ' '.join(p.info.get('cmdline') or [])
            label = match_process(cmd, p.info.get('name'), self.rules)
            if label is None:
                continue
            try:
                p.cpu_percent(None)           # prime: the first call always returns 0
                self._procs[pid] = (label, p)
            except (ps.NoSuchProcess, ps.AccessDenied):
                pass

    def sample(self):
        """List of [label, pid, cpu_percent, rss_mb, n_threads] for live matched processes."""
        ps = self._psutil
        self._rescan()
        rows, dead = [], []
        for pid, (label, p) in self._procs.items():
            try:
                with p.oneshot():
                    rows.append([label, pid, round(p.cpu_percent(None), 1),
                                 round(p.memory_info().rss / 2 ** 20, 1), p.num_threads()])
            except (ps.NoSuchProcess, ps.AccessDenied):
                dead.append(pid)
        for pid in dead:
            self._procs.pop(pid, None)
        return rows


# ---------------------------------------------------------------------------
# Occupancy grid (nav_msgs/OccupancyGrid as plain data)
# ---------------------------------------------------------------------------

def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def grid_to_image(width, height, data, occ_thresh=65, free_thresh=25):
    """OccupancyGrid data (row 0 = bottom, values -1 / 0..100) -> uint8 image, row 0 = top.

    Same trinary convention as nav2 map_saver: occupied 0 (black), free 254 (white),
    unknown 205 (grey).
    """
    g = np.asarray(data, dtype=np.int16).reshape(int(height), int(width))
    img = np.full(g.shape, 205, np.uint8)
    img[(g >= 0) & (g <= free_thresh)] = 254
    img[g >= occ_thresh] = 0
    return img[::-1].copy()


def write_pgm(path, img):
    """Binary PGM (P5), 8 bit."""
    h, w = img.shape
    with open(path, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(np.ascontiguousarray(img, np.uint8).tobytes())


def read_pgm(path):
    with open(path, 'rb') as f:
        raw = f.read()
    # header: magic, width, height, maxval, separated by whitespace (comments allowed)
    tokens, i = [], 0
    while len(tokens) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while raw[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        tokens.append(raw[i:j])
        i = j
    i += 1
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(raw[i:i + w * h], np.uint8).reshape(h, w)


def save_grid(base_path, width, height, resolution, origin_xyyaw, data,
              occ_thresh=65, free_thresh=25):
    """Write <base>.pgm and <base>.yaml (nav2 map_server format). Returns a summary dict."""
    img = grid_to_image(width, height, data, occ_thresh, free_thresh)
    write_pgm(base_path + '.pgm', img)
    meta = {'image': os.path.basename(base_path) + '.pgm', 'mode': 'trinary',
            'resolution': float(resolution),
            'origin': [float(origin_xyyaw[0]), float(origin_xyyaw[1]), float(origin_xyyaw[2])],
            'negate': 0, 'occupied_thresh': occ_thresh / 100.0,
            'free_thresh': free_thresh / 100.0}
    with open(base_path + '.yaml', 'w') as f:
        for k, v in meta.items():
            f.write(f'{k}: {json.dumps(v)}\n')
    g = np.asarray(data, np.int16)
    return {'width': int(width), 'height': int(height), 'resolution': float(resolution),
            'cells': int(g.size), 'known_cells': int((g >= 0).sum()),
            'occupied_cells': int((g >= occ_thresh).sum())}


def load_grid(yaml_path):
    """Read a map_server YAML + PGM. Returns (img row0=top, resolution, origin[x, y, yaw])."""
    meta = {}
    with open(yaml_path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                v = v.strip()
                try:
                    meta[k.strip()] = json.loads(v)
                except json.JSONDecodeError:
                    meta[k.strip()] = v
    img = read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
    return img, float(meta['resolution']), [float(x) for x in meta['origin']]


def occupied_points(img, resolution, origin, occupied_value=0):
    """World (map-frame) centres of occupied cells. Ignores the origin yaw (0 for SLAM maps)."""
    rows, cols = np.nonzero(img == occupied_value)
    h = img.shape[0]
    x = origin[0] + (cols + 0.5) * resolution
    y = origin[1] + (h - 1 - rows + 0.5) * resolution
    return np.column_stack([x, y])


# ---------------------------------------------------------------------------
# Markers -> map (V35 publishes its map only as RViz markers)
# ---------------------------------------------------------------------------

MARKER_SPHERE = 2
MARKER_LINE_STRIP = 4
MARKER_POINTS = 8
MARKER_DELETEALL = 3


def markers_to_plain(markers):
    """List of marker dicts {ns, id, type, action, frame, pos: [x, y], points: [[x, y], ...]}.

    `markers` is already plain (bench_monitor converts the ROS message).
    A DELETEALL marker clears everything before it, as in RViz.
    """
    out = []
    for m in markers:
        if m['action'] == MARKER_DELETEALL:
            out = []
            continue
        if m['action'] != 0:
            continue
        out.append(m)
    return out


def map_from_markers(markers, contour_ns='contours', centroid_ns='centroids',
                     centroid_id_offset=-1000, boundary_points_ns=None,
                     boundary_poly_ns=None, ndigits=4):
    """Rebuild a tracer map from its markers, in the style of the V57/V58 JSON map.

    Each LINE_STRIP in `contour_ns` is one traced object; a SPHERE in `centroid_ns` whose
    id equals (strip id + centroid_id_offset) is that object's centroid, which marks it as
    an object (PILLAR); strips without a centroid are boundaries (V35 draws the room
    boundary this way). Optionally, POINTS in `boundary_points_ns` and a LINE_STRIP in
    `boundary_poly_ns` give the boundary points and polygon (V58 draws them separately).
    Points are rounded to `ndigits` decimals, as the V57/V58 maps do.
    """
    def rnd(p):
        return [round(p[0], ndigits), round(p[1], ndigits)]

    cents = {m['id']: m['pos'] for m in markers
             if m['ns'] == centroid_ns and m['type'] == MARKER_SPHERE}
    objs = []
    out = {'format': 'reconstructed_from_markers'}
    for m in sorted(markers, key=lambda m: m['id']):
        if m['ns'] == contour_ns and m['type'] == MARKER_LINE_STRIP:
            c = cents.get(m['id'] + centroid_id_offset)
            objs.append({'type': 'PILLAR' if c is not None else 'BOUNDARY',
                         'centroid': None if c is None else rnd(c),
                         'contour': [rnd(p) for p in m['points']]})
        elif boundary_points_ns and m['ns'] == boundary_points_ns:
            out.setdefault('boundary_raw_pts', []).extend(rnd(p) for p in m['points'])
        elif boundary_poly_ns and m['ns'] == boundary_poly_ns:
            out['boundary_polygon'] = [rnd(p) for p in m['points']]
    out['objects'] = objs
    return out


def compact_json_bytes(obj):
    return len(json.dumps(obj, separators=(',', ':')).encode())


def gzip_bytes(b):
    return len(gzip.compress(b, 9))


# ---------------------------------------------------------------------------
# Tracer map files: sizes, counts and geometry
# ---------------------------------------------------------------------------

def tracer_map_parts(m):
    """Split a tracer map (V58 JSON or reconstructed V35) into named parts.

    Returns (parts, geometry):
      parts: {name: json-able object} so each part's size can be reported;
      geometry: {'objects': [{'centroid', 'radius', 'contour'}], 'boundary': [[x, y]...],
                 'boundary_raw': [[x, y]...]} for plotting and accuracy checks.
    """
    parts, geo = {}, {'objects': [], 'boundary': [], 'boundary_raw': []}
    if 'pillars' in m:                                   # V57 / V58 format
        prim = [{'centroid': p['centroid'], 'radius': p.get('radius')} for p in m['pillars']]
        parts['primitives (centroid, radius)'] = prim
        parts['object contours'] = [p.get('contour', []) for p in m['pillars']]
        parts['boundary polygon'] = m.get('boundary_polygon', [])
        parts['boundary raw points'] = m.get('boundary_raw_pts', [])
        for p in m['pillars']:
            geo['objects'].append({'centroid': p['centroid'], 'radius': p.get('radius'),
                                   'contour': p.get('contour', [])})
        geo['boundary'] = m.get('boundary_polygon', [])
        geo['boundary_raw'] = m.get('boundary_raw_pts', [])
    elif 'objects' in m:                                 # reconstructed from V35 markers
        objs = [o for o in m['objects'] if o['type'] == 'PILLAR']
        bnd = [o for o in m['objects'] if o['type'] != 'PILLAR']
        parts['object traces'] = [{'centroid': o['centroid'], 'contour': o['contour']}
                                  for o in objs]
        parts['boundary traces'] = [o['contour'] for o in bnd]
        for o in objs:
            geo['objects'].append({'centroid': o['centroid'], 'radius': None,
                                   'contour': o['contour']})
        for o in bnd:
            geo['boundary_raw'].extend(o['contour'])
            geo.setdefault('boundary_strips', []).append(o['contour'])
        if m.get('boundary_polygon'):
            parts['boundary polygon'] = m['boundary_polygon']
            geo['boundary'] = m['boundary_polygon']
        if m.get('boundary_raw_pts'):
            parts['boundary raw points'] = m['boundary_raw_pts']
            geo['boundary_raw'].extend(m['boundary_raw_pts'])
    else:
        raise ValueError('unknown tracer map format (expected "pillars" or "objects")')
    return parts, geo


def count_points(obj):
    """Number of [x, y] pairs anywhere inside a nested list / dict."""
    if isinstance(obj, dict):
        return sum(count_points(v) for v in obj.values())
    if isinstance(obj, list):
        if len(obj) == 2 and all(isinstance(v, (int, float)) for v in obj):
            return 1
        return sum(count_points(v) for v in obj)
    return 0


def all_xy(geo):
    pts = []
    for o in geo['objects']:
        pts.extend(o['contour'] or [])
        if o['centroid'] is not None:
            pts.append(o['centroid'])
    pts.extend(geo['boundary'])
    pts.extend(geo['boundary_raw'])
    return np.asarray(pts, float).reshape(-1, 2)


def equivalent_grid_bytes(xy, resolution, bytes_per_cell=1, padding=0.0):
    """Bytes of an occupancy grid covering the bounding box of `xy` (the paper's A_e / rho^2)."""
    if len(xy) == 0:
        return None
    lo, hi = xy.min(axis=0) - padding, xy.max(axis=0) + padding
    nx = int(math.ceil((hi[0] - lo[0]) / resolution))
    ny = int(math.ceil((hi[1] - lo[1]) / resolution))
    return {'resolution': resolution, 'nx': nx, 'ny': ny,
            'area_m2': float((hi[0] - lo[0]) * (hi[1] - lo[1])),
            'bytes': nx * ny * bytes_per_cell}


# ---------------------------------------------------------------------------
# Barrier from a scan (same geometry as the paper, eq. 3 and Sec. V-A)
# ---------------------------------------------------------------------------

def scan_dmin(ranges, angle_min, angle_increment, range_min, range_max, laser_x, points):
    """Smallest distance D from each look-ahead point to a LiDAR return in its sector.

    points: list of {'name', 'L', 'sector'[, 'laser_x']}; a point's own laser_x overrides the
    argument. Sector 'front' uses rays with |psi| <= 90 deg,
    'rear' rays with |psi| > 90 deg, 'all' every ray (psi is the ray bearing in the robot
    frame). The look-ahead point sits at (L, 0) in the robot frame, the LiDAR at
    (laser_x, 0). Returns {name: [D, psi_deg]} (None when the sector has no valid return).
    The ray order (forward or reversed) does not matter here: D depends on |psi| only.
    """
    r = np.asarray(ranges, float)
    psi = angle_min + angle_increment * np.arange(r.size)
    psi = np.arctan2(np.sin(psi), np.cos(psi))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r = np.where(ok, r, 0.0)
    out = {}
    for p in points:
        lx = float(p.get('laser_x', laser_x))
        ex = lx + r * np.cos(psi)
        ey = r * np.sin(psi)
        sec = p.get('sector', 'all')
        m = ok.copy()
        if sec == 'front':
            m &= np.abs(psi) <= math.pi / 2
        elif sec == 'rear':
            m &= np.abs(psi) > math.pi / 2
        if not m.any():
            out[p['name']] = None
            continue
        d = np.hypot(ex[m] - p['L'], ey[m])
        k = int(np.argmin(d))
        out[p['name']] = [round(float(d[k]), 4), round(math.degrees(float(psi[m][k])), 1)]
    return out


# ---------------------------------------------------------------------------
# Rigid transforms in the plane
# ---------------------------------------------------------------------------

def se2(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def apply_se2(T, xy):
    xy = np.asarray(xy, float).reshape(-1, 2)
    return xy @ T[:2, :2].T + T[:2, 2]
