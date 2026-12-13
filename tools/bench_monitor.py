#!/usr/bin/env python3
"""Record what a run costs: message sizes on chosen topics, CPU and memory per process,
network traffic, and (optionally) the barrier distance from /scan.

It only subscribes; it never publishes, so it cannot change what the robot does.
Run one monitor on each machine whose processes you want to measure (the Pi for the
tracer, the laptop for SLAM), each with its own config file:

    source /opt/ros/humble/setup.bash
    python3 icc2027/tools/bench_monitor.py --config icc2027/config/e1_laptop.yaml \
        --out results/e1/run01

Ctrl+C (or SIGTERM) closes the log and writes, into --out:
    monitor_<label>_<time>.jsonl.gz   every record (see below)
    summary_<label>.json              per-topic totals and per-process CPU / memory
    last_<topic>.cdr                  the last message of each topic with keep_last: true
    last_<topic>.pgm / .yaml          ... decoded, for nav_msgs/OccupancyGrid
    last_<topic>.json                 ... decoded, for MarkerArray (plain markers) or String

Records (one JSON object per line; t = wall-clock seconds, rt = ROS time):
    meta  host, label, config
    msg   topic, n (serialized CDR bytes: what goes over DDS, without RTPS headers)
    proc  p = [[label, pid, cpu %, rss MB, threads], ...]   (100 % = one full core)
    sys   cpu % (all cores), mem MB used, load average, rt
    net   bytes sent / received per interface (cumulative)
    tf    parent, child, x, y, yaw   (throttled)
    bar   d = {point: [D, psi_deg]}  smallest distance per look-ahead point
    tw    topic, v, w                (Twist values, for intervention rates)

Every setting is in the YAML config; see icc2027/config/*.yaml.
"""

import argparse
import functools
import json
import os
import signal
import socket
import sys
import time

import yaml

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import monitor_core as mc  # noqa: E402


def safe_name(topic):
    return topic.strip('/').replace('/', '_') or 'root'


class BenchMonitor(Node):

    def __init__(self, cfg, out_dir, label):
        super().__init__('icc_bench_monitor_' + safe_name(label).replace('-', '_'))
        self.cfg = cfg
        self.out = out_dir
        self.label = label
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.log = mc.JsonlWriter(os.path.join(out_dir, f'monitor_{label}_{stamp}.jsonl.gz'))
        self.log.write({'k': 'meta', 't': time.time(), 'host': socket.gethostname(),
                        'label': label, 'config': cfg})

        self.topics = {t['name']: t for t in cfg.get('topics', [])}
        self.subs = {}
        self.totals = {name: [0, 0, None, None] for name in self.topics}   # msgs, bytes, t0, t1
        self.last = {}                                                     # name -> (t, raw, type)
        self.types = {}

        # processes, system, network
        self.procs = None
        try:
            import psutil
            self._psutil = psutil
            if cfg.get('processes'):
                self.procs = mc.ProcSampler(cfg['processes'])
            psutil.cpu_percent(None)
        except ImportError:
            self._psutil = None
            self.get_logger().warn('psutil not installed: no CPU / memory / network records '
                                   '(sudo apt install python3-psutil)')
        self.proc_rows = {}            # label -> list of (cpu, rss)
        self.ifaces = cfg.get('net_interfaces', [])

        # optional typed subscriptions
        bar = cfg.get('barrier') or {}
        if bar.get('enabled'):
            self.create_subscription(get_message('sensor_msgs/msg/LaserScan'),
                                     bar.get('scan_topic', '/scan'), self._on_scan,
                                     qos_profile_sensor_data)
        self.bar = bar
        tfc = cfg.get('tf') or {}
        self.tf_pairs = [tuple(p) for p in tfc.get('pairs', [])]
        self.tf_period = float(tfc.get('period', 0.5))
        self.tf_last_t = {}
        self.tf_last = {}
        if self.tf_pairs:
            tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(get_message('tf2_msgs/msg/TFMessage'), '/tf',
                                     self._on_tf, tf_qos)
        self.twist_pending = list(cfg.get('twist_values', []))

        self.create_timer(1.0, self._discover)
        self.create_timer(float(cfg.get('sample_period', 1.0)), self._sample)
        self._discover()
        self.get_logger().info(f'logging to {self.log.path}')

    # -- topics ------------------------------------------------------------------------------

    def _qos_for(self, name, tcfg):
        rel = tcfg.get('reliability', 'auto')
        if rel == 'auto':
            infos = self.get_publishers_info_by_topic(name)
            best_effort = any(i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                              for i in infos)
            rel = 'best_effort' if best_effort else 'reliable'
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=int(tcfg.get('depth', 50)),
                          reliability=(ReliabilityPolicy.BEST_EFFORT if rel == 'best_effort'
                                       else ReliabilityPolicy.RELIABLE),
                          durability=DurabilityPolicy.VOLATILE)

    def _discover(self):
        known = dict(self.get_topic_names_and_types())
        for name, tcfg in self.topics.items():
            if name in self.subs:
                continue
            tname = tcfg.get('type') or (known.get(name) or [None])[0]
            if tname is None:
                continue
            if tcfg.get('reliability', 'auto') == 'auto' and \
                    not self.get_publishers_info_by_topic(name):
                continue                    # wait for a publisher, so auto QoS can match it
            cls = get_message(tname)
            self.types[name] = (tname, cls)
            self.subs[name] = self.create_subscription(
                cls, name, functools.partial(self._on_raw, name), self._qos_for(name, tcfg),
                raw=True)
            self.get_logger().info(f'subscribed {name} [{tname}]')
        for name in list(self.twist_pending):
            if name in known and self.get_publishers_info_by_topic(name):
                self.create_subscription(get_message('geometry_msgs/msg/Twist'), name,
                                         functools.partial(self._on_twist, name),
                                         self._qos_for(name, {}))
                self.twist_pending.remove(name)

    def _on_raw(self, name, data):
        t = time.time()
        n = len(data)
        self.log.write({'k': 'msg', 't': round(t, 4), 'topic': name, 'n': n})
        tot = self.totals[name]
        tot[0] += 1
        tot[1] += n
        tot[2] = t if tot[2] is None else tot[2]
        tot[3] = t
        if self.topics[name].get('keep_last'):
            self.last[name] = (t, bytes(data))

    def _on_twist(self, name, msg):
        self.log.write({'k': 'tw', 't': round(time.time(), 4), 'topic': name,
                        'v': round(msg.linear.x, 4), 'w': round(msg.angular.z, 4)})

    def _on_scan(self, msg):
        d = mc.scan_dmin(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                         msg.range_max, float(self.bar.get('laser_x', 0.0)),
                         self.bar.get('points', []))
        self.log.write({'k': 'bar', 't': round(time.time(), 4), 'd': d})

    def _on_tf(self, msg):
        t = time.time()
        for tr in msg.transforms:
            key = (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))
            if key not in self.tf_pairs:
                continue
            q = tr.transform.rotation
            rec = {'k': 'tf', 't': round(t, 4), 'parent': key[0], 'child': key[1],
                   'x': round(tr.transform.translation.x, 5),
                   'y': round(tr.transform.translation.y, 5),
                   'yaw': round(mc.yaw_from_quat(q.x, q.y, q.z, q.w), 6)}
            self.tf_last[key] = rec
            if t - self.tf_last_t.get(key, 0.0) >= self.tf_period:
                self.tf_last_t[key] = t
                self.log.write(rec)

    # -- periodic samples --------------------------------------------------------------------

    def _sample(self):
        t = round(time.time(), 3)
        rt = round(self.get_clock().now().nanoseconds * 1e-9, 3)
        ps = self._psutil
        if self.procs is not None:
            rows = self.procs.sample()
            self.log.write({'k': 'proc', 't': t, 'p': rows})
            for r in rows:
                self.proc_rows.setdefault(r[0], []).append((r[2], r[3]))
        if ps is not None:
            vm = ps.virtual_memory()
            self.log.write({'k': 'sys', 't': t, 'rt': rt, 'cpu': ps.cpu_percent(None),
                            'ncpu': ps.cpu_count(), 'mem_mb': round(vm.used / 2 ** 20, 1),
                            'load1': round(os.getloadavg()[0], 2)})
            if self.ifaces:
                io = ps.net_io_counters(pernic=True)
                self.log.write({'k': 'net', 't': t, 'if': {
                    i: [io[i].bytes_sent, io[i].bytes_recv] for i in self.ifaces if i in io}})
        else:
            self.log.write({'k': 'sys', 't': t, 'rt': rt})

    # -- shutdown ----------------------------------------------------------------------------

    def close(self):
        for key, rec in self.tf_last.items():
            self.log.write(dict(rec, last=True))
        summary = {'label': self.label, 'host': socket.gethostname(), 'topics': {},
                   'processes': {}, 'files': {}}
        for name, (n, b, t0, t1) in self.totals.items():
            dur = (t1 - t0) if (t0 is not None and t1 > t0) else None
            summary['topics'][name] = {'msgs': n, 'bytes': b,
                                       'bytes_per_s': (b / dur) if dur else None,
                                       'hz': ((n - 1) / dur) if dur else None}
        for label, rows in self.proc_rows.items():
            summary['processes'][label] = {'cpu_percent': mc.stats([r[0] for r in rows]),
                                           'rss_mb': mc.stats([r[1] for r in rows])}
        for name, (t, raw) in self.last.items():
            base = os.path.join(self.out, 'last_' + safe_name(name))
            with open(base + '.cdr', 'wb') as f:
                f.write(raw)
            files = {'cdr_bytes': len(raw)}
            tname, cls = self.types[name]
            try:
                msg = deserialize_message(raw, cls)
                files.update(self._decode(base, tname, msg))
            except Exception as e:  # keep the raw file even if decoding fails
                files['decode_error'] = repr(e)
            summary['files'][name] = files
        with open(os.path.join(self.out, f'summary_{self.label}.json'), 'w') as f:
            json.dump(summary, f, indent=1)
        self.log.close()

    def _decode(self, base, tname, msg):
        if tname == 'nav_msgs/msg/OccupancyGrid':
            i = msg.info
            q = i.origin.orientation
            return {'grid': mc.save_grid(base, i.width, i.height, i.resolution,
                                         [i.origin.position.x, i.origin.position.y,
                                          mc.yaw_from_quat(q.x, q.y, q.z, q.w)],
                                         list(msg.data))}
        if tname == 'visualization_msgs/msg/MarkerArray':
            ms = [{'ns': m.ns, 'id': m.id, 'type': m.type, 'action': m.action,
                   'frame': m.header.frame_id,
                   'pos': [m.pose.position.x, m.pose.position.y],
                   'points': [[p.x, p.y] for p in m.points]} for m in msg.markers]
            with open(base + '.json', 'w') as f:
                json.dump({'markers': ms}, f, separators=(',', ':'))
            return {'markers': len(ms)}
        if tname == 'std_msgs/msg/String':
            with open(base + '.json', 'w') as f:
                f.write(msg.data)
            return {'string_bytes': len(msg.data.encode())}
        return {}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--config', required=True, help='monitor YAML (icc2027/config/*.yaml)')
    ap.add_argument('--out', required=True, help='run folder, e.g. results/e1/run01')
    ap.add_argument('--label', default=None, help='overrides "label" in the config')
    a, ros_args = ap.parse_known_args()
    with open(a.config) as f:
        cfg = yaml.safe_load(f)
    label = a.label or cfg.get('label') or socket.gethostname()
    os.makedirs(a.out, exist_ok=True)

    def on_term(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_term)
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = BenchMonitor(cfg, a.out, label)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        print(f'[bench_monitor] wrote {node.log.path} and summary_{label}.json in {a.out}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
