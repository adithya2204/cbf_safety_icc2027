#!/usr/bin/env python3
"""Write a ground-truth file (icc2027 truth YAML) from a Gazebo SDF model or world.

Every <link> with a cylinder collision becomes a circle object, every box collision a
rectangle (walls included, use --kinds to choose). Poses are composed model -> link ->
collision in the plane (x, y, yaw); roll and pitch are ignored.

    SDF=$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models
    SDF=$SDF/turtlebot3_world/model.sdf
    python3 gazebo_truth.py $SDF --start 0 0 0 --kinds circle \
        -o icc2027/config/truth_tb3_world.yaml

--start is the pose of the odometry origin in the world frame (x, y in m, yaw in deg): the
frame the tracer's map is written in. In TurtleBot3's Gazebo setup /odom is reported in world
coordinates, so this is 0 0 0 there, not the spawn pose (E2 run 1, 14 Dec 2026). On the real
robot the odometry origin is where the robot started.
Repeated link names (the TurtleBot3 world names every pillar "symbol") are numbered.
"""

import argparse
import math
import xml.etree.ElementTree as ET

import yaml


def parse_pose(el):
    if el is None or not (el.text or '').strip():
        return (0.0, 0.0, 0.0)
    v = [float(x) for x in el.text.split()]
    v += [0.0] * (6 - len(v))
    return (v[0], v[1], v[5])


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def objects_from_sdf(path, kinds=('circle', 'rect'), model_pose=(0.0, 0.0, 0.0)):
    root = ET.parse(path).getroot()
    out = []
    for model in root.iter('model'):
        mp = compose(model_pose, parse_pose(model.find('pose')))
        for link in model.findall('link'):
            lp = compose(mp, parse_pose(link.find('pose')))
            for col in link.findall('collision'):
                cp = compose(lp, parse_pose(col.find('pose')))
                geo = col.find('geometry')
                if geo is None:
                    continue
                cyl, box = geo.find('cylinder'), geo.find('box')
                name = link.get('name', '')
                if cyl is not None and 'circle' in kinds:
                    r = float(cyl.find('radius').text)
                    out.append({'name': name, 'kind': 'circle', 'x': round(cp[0], 4),
                                'y': round(cp[1], 4), 'r': r})
                elif box is not None and 'rect' in kinds:
                    sx, sy = [float(v) for v in box.find('size').text.split()[:2]]
                    out.append({'name': name, 'kind': 'rect', 'x': round(cp[0], 4),
                                'y': round(cp[1], 4), 'w': sx, 'h': sy,
                                'yaw_deg': round(math.degrees(cp[2]), 3)})
    return unique_names(out)


def unique_names(objs):
    """Number repeated names (name_1, name_2, ...) so every object can be told apart."""
    counts = {}
    for o in objs:
        counts[o['name']] = counts.get(o['name'], 0) + 1
    seen = {}
    for o in objs:
        if counts[o['name']] > 1:
            seen[o['name']] = seen.get(o['name'], 0) + 1
            o['name'] = f"{o['name']}_{seen[o['name']]} ({o['x']:+.2f}, {o['y']:+.2f})"
    return objs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('sdf')
    ap.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'),
                    required=True,
                    help='odometry origin in the world frame (TurtleBot3 Gazebo: 0 0 0)')
    ap.add_argument('--kinds', nargs='+', default=['circle'], choices=['circle', 'rect'])
    ap.add_argument('--model-pose', nargs=3, type=float, default=[0.0, 0.0, 0.0],
                    metavar=('X', 'Y', 'YAW_DEG'), help='pose of the model in the world')
    ap.add_argument('-o', '--out', required=True)
    a = ap.parse_args()
    mp = (a.model_pose[0], a.model_pose[1], math.radians(a.model_pose[2]))
    objs = objects_from_sdf(a.sdf, a.kinds, mp)
    doc = {'frame': 'world', 'units': 'm', 'source': a.sdf,
           'start_pose': [a.start[0], a.start[1], a.start[2]], 'objects': objs}
    with open(a.out, 'w') as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    print(f'{len(objs)} objects -> {a.out}')


if __name__ == '__main__':
    main()
