#!/usr/bin/env python3
"""Moves a lanelet2 map (.osm) to a new origin and rotates/places it in local coordinates.

Every node is converted to local metres around the old origin (local tangent plane,
same as GeographicLib LocalCartesian used by the planners), rotated about the map's centroid,
shifted so the centre of its bounding box lands on --center, and converted back to
latitude/longitude around the new origin. All tags are kept unchanged.

Use it to line a map up with a simulation world: afterwards the map's local coordinates
(around the new origin) equal the simulation's world coordinates. Optionally, a goal list
(lines "lat,lon,name", as read by the adp_gui) is moved the same way.

Example (how demo_area.osm was made for the Webots parkplatz world, with the original
map's origin in place of OLD_LAT OLD_LON):

    python3 scripts/relocate_map.py original.osm maps/demo_area.osm \\
        --old-origin OLD_LAT OLD_LON --new-origin 34.3446384 162.0511251 \\
        --rotation -145.5 --center -14.5 0.0

Note: adp_gui splits "lat:..-lon:.." at the first minus sign, so goals with a negative
latitude or longitude can't be selected there. Use a new origin with positive values.

Needs: pip install pygeodesy numpy
"""
import argparse
import math
import re

import numpy as np
from pygeodesy.ltp import LocalCartesian

NODE_RE = re.compile(r"lat=(['\"])([-0-9.]+)\1 lon=(['\"])([-0-9.]+)\3")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('input_osm')
    parser.add_argument('output_osm')
    parser.add_argument('--old-origin', nargs=2, type=float, required=True, metavar=('LAT', 'LON'),
                        help='origin the input map is measured from')
    parser.add_argument('--new-origin', nargs=2, type=float, required=True, metavar=('LAT', 'LON'),
                        help='origin of the output map')
    parser.add_argument('--rotation', type=float, default=0.0,
                        help='counter-clockwise rotation about the map centroid [deg]')
    parser.add_argument('--center', nargs=2, type=float, default=None, metavar=('X', 'Y'),
                        help='local position [m] of the bounding box centre after rotation '
                             '(default: keep the centroid where it is)')
    parser.add_argument('--goals', nargs=2, default=None, metavar=('IN_CSV', 'OUT_CSV'),
                        help='also move a goal list (lat,lon,name per line)')
    args = parser.parse_args()

    old = LocalCartesian(args.old_origin[0], args.old_origin[1], 0.0)
    new = LocalCartesian(args.new_origin[0], args.new_origin[1], 0.0)

    text = open(args.input_osm, encoding='utf-8').read()
    points = np.array([[p.x, p.y] for p in
                       (old.forward(float(m[1]), float(m[3]), 0.0) for m in NODE_RE.findall(text))])
    centroid = points.mean(axis=0)
    t = math.radians(args.rotation)
    rot = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    rotated = (points - centroid) @ rot.T
    if args.center is None:
        shift = centroid
    else:
        shift = np.array(args.center) - (rotated.min(axis=0) + rotated.max(axis=0)) / 2

    def transform(lat, lon):
        p = old.forward(lat, lon, 0.0)
        q = (np.array([p.x, p.y]) - centroid) @ rot.T + shift
        g = new.reverse(q[0], q[1], 0.0)
        return g.lat, g.lon, q

    def replace_node(match):
        lat, lon, _ = transform(float(match.group(2)), float(match.group(4)))
        quote = match.group(1)
        return f"lat={quote}{lat:.11f}{quote} lon={quote}{lon:.11f}{quote}"

    open(args.output_osm, 'w', encoding='utf-8').write(NODE_RE.sub(replace_node, text))
    moved = (rotated + shift)
    print(f'{len(points)} nodes, local bounding box x {moved[:, 0].min():.1f}..{moved[:, 0].max():.1f} '
          f'y {moved[:, 1].min():.1f}..{moved[:, 1].max():.1f} m')

    if args.goals:
        with open(args.goals[0], encoding='utf-8') as fin, open(args.goals[1], 'w', encoding='utf-8') as fout:
            for line in fin:
                if not line.strip():
                    continue
                lat, lon, name = line.strip().split(',', 2)
                new_lat, new_lon, q = transform(float(lat), float(lon))
                fout.write(f'{new_lat:.11f},{new_lon:.11f},{name}\n')
                print(f'goal {name}: local x={q[0]:.1f} y={q[1]:.1f}')


if __name__ == '__main__':
    main()
