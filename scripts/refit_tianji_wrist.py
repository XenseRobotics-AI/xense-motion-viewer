"""Refit Wuji wrist mating surfaces from the pinned URDF's collision meshes (NumPy, SciPy)."""
import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / 'src/xense_motion_viewer/assets/stations/tianji-wuji/collision.json'
URDF = Path('assets/assemblies/humanoid-tianji-m6ccs/urdf/humanoid-tianji-m6ccs-wujihand2.urdf')


def wrist_cells(frame, mesh, padding, clipped_points, padded_convex):
    # Cut at the inner fork faces/seat of Link5 and across the neck of Link7.
    # The Link5 fork is mirrored about Y. Planes below are in source STL mm.
    if frame.startswith('Joint5'):
        mirror = 1 if frame.endswith('_L') else -1
        planes = ([-24, 0, 24], [y * mirror for y in (-39, -24, 0, 24, 40)], [-94, -62, -42, -21, 0])
    else:
        planes = ([0], [-90, -75, -70, -65, -60, -55, -50, -45, -40, 0], [-45, 0, 45])
    edges = [np.r_[-np.inf, np.sort(cuts) * .001, np.inf] for cuts in planes]
    for cell in np.ndindex(*(len(axis) - 1 for axis in edges)):
        lo = np.array([axis[i] for axis, i in zip(edges, cell, strict=True)])
        hi = np.array([axis[i + 1] for axis, i in zip(edges, cell, strict=True)])
        points = clipped_points(mesh, lo, hi)
        if len(points):
            # Give planar fragments a 3D seed. The fitter proves every clipped
            # triangle fragment plus its padding fits within the output hull.
            seed = points.mean(axis=0) + 1e-5 * np.vstack((np.eye(3), -np.eye(3)))
            yield padded_convex(np.vstack((points, seed)), padding=padding, max_planes=36)


def refit(description):
    sys.path.insert(0, str(description / 'scripts'))
    from lib.elite_collision_fit import clipped_points, padded_convex, triangles

    original = PROFILE.read_text()
    profile = json.loads(original)
    urdf = description / URDF
    if hashlib.sha256(urdf.read_bytes()).hexdigest() != profile['urdf_sha256']:
        raise ValueError(f'Profile does not match {urdf}')
    robot = ET.parse(urdf)
    frames = {f'Joint{i}_{s}' for i in (5, 7) for s in ('L', 'R')}
    shapes = []
    fitted = set()
    for shape in profile['shapes']:
        frame = shape['frame']
        if frame not in frames or not shape.get('internal_pair_only'):
            shapes.append(shape)
        elif frame not in fitted:
            link = robot.find(f'joint[@name="{frame}"]/child').attrib['link']
            mesh = robot.find(f'link[@name="{link}"]/collision/geometry/mesh')
            path = (urdf.parent / mesh.attrib['filename']).resolve()
            if hashlib.sha256(path.read_bytes()).hexdigest() != profile['sources'][path.relative_to(description).as_posix()]:
                raise ValueError(f'Profile source hash differs for {path}')
            surface = triangles(path) * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            for i, hull in enumerate(wrist_cells(frame, surface, profile['bearing_padding_m'], clipped_points, padded_convex)):
                shapes.append(dict(hull, group=shape['group'], frame=frame, internal_pair_only=True,
                                   name=f'{link}/0/bearing/{i}', xyz=shape['xyz'], rpy=shape['rpy']))
            fitted.add(frame)
    if fitted != frames:
        raise ValueError('Expected two mating surfaces for each wrist')
    # Keep upstream metadata, exclusions and finger-monitor geometry verbatim.
    before, tail = original.split('  "shapes": [\n', 1)
    _, after = tail.split('\n  ],', 1)
    content = ',\n'.join('    ' + json.dumps(s, separators=(',', ':'), allow_nan=False) for s in shapes)
    return before + '  "shapes": [\n' + content + '\n  ],' + after


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--description', type=Path, default=ROOT / 'third_party/xense-description')
    args = parser.parse_args()
    PROFILE.write_text(refit(args.description.resolve()))
