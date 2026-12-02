"""Refit Wuji shoulder and wrist mating surfaces from the pinned URDF's collision meshes (NumPy, SciPy)."""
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


def fit_cell(points, padding, max_planes, padded_convex):
    # A tiny 3D seed gives planar fragments an interior. The description fitter
    # verifies every complete clipped polygon plus its Euclidean padding.
    seed = points.mean(axis=0) + 1e-5 * np.vstack((np.eye(3), -np.eye(3)))
    return padded_convex(np.vstack((points, seed)), padding=padding, max_planes=max_planes)


def wrist_cells(frame, mesh, padding, clipped_points, padded_convex):
    # Coordinates are in source STL millimetres. Retain the fine calibrated
    # cells on the fork seat, the inner fork faces and the taper of the neck.
    fork = frame.startswith('Joint5')
    if fork:
        mirror = 1 if frame.endswith('_L') else -1
        planes = ([-24, 0, 24], [y * mirror for y in (-39, -24, 0, 24, 40)], [-94, -62, -42, -21, 0])
    else:
        planes = ([0], [-90, -75, -70, -65, -60, -55, -50, -45, -40, 0], [-45, 0, 45])
    edges = [np.r_[-np.inf, np.sort(cuts) * .001, np.inf] for cuts in planes]
    for cell in np.ndindex(*(len(axis) - 1 for axis in edges)):
        lo = np.array([axis[i] for axis, i in zip(edges, cell, strict=True)])
        hi = np.array([axis[i + 1] for axis, i in zip(edges, cell, strict=True)])
        points = clipped_points(mesh, lo, hi)
        if not len(points):
            continue
        x, y, z = cell
        key = cell
        if fork and hi[2] <= -.062:
            # The shaft below the seat retains separate centre and outer cheeks.
            key = ('shaft', y == 0, y == 5)
        elif fork and lo[2] >= 0 and (hi[0] <= -.024 or lo[0] >= .024):
            key = ('outer fork tip', x, y >= 3)
        elif not fork and hi[1] <= -.075:
            key = ('flange',)
        elif not fork and hi[1] <= -.065:
            key = ('flange taper', z >= 2)
        yield key, fit_cell(points, padding, 36, padded_convex)


def shoulder_cells(mesh, padding, padded_convex):
    # The source shoulder profile fits whole triangles in 50 mm centroid bins.
    # Retain both bearing discs and the original cells at the mouth of the
    # fixed collar (50..100 mm along the positive local Y axis).
    cells, membership = np.unique(np.floor(mesh.mean(axis=1) / .05).astype(int),
                                  axis=0, return_inverse=True)
    for index, (x, y, z) in enumerate(cells):
        points = np.unique(mesh[membership == index].reshape(-1, 3), axis=0)
        key = (x, y, z) if y == 1 else ('disc', x // 2, y, z >= 0)
        yield key, fit_cell(points, padding, 24, padded_convex)


def enclose_cells(hulls):
    from scipy.spatial import ConvexHull
    from lib.elite_collision_fit import verify_convex_coverage

    if len(hulls) == 1:
        return hulls[0]
    original = np.vstack([h['vertices'] for h in hulls])
    # Snap coplanar CAD seams to a micrometre grid before triangulation.
    # Expand the result against the UNSNAPPED support in every face normal.
    points = np.unique(original.round(6), axis=0)
    points = points[ConvexHull(points).vertices]
    hull = ConvexHull(points)
    normals = hull.equations[:, :3]
    centre = points.mean(axis=0)
    offsets = -(normals @ centre + hull.equations[:, 3])
    support = (normals @ (original - centre).T).max(axis=1)
    if (offsets <= 0).any() or len(points) > 256:
        raise ValueError('Invalid merged bearing hull for RoboGuard')
    scale = max(1., (support / offsets).max()) + 1e-11
    vertices = centre + scale * (points - centre)
    faces = []
    for face, normal in zip(hull.simplices, normals, strict=True):
        a, b, c = points[face]
        if np.dot(np.cross(b - a, c - a), normal) < 0:
            face = face[[0, 2, 1]]
        faces.append(np.roll(face, -int(np.argmin(face))).tolist())
    merged = dict(hulls[0], vertices=vertices.tolist(), faces=sorted(faces))
    # A convex polytope that contains every old vertex contains every old
    # solid, including its CAD padding, at every robot configuration.
    verify_convex_coverage(original, merged, padding=0.)
    return merged


def refit(description):
    sys.path.insert(0, str(description / 'scripts'))
    from lib.elite_collision_fit import clipped_points, padded_convex, triangles

    original = PROFILE.read_text()
    profile = json.loads(original)
    urdf = description / URDF
    if hashlib.sha256(urdf.read_bytes()).hexdigest() != profile['urdf_sha256']:
        raise ValueError(f'Profile does not match {urdf}')
    robot = ET.parse(urdf)
    frames = {f'Joint{i}_{s}' for i in (2, 5, 7) for s in ('L', 'R')}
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
            padding = profile['bearing_padding_m']
            if frame.startswith('Joint2'):
                cells = shoulder_cells(surface, padding, padded_convex)
            else:
                cells = wrist_cells(frame, surface, padding, clipped_points, padded_convex)
            groups = {}
            for key, hull in cells:
                groups.setdefault(key, []).append(hull)
            for i, group in enumerate(groups.values()):
                hull = enclose_cells(group)
                shapes.append(dict(hull, group=shape['group'], frame=frame, internal_pair_only=True,
                                   name=f'{link}/0/bearing/{i}', xyz=shape['xyz'], rpy=shape['rpy']))
            fitted.add(frame)
    if fitted != frames:
        raise ValueError('Expected one shoulder and two wrist mating surfaces per arm')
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
