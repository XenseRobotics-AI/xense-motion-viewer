"""Display kinematics only: no IK, trajectory generation, limits or actuation."""
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import tempfile
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET
import zipfile

import numpy as np

from .contracts import AttachedMesh, RobotDescription, name, transform

_VISUAL_CACHE_SCHEMA = 'v1'
_DEFAULT_VISUAL_MAX_FACES = 2000


def _visual_simplify_config() -> tuple[bool, int]:
    """Return ``(enabled, max_faces)`` for display-only visual mesh simplification."""
    raw_toggle = os.environ.get('XMV_VISUAL_SIMPLIFY', '').strip().lower()
    if raw_toggle in ('0', 'false', 'off', 'no'):
        return False, 0
    raw_limit = os.environ.get('XMV_VISUAL_MAX_FACES', '').strip()
    if raw_limit:
        try:
            limit = int(raw_limit)
            if limit > 0:
                return True, limit
        except ValueError:
            pass
    return True, _DEFAULT_VISUAL_MAX_FACES


def _visual_cache_dir() -> Path:
    xdg = os.environ.get('XDG_CACHE_HOME', '').strip()
    base = Path(xdg).expanduser() if xdg else Path.home() / '.cache'
    return base / 'xense-motion-viewer' / 'visual-meshes'


def _visual_cache_path(path: Path, scale_key: str, target_faces: int) -> Path | None:
    try:
        st = path.stat()
    except OSError:
        return None
    payload = f'{_VISUAL_CACHE_SCHEMA}|{path}|{st.st_ino}|{st.st_size}|{st.st_mtime_ns}|{scale_key}|{target_faces}'
    digest = hashlib.sha256(payload.encode('utf-8')).hexdigest()[:32]
    return _visual_cache_dir() / f'{digest}.npz'


def _read_visual_cache(cache_path: Path | None) -> tuple[np.ndarray, np.ndarray] | None:
    if cache_path is None or not cache_path.is_file():
        return None
    try:
        with np.load(cache_path, allow_pickle=False) as data:
            verts = np.asarray(data['vertices'], dtype=np.float64)
            faces = np.asarray(data['faces'], dtype=np.uint32)
        if (verts.ndim != 2 or verts.shape[1] != 3 or len(verts) == 0 or not np.isfinite(verts).all()
                or faces.ndim != 2 or faces.shape[1] != 3 or len(faces) == 0
                or int(faces.max()) >= len(verts)):
            return None
        return verts, faces
    except (OSError, ValueError, KeyError, zipfile.BadZipFile, EOFError):
        return None


def _write_visual_cache(cache_path: Path | None, vertices: np.ndarray, faces: np.ndarray) -> None:
    if cache_path is None:
        return
    tmp_path = None
    try:
        cache_path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            dir=cache_path.parent, prefix=f'.{cache_path.stem}.', suffix='.tmp', delete=False
        ) as handle:
            tmp_path = Path(handle.name)
            np.savez(handle, vertices=np.asarray(vertices, dtype=np.float64), faces=np.asarray(faces, dtype=np.uint32))
            handle.flush()
        os.replace(tmp_path, cache_path)
    except OSError:
        if tmp_path is not None:
            try:
                tmp_path.unlink(missing_ok=True)
            except OSError:
                pass


def _weld_vertices(vertices: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Merge duplicate vertices (preserving first-appearance order) and drop degenerate triangles."""
    orig_verts = np.asarray(vertices, dtype=np.float64)
    orig_faces = np.asarray(faces, dtype=np.int64)
    if len(orig_verts) == 0 or len(orig_faces) == 0:
        return orig_verts, orig_faces
    bmin = orig_verts.min(axis=0)
    diag = float(np.linalg.norm(orig_verts.max(axis=0) - bmin))
    if not np.isfinite(diag) or diag <= 0.0:
        return orig_verts, orig_faces
    tol = max(diag * 1e-6, 1e-9)
    q = np.round((orig_verts - bmin) / tol).astype(np.int64)
    q_view = np.ascontiguousarray(q).view(np.dtype((np.void, q.dtype.itemsize * 3))).ravel()
    _, first_idx, inv = np.unique(q_view, return_index=True, return_inverse=True)
    verts = orig_verts
    tris = orig_faces
    if len(first_idx) < len(orig_verts):
        order = np.argsort(first_idx)
        kept = first_idx[order]
        remap = np.empty(len(order), dtype=np.int64)
        remap[order] = np.arange(len(order), dtype=np.int64)
        inv = remap[inv]
        verts = orig_verts[kept]
        tris = inv[orig_faces]
    valid = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 2] != tris[:, 0])
    if not valid.all():
        tris = tris[valid]
    if len(tris) == 0:
        return orig_verts, orig_faces
    return verts, tris


def _cluster_cells(verts: np.ndarray, bmin: np.ndarray, cell_size: float) -> np.ndarray:
    g = np.floor((verts - bmin) / cell_size).astype(np.int64)
    if int(g.max()) < (1 << 20):
        keys = (g[:, 0] << 40) | (g[:, 1] << 20) | g[:, 2]
        _, inv = np.unique(keys, return_inverse=True)
        return inv
    gv = np.ascontiguousarray(g).view(np.dtype((np.void, g.dtype.itemsize * 3))).ravel()
    _, inv = np.unique(gv, return_inverse=True)
    return inv


def _count_clustered_faces(inv: np.ndarray, faces: np.ndarray) -> int:
    cf = inv[faces]
    valid = (cf[:, 0] != cf[:, 1]) & (cf[:, 1] != cf[:, 2]) & (cf[:, 2] != cf[:, 0])
    return int(np.count_nonzero(valid))


def _simplify_visual_mesh(vertices: np.ndarray, faces: np.ndarray, target_faces: int) -> tuple[np.ndarray, np.ndarray]:
    """Weld duplicate vertices and apply Lindstrom QEM vertex clustering when faces exceed ``target_faces``."""
    verts, tris = _weld_vertices(vertices, faces)
    if len(tris) <= target_faces or len(verts) < 4:
        return verts, tris

    bmin = verts.min(axis=0)
    bmax = verts.max(axis=0)
    diag = float(np.linalg.norm(bmax - bmin))
    if not np.isfinite(diag) or diag <= 0.0:
        return verts, tris

    v0 = verts[tris[:, 0]]
    cross = np.cross(verts[tris[:, 1]] - v0, verts[tris[:, 2]] - v0)
    double_area = np.linalg.norm(cross, axis=1)
    total_area = 0.5 * float(double_area.sum())
    if not np.isfinite(total_area) or total_area <= 0.0:
        return verts, tris

    h_est = float(np.sqrt(max(2.0 * total_area / max(target_faces, 1), 1e-18)))
    h_est = float(np.clip(h_est, diag / 2000.0, diag / 4.0))

    def eval_h(h: float):
        inv_cells = _cluster_cells(verts, bmin, h)
        return inv_cells, _count_clustered_faces(inv_cells, tris)

    best_inv, best_cnt = eval_h(h_est)
    lo_h, hi_h = h_est, h_est
    if best_cnt > target_faces:
        while best_cnt > target_faces and hi_h < diag * 0.5:
            lo_h = hi_h
            hi_h = min(hi_h * 1.8, diag * 0.5)
            inv_try, cnt_try = eval_h(hi_h)
            if abs(cnt_try - target_faces) < abs(best_cnt - target_faces):
                best_inv, best_cnt = inv_try, cnt_try
            if cnt_try <= target_faces:
                break
    elif best_cnt < target_faces * 0.75:
        while best_cnt < target_faces * 0.75 and lo_h > diag / 4000.0:
            hi_h = lo_h
            lo_h = max(lo_h / 1.8, diag / 4000.0)
            inv_try, cnt_try = eval_h(lo_h)
            if abs(cnt_try - target_faces) < abs(best_cnt - target_faces):
                best_inv, best_cnt = inv_try, cnt_try
            if cnt_try >= target_faces:
                break

    if lo_h < hi_h:
        for _ in range(5):
            mid_h = float(np.sqrt(lo_h * hi_h))
            inv_try, cnt_try = eval_h(mid_h)
            if abs(cnt_try - target_faces) < abs(best_cnt - target_faces):
                best_inv, best_cnt = inv_try, cnt_try
            if 0.85 * target_faces <= cnt_try <= 1.05 * target_faces:
                best_inv, best_cnt = inv_try, cnt_try
                break
            if cnt_try > target_faces:
                lo_h = mid_h
            else:
                hi_h = mid_h

    inv = best_inv
    n_cells = int(inv.max()) + 1

    counts = np.bincount(inv, minlength=n_cells).astype(np.float64)
    mean = np.empty((n_cells, 3), dtype=np.float64)
    for axis in range(3):
        mean[:, axis] = np.bincount(inv, weights=verts[:, axis], minlength=n_cells) / np.maximum(counts, 1.0)

    cmin = np.full((n_cells, 3), np.inf, dtype=np.float64)
    cmax = np.full((n_cells, 3), -np.inf, dtype=np.float64)
    np.minimum.at(cmin, inv, verts)
    np.maximum.at(cmax, inv, verts)

    valid_area = double_area > 1e-18
    u = np.zeros_like(cross)
    u[valid_area] = cross[valid_area] / double_area[valid_area, None]
    w = 0.5 * double_area
    v0_shifted = v0 - bmin
    d_val = np.einsum('ij,ij->i', u, v0_shifted)

    all_c = np.concatenate([inv[tris[:, 0]], inv[tris[:, 1]], inv[tris[:, 2]]])

    def acc(vals: np.ndarray) -> np.ndarray:
        return np.bincount(all_c, weights=np.concatenate([vals, vals, vals]), minlength=n_cells)

    ux, uy, uz = u[:, 0], u[:, 1], u[:, 2]
    A = np.zeros((n_cells, 3, 3), dtype=np.float64)
    A[:, 0, 0] = acc(w * ux * ux)
    A[:, 0, 1] = A[:, 1, 0] = acc(w * ux * uy)
    A[:, 0, 2] = A[:, 2, 0] = acc(w * ux * uz)
    A[:, 1, 1] = acc(w * uy * uy)
    A[:, 1, 2] = A[:, 2, 1] = acc(w * uy * uz)
    A[:, 2, 2] = acc(w * uz * uz)

    wd = w * d_val
    b = np.empty((n_cells, 3), dtype=np.float64)
    b[:, 0] = acc(wd * ux)
    b[:, 1] = acc(wd * uy)
    b[:, 2] = acc(wd * uz)

    mean_shifted = mean - bmin
    rhs = b - np.einsum('nij,nj->ni', A, mean_shifted)

    eigvals, eigvecs = np.linalg.eigh(A)
    max_eig = eigvals[:, 2:3]
    inv_eig = np.where((max_eig > 1e-18) & (eigvals > 1e-2 * max_eig), 1.0 / np.maximum(eigvals, 1e-30), 0.0)
    proj = np.einsum('nji,nj->ni', eigvecs, rhs)
    delta = np.einsum('nij,nj->ni', eigvecs, proj * inv_eig)

    new_verts = np.clip(mean + delta, cmin, cmax)

    cf = inv[tris]
    valid = (cf[:, 0] != cf[:, 1]) & (cf[:, 1] != cf[:, 2]) & (cf[:, 2] != cf[:, 0])
    cf = cf[valid]
    if len(cf) == 0:
        return verts, tris

    # Deduplicate identically oriented faces via canonical cyclic rotation.
    m0 = (cf[:, 0] < cf[:, 1]) & (cf[:, 0] < cf[:, 2])
    m1 = (~m0) & (cf[:, 1] < cf[:, 2])
    m2 = ~(m0 | m1)
    rot = np.empty_like(cf)
    rot[m0] = cf[m0]
    rot[m1] = cf[m1][:, [1, 2, 0]]
    rot[m2] = cf[m2][:, [2, 0, 1]]
    rot_view = np.ascontiguousarray(rot).view(np.dtype((np.void, rot.dtype.itemsize * 3))).ravel()
    _, uniq_f = np.unique(rot_view, return_index=True)
    cf = rot[np.sort(uniq_f)]

    nv0 = new_verts[cf[:, 0]]
    narea = np.linalg.norm(np.cross(new_verts[cf[:, 1]] - nv0, new_verts[cf[:, 2]] - nv0), axis=1)
    cf = cf[narea > 1e-15 * diag * diag]
    if len(cf) == 0:
        return verts, tris

    used, inv_used = np.unique(cf.ravel(), return_inverse=True)
    return new_verts[used], inv_used.reshape(-1, 3)


def vector(text, size, default):
    result = np.asarray(default if text is None else [float(v) for v in text.split()], dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"Expected {size} finite values")
    return result


def xyz_rpy(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    x, y, z = vector(None, 3, rpy)
    cx, cy, cz = np.cos([x, y, z])
    sx, sy, sz = np.sin([x, y, z])
    result = np.eye(4)
    result[:3, :3] = [[cz*cy, cz*sy*sx-sz*cx, cz*sy*cx+sz*sx],
                      [sz*cy, sz*sy*sx+cz*cx, sz*sy*cx-cz*sx],
                      [-sy, cy*sx, cy*cx]]
    result[:3, 3] = vector(None, 3, xyz)
    return result


def origin(element):
    if element is None:
        return np.eye(4)
    return xyz_rpy(vector(element.get('xyz'), 3, [0, 0, 0]), vector(element.get('rpy'), 3, [0, 0, 0]))


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    mimic: tuple[str, float, float] | None

    def placement(self, value):
        motion = np.eye(4)
        if self.kind in ('revolute', 'continuous'):
            x, y, z = self.axis
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            motion[:3, :3] += np.sin(value) * skew + (1 - np.cos(value)) * (skew @ skew)
        elif self.kind == 'prismatic':
            motion[:3, 3] = self.axis * value
        return self.origin @ motion


class URDFModel:
    def __init__(self, description: RobotDescription):
        self.description = description
        root = ET.parse(description.urdf_path).getroot()
        if root.tag != 'robot':
            raise ValueError("Expected a URDF robot root")
        self.links = tuple(name(e.attrib['name']) for e in root.findall('link'))
        if not self.links or len(set(self.links)) != len(self.links):
            raise ValueError("URDF must contain unique links")
        self.joints = {}
        child_links = set()
        for e in root.findall('joint'):
            kind = e.attrib['type']
            if kind not in ('fixed', 'revolute', 'continuous', 'prismatic'):
                raise ValueError(f"Unsupported URDF joint type {kind!r}; provide scalar joints")
            n = name(e.attrib['name'])
            parent, child = e.find('parent').attrib['link'], e.find('child').attrib['link']
            if n in self.joints or parent not in self.links or child not in self.links or child in child_links:
                raise ValueError(f"Invalid URDF joint graph at {n!r}")
            child_links.add(child)
            axis_element = e.find('axis')
            axis = vector(None if axis_element is None else axis_element.get('xyz'), 3, [1, 0, 0])
            norm = np.linalg.norm(axis)
            if kind != 'fixed' and norm < 1e-12:
                raise ValueError(f"Zero joint axis: {n}")
            axis = axis / norm if norm else axis
            m = e.find('mimic')
            mimic = None if m is None else (m.attrib['joint'], float(m.get('multiplier', '1')), float(m.get('offset', '0')))
            if mimic is not None and (kind == 'fixed' or not np.isfinite(mimic[1:]).all()):
                raise ValueError(f"Invalid mimic joint {n}")
            self.joints[n] = Joint(n, kind, parent, child, origin(e.find('origin')), axis, mimic)
        roots = set(self.links) - child_links
        if len(roots) != 1:
            raise ValueError("URDF must be one connected tree")
        self.root_link = roots.pop()
        self.ordered_joints = []
        reached = {self.root_link}
        pending = list(self.joints.values())
        while pending:
            ready = [j for j in pending if j.parent in reached]
            if not ready:
                raise ValueError("Disconnected or cyclic URDF graph")
            for j in ready:
                if j.child in reached:
                    raise ValueError("Cyclic URDF graph")
                self.ordered_joints.append(j)
                reached.add(j.child)
                pending.remove(j)
        independent = {j.name for j in self.joints.values() if j.kind != 'fixed' and j.mimic is None}
        supplied = set(description.joint_names) | set(description.joint_defaults)
        if supplied != independent:
            raise ValueError(f"Independent URDF joints mismatch: missing={independent-supplied}, unknown={supplied-independent}")
        self.resolve_positions({n: 0 for n in description.joint_names})  # validate mimic references/cycles
        for frame in description.tool_frames.values():
            if frame.parent_link not in self.links:
                raise ValueError(f"Unknown tool parent link: {frame.parent_link}")
        for mesh in description.collision_meshes:
            if mesh.parent_link not in self.links:
                raise ValueError(f"Unknown collision parent link: {mesh.parent_link}")
        self._xml = root

    def resolve_positions(self, positions):
        if set(positions) != set(self.description.joint_names):
            raise ValueError("Snapshot joint keys must exactly match description.joint_names")
        values = dict(self.description.joint_defaults) | dict(positions)
        active = set()
        def resolve(n):
            if n in values:
                return values[n]
            if n in active or n not in self.joints:
                raise ValueError(f"Cyclic or missing mimic source: {n}")
            active.add(n)
            joint = self.joints[n]
            if joint.mimic is not None:
                source, scale, offset = joint.mimic
                values[n] = scale * resolve(source) + offset
            elif joint.kind == 'fixed':
                values[n] = 0.0
            else:
                raise ValueError(f"Missing joint value: {n}")
            active.remove(n)
            return values[n]
        for n in self.joints:
            resolve(n)
        if not np.isfinite(list(values.values())).all():
            raise ValueError("Joint values must be finite")
        return values

    def link_transforms(self, positions, base_transform=None):
        values = self.resolve_positions(positions)
        base = self.description.base_transform if base_transform is None else transform(base_transform)
        result = {self.root_link: base}
        for j in self.ordered_joints:
            result[j.child] = result[j.parent] @ j.placement(values[j.name])
        return result

    def mesh_path(self, filename):
        uri = urlparse(filename)
        if uri.scheme == 'package':
            if uri.netloc not in self.description.package_roots:
                raise ValueError(f"Set package_roots for package://{uri.netloc}")
            path = self.description.package_roots[uri.netloc] / unquote(uri.path.lstrip('/'))
        elif uri.scheme == 'file':
            if uri.netloc not in ('', 'localhost'):
                raise ValueError("Remote file URIs are unsupported")
            path = Path(unquote(uri.path))
        elif uri.scheme:
            raise ValueError(f"Unsupported mesh URI scheme: {uri.scheme}")
        else:
            path = self.description.urdf_path.parent / filename
        return path.resolve(strict=True)

    def load_geometry(self):
        """Load each source mesh once, preserving scene-node transforms and units.

        Display-only ``<visual>`` meshes undergo vertex welding, QEM clustering
        above ``XMV_VISUAL_MAX_FACES`` (disabled via ``XMV_VISUAL_SIMPLIFY=0``),
        and atomic disk caching under ``$XDG_CACHE_HOME``. ``<collision>``
        meshes and ``description.collision_meshes`` are never modified.
        """
        trimesh_mod = None

        def _trimesh():
            nonlocal trimesh_mod
            if trimesh_mod is None:
                import trimesh
                trimesh_mod = trimesh
            return trimesh_mod

        simplify_enabled, max_faces = _visual_simplify_config()
        raw_cache = {}
        visual_cache = {}
        loaded_paths = set()
        result = []
        materials = {}
        for m in self._xml.findall('material'):
            color = m.find('color')
            if color is not None:
                materials[m.get('name')] = vector(color.get('rgba'), 4, [0.7, 0.7, 0.7, 1])
        for link in self._xml.findall('link'):
            for layer in ('visual', 'collision'):
                if layer == 'collision' and self.description.collision_meshes:
                    continue  # SDK envelopes replace URDF collision shapes.
                for index, element in enumerate(link.findall(layer)):
                    geometry = element.find('geometry')
                    if geometry is None or len(geometry) != 1:
                        raise ValueError("Expected exactly one URDF geometry per visual/collision")
                    shape = geometry[0]
                    if shape.tag == 'mesh':
                        path = self.mesh_path(shape.attrib['filename'])
                        loaded_paths.add(path)
                        scale = vector(shape.get('scale'), 3, [1, 1, 1])
                        if np.any(scale == 0):
                            raise ValueError("Mesh scale must be nonzero")
                        if layer == 'visual' and simplify_enabled:
                            abs_s = np.abs(scale)
                            max_s = float(abs_s.max())
                            is_uniform = bool(np.allclose(abs_s / max_s, 1.0, rtol=1e-9, atol=1e-9))
                            scale_key = 'uniform' if is_uniform else f'{scale[0]:.9g},{scale[1]:.9g},{scale[2]:.9g}'
                            cache_key = (path, scale_key)
                            if cache_key not in visual_cache:
                                disk_path = _visual_cache_path(path, scale_key, max_faces)
                                cached = _read_visual_cache(disk_path)
                                if cached is None:
                                    if path not in raw_cache:
                                        # Scene.to_mesh bakes each internal node transform, unlike concatenating raw geometry.
                                        raw_cache[path] = _trimesh().load_scene(path, process=False).to_mesh()
                                    raw = raw_cache[path]
                                    raw_verts = np.asarray(raw.vertices, dtype=np.float64)
                                    raw_faces = np.asarray(raw.faces, dtype=np.int64)
                                    if not is_uniform:
                                        raw_verts = raw_verts * scale
                                        if float(np.prod(scale)) < 0.0:
                                            raw_faces = raw_faces[:, [0, 2, 1]]
                                    cached = _simplify_visual_mesh(raw_verts, raw_faces, max_faces)
                                    _write_visual_cache(disk_path, cached[0], cached[1])
                                visual_cache[cache_key] = cached
                            verts, faces = visual_cache[cache_key]
                            if is_uniform:
                                verts = verts * scale
                                if float(np.prod(scale)) < 0.0:
                                    faces = faces[:, [0, 2, 1]]
                        else:
                            if path not in raw_cache:
                                # Scene.to_mesh bakes each internal node transform, unlike concatenating raw geometry.
                                raw_cache[path] = _trimesh().load_scene(path, process=False).to_mesh()
                            mesh = raw_cache[path].copy()
                            mesh.apply_scale(scale)
                            verts, faces = mesh.vertices, mesh.faces
                    elif shape.tag == 'box':
                        size = vector(shape.get('size'), 3, [0, 0, 0])
                        if np.any(size <= 0):
                            raise ValueError("Box sizes must be positive")
                        mesh = _trimesh().creation.box(extents=size)
                        verts, faces = mesh.vertices, mesh.faces
                    elif shape.tag in ('cylinder', 'sphere'):
                        radius = float(shape.attrib['radius'])
                        length = float(shape.get('length', '1'))
                        if not np.isfinite([radius, length]).all() or min(radius, length) <= 0:
                            raise ValueError("Primitive dimensions must be positive and finite")
                        mesh = (_trimesh().creation.cylinder(radius=radius, height=length, sections=32)
                                if shape.tag == 'cylinder' else _trimesh().creation.icosphere(subdivisions=2, radius=radius))
                        verts, faces = mesh.vertices, mesh.faces
                    else:
                        raise ValueError(f"Unsupported URDF geometry: {shape.tag}")
                    rgba = np.array([0.7, 0.7, 0.7, 1.0])
                    material = element.find('material')
                    if material is not None:
                        color = material.find('color')
                        rgba = (vector(color.get('rgba'), 4, rgba) if color is not None
                                else materials.get(material.get('name'), rgba))
                    if layer == 'collision':
                        rgba = [0.15, 0.65, 0.6, 0.3]
                    result.append((layer, AttachedMesh(f"{link.attrib['name']}:{index}", link.attrib['name'],
                        verts, faces, origin(element.find('origin')), tuple(rgba))))
        result.extend(('collision', mesh) for mesh in self.description.collision_meshes)
        self.source_mesh_count = len(loaded_paths)
        return tuple(result)
