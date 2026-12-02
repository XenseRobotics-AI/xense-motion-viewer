"""Render the hard collision shapes used by a RoboGuard station."""
from .contracts import AttachedMesh
from .urdf import xyz_rpy


def collision_meshes(shapes):
    import trimesh

    meshes = []
    for shape in shapes:
        kind = shape['type']
        if kind == 'box':
            mesh = trimesh.creation.box(extents=shape['size'])
        elif kind == 'convex':
            mesh = trimesh.Trimesh(vertices=shape['vertices'], faces=shape['faces'], process=False)
        elif kind == 'cylinder':
            mesh = trimesh.creation.cylinder(radius=shape['radius'], height=shape['length'], sections=24)
        elif kind == 'capsule':
            mesh = trimesh.creation.capsule(radius=shape['radius'], height=shape['length'], count=[16, 24])
            # Center from actual bounds: Trimesh's capsule docstring and
            # implementation disagree about the origin in 5.1.1.
            mesh.apply_translation([0, 0, -float(mesh.bounds[:, 2].mean())])
        else:
            raise ValueError(f'Unsupported collision shape: {kind}')
        rgba = (1, 0.6, 0, 0.25) if shape['group'] == 'environment' else (0.15, 0.65, 0.6, 0.3)
        meshes.append(AttachedMesh(shape['name'], shape['frame'], mesh.vertices, mesh.faces,
            xyz_rpy(shape['xyz'], shape['rpy']), rgba))
    return tuple(meshes)
