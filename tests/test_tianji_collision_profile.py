"""Wuji wrist clearance, compared to the source STL rather than another fitted hull."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

guard = pytest.importorskip('xense_roboguard')
description = pytest.importorskip('xense_description')
import coal
import pinocchio as pin

from xense_motion_viewer.adapters.tianji import GROUPS, HOME
from xense_motion_viewer.stations import STATION_ASSETS


@pytest.fixture(scope='module')
def station():
    urdf = description.get_assembly_urdf('assembly.humanoid_tianji_m6ccs_wujihand2_table')
    arms = tuple(guard.Arm(side, GROUPS[side], f'Base_{suffix}', f'flange_{suffix}')
                 for side, suffix in (('left', 'L'), ('right', 'R')))
    return guard.Station(urdf, STATION_ASSETS / 'tianji-wuji/collision.json', arms)


def wrist_mesh_distance(station, q, suffix):
    robot = ET.parse(station.urdf)
    data = station.model.createData()
    pin.framesForwardKinematics(station.model, data, station.station_q(q))
    objects = []
    for link in (f'Link5_{suffix}', f'Link7_{suffix}'):
        collision = robot.find(f'link[@name="{link}"]/collision')
        mesh = collision.find('geometry/mesh')
        scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        geometry = coal.MeshLoader().load(str((station.urdf.parent / mesh.attrib['filename']).resolve()), scale)
        origin = collision.find('origin')
        xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
        rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
        pose = data.oMf[station.model.getFrameId(link)] * pin.SE3(pin.rpy.rpyToMatrix(rpy), xyz)
        objects.extend([geometry, coal.Transform3s(pose.rotation, pose.translation)])
    return coal.distance(*objects, coal.DistanceRequest(), coal.DistanceResult())


@pytest.mark.parametrize(('arm', 'suffix'), [(0, 'L'), (1, 'R')])
def test_wrist_jog_and_fold_match_source_meshes(station, arm, suffix):
    jog = HOME.copy()
    jog[arm, 5] = np.deg2rad(-25)
    assert wrist_mesh_distance(station, jog, suffix) > .002
    previous = HOME
    # Exercise the complete jog, including the sweeps between successive commands.
    for fraction in np.linspace(1 / 50, 1, 50):
        current = HOME + fraction * (jog - HOME)
        assert station.check_joint_path(previous, current).safe
        previous = current

    folded = HOME.copy()
    folded[arm, 5:] = np.deg2rad([59.76, 89.67 if suffix == 'L' else -89.67])
    assert wrist_mesh_distance(station, folded, suffix) <= 1e-7
    collision = station.check(folded)
    assert not collision.safe
    assert {name.split('/')[0] for name in collision.pair} == {f'Link5_{suffix}', f'Link7_{suffix}'}


@pytest.mark.parametrize(('arm', 'j6', 'j7', 'threshold'), [
    # Both still clear the 0.5 mm self margin. A hull spanning the fork seat
    # used to claim contact on the left, just 1 µm from the configured limit.
    (0, -50, 48, .0005),
    # Across the fork tip this pose also clears the 1 mm QP buffer.
    (1, -17, 72, .0015),
])
def test_wrist_clearance_at_fork_edges(station, arm, j6, j7, threshold):
    q = HOME.copy()
    q[arm, 5:] = np.deg2rad([j6, j7])
    result = station.check(q)
    assert result.safe and result.minimum_distance > threshold
    suffix = ('L', 'R')[arm]
    assert {name.split('/')[0] for name in result.pair} == {f'Link5_{suffix}', f'Link7_{suffix}'}
    assert wrist_mesh_distance(station, q, suffix) >= result.minimum_distance


@pytest.mark.parametrize(('edits', 'links'), [
    ([(0, 0, 110)], {'l_wrist', 'worktable_link'}),
    ([(0, 1, -105)], {'Link4_L', 'q235_base_link'}),
    ([(0, 2, -50), (1, 2, 50)], {'l_wrist', 'r_wrist'}),
])
def test_wrist_refit_preserves_workcell_pairs(station, edits, links):
    q = HOME.copy()
    for arm, joint, angle in edits:
        q[arm, joint] = np.deg2rad(angle)
    result = station.check(q)
    assert not result.safe
    assert {name.split('/')[0] for name in result.pair} == links
