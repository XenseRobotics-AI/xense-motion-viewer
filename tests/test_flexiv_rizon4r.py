"""End-to-end tests for the Flexiv Rizon4R asymmetric dual-arm TacCap station."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

pytest.importorskip('pinocchio')
pytest.importorskip('xense_description')
pytest.importorskip('xense_roboguard')

import coal
import pinocchio as pin
from xense_description import get_assembly_urdf

from xense_motion_viewer.adapters.dual_arm import DualArmSimulation, SIDES
from xense_motion_viewer.control import JointTarget, TcpTarget
from xense_motion_viewer.stations import STATION_ASSETS, discover_sim_stations
from xense_motion_viewer.urdf import URDFModel

STATION_ID = 'flexiv-rizon4r-taccap'
STATION_LABEL = 'Flexiv Rizon4R · TacCap'
ASSEMBLY_ID = 'assembly.forward_flexiv_rizon4r_taccap_table'
EXPECTED_SHA256 = '6a651adc63d24e062e9b153beeb8b151ad42312d3a82a476c7884d5119ca5d46'

EXPECTED_STATIC_FRAMES = {
    'worktable_link',
    'q235_base_link',
    'q235_stand_link',
    'left_arm_controller_link',
    'right_arm_controller_link',
    'head_camera_link',
    'head_rs_camera_link',
}
EXPECTED_LEFT_FRAMES = {
    'comp_Rizon4_Rizon4-062123_base_link',
    *(f'comp_Rizon4_Rizon4-062123_link{i}' for i in range(1, 8)),
    'left_tool_taccap_mount_link',
    'left_tool_taccap_base_link',
    'left_tool_taccap_motor_link',
    'left_tool_taccap_camera_body_link',
    'left_tool_taccap_left_finger_link',
    'left_tool_taccap_right_finger_link',
}
EXPECTED_RIGHT_FRAMES = {
    'comp_Rizon4R_Rizon4r-062124_base_link',
    *(f'comp_Rizon4R_Rizon4r-062124_link{i}' for i in range(1, 8)),
    'right_tool_taccap_mount_link',
    'right_tool_taccap_base_link',
    'right_tool_taccap_motor_link',
    'right_tool_taccap_camera_body_link',
    'right_tool_taccap_left_finger_link',
    'right_tool_taccap_right_finger_link',
}


def _subprocess_env() -> dict[str, str]:
    env = os.environ.copy()
    env['QT_QPA_PLATFORM'] = 'offscreen'
    src_dir = str(Path(__file__).resolve().parents[1] / 'src')
    existing = env.get('PYTHONPATH', '')
    parts = [p for p in existing.split(os.pathsep) if p]
    if src_dir not in parts:
        parts.insert(0, src_dir)
    env['PYTHONPATH'] = os.pathsep.join(parts)
    return env


def test_station_discovery_and_list_models():
    discovered = discover_sim_stations()
    assert discovered.get(STATION_ID) == STATION_LABEL

    result = subprocess.run(
        [sys.executable, '-m', 'xense_motion_viewer.qt', '--list-models'],
        env=_subprocess_env(),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert f'{STATION_ID}: {STATION_LABEL}' in result.stdout


def test_collision_profile_integrity_and_asymmetric_rizon4r_geometry():
    station_dir = STATION_ASSETS / STATION_ID
    manifest = json.loads((station_dir / 'station.json').read_text(encoding='utf-8'))
    collision = json.loads((station_dir / 'collision.json').read_text(encoding='utf-8'))

    urdf_path = get_assembly_urdf(ASSEMBLY_ID).resolve(strict=True)
    actual_sha = hashlib.sha256(urdf_path.read_bytes()).hexdigest()
    assert actual_sha == EXPECTED_SHA256
    assert manifest['urdf_sha256'] == actual_sha
    assert collision['urdf_sha256'] == actual_sha

    all_expected_frames = EXPECTED_STATIC_FRAMES | EXPECTED_LEFT_FRAMES | EXPECTED_RIGHT_FRAMES
    shape_frames = {s['frame'] for s in collision['shapes']}
    assert all_expected_frames <= shape_frames
    assert all_expected_frames <= set(manifest['collision']['required_frames'])

    # Convex polytopes must strictly satisfy xense_roboguard vertex/face bounds
    for shape in collision['shapes']:
        if shape['type'] == 'convex':
            v_count = len(shape['vertices'])
            f_count = len(shape['faces'])
            assert 4 <= v_count <= 256, f'{shape["name"]} vertex count {v_count}'
            assert 4 <= f_count <= 2 * v_count - 4, f'{shape["name"]} face count {f_count}'

    # Verify right-arm Rizon4R mirrored links (link3r, link4r, link6r) are distinct from left Rizon4
    shapes_by_frame = {s['frame']: s for s in collision['shapes'] if s['type'] == 'convex'}
    for idx, mirrored_axis in ((3, 0), (4, 0), (6, 1)):
        left_s = shapes_by_frame[f'comp_Rizon4_Rizon4-062123_link{idx}']
        right_s = shapes_by_frame[f'comp_Rizon4R_Rizon4r-062124_link{idx}']
        lv = np.asarray(left_s['vertices'], dtype=float)
        rv = np.asarray(right_s['vertices'], dtype=float)
        # Mirrored geometry flips the mean coordinate along the asymmetric axis
        assert lv[:, mirrored_axis].mean() * rv[:, mirrored_axis].mean() < 0
        # Rizon4R collision origin carries non-zero pi rotation from URDF
        assert np.linalg.norm(right_s['rpy']) > 1.0

    # Verify strict allowed_link_pairs policy: no cross-arm, non-adjacent arm, or arm-table/env pairs
    left_chain = ['comp_Rizon4_Rizon4-062123_base_link'] + [f'comp_Rizon4_Rizon4-062123_link{i}' for i in range(1, 8)]
    right_chain = ['comp_Rizon4R_Rizon4r-062124_base_link'] + [f'comp_Rizon4R_Rizon4r-062124_link{i}' for i in range(1, 8)]
    allowed_set = {frozenset(p) for p in collision['allowed_link_pairs']}
    for pair in allowed_set:
        a, b = tuple(pair)
        assert not ((a in EXPECTED_LEFT_FRAMES and b in EXPECTED_RIGHT_FRAMES)
                    or (b in EXPECTED_LEFT_FRAMES and a in EXPECTED_RIGHT_FRAMES)), f'Forbidden cross-arm pair: {pair}'
        if a in EXPECTED_STATIC_FRAMES or b in EXPECTED_STATIC_FRAMES:
            assert pair in (
                frozenset(('q235_stand_link', 'comp_Rizon4_Rizon4-062123_base_link')),
                frozenset(('q235_stand_link', 'comp_Rizon4R_Rizon4r-062124_base_link')),
            ), f'Forbidden arm-environment pair: {pair}'
        if a in left_chain and b in left_chain:
            assert abs(left_chain.index(a) - left_chain.index(b)) == 1, f'Forbidden non-adjacent left pair: {pair}'
        if a in right_chain and b in right_chain:
            assert abs(right_chain.index(a) - right_chain.index(b)) == 1, f'Forbidden non-adjacent right pair: {pair}'


def test_startup_home_fk_precision_mirror_and_conservatism():
    sim = DualArmSimulation(STATION_ID)
    try:
        assert sim.spec.urdf_sha256 == EXPECTED_SHA256
        assert sim.arm_joints['left'] == tuple(f'comp_Rizon4_Rizon4-062123_joint{i}' for i in range(1, 8))
        assert sim.arm_joints['right'] == tuple(f'comp_Rizon4R_Rizon4r-062124_joint{i}' for i in range(1, 8))

        desc = sim.describe()
        urdf_model = URDFModel(desc)
        state = sim.snapshot()
        links = urdf_model.link_transforms(state.joint_positions)

        # FK agreement across DualArmSimulation.snapshot(), URDFModel, and RoboGuard Station.pose()
        for side in SIDES:
            tool = desc.tool_frames[side]
            tcp_urdf = links[tool.parent_link] @ tool.link_from_tool
            np.testing.assert_allclose(tcp_urdf, state.tcp_poses[side], atol=1e-6)
            tcp_rg = sim.world_from_base[side] @ sim.station.pose(side, sim.q[side])
            np.testing.assert_allclose(tcp_rg, state.tcp_poses[side], atol=1e-6)

        # Equal joint angles on left Rizon4 & right Rizon4R produce exact Y-mirrored Home TCPs
        left_p = state.tcp_poses['left'][:3, 3]
        right_p = state.tcp_poses['right'][:3, 3]
        np.testing.assert_allclose([left_p[0], -left_p[1], left_p[2]], right_p, atol=1e-4)

        # Home posture is safe with healthy clearance across gripper openings 0%, 50%, 100%
        for opening in (1.0, 0.5, 0.0):
            sim.submit(sim.grippers.target('left', opening))
            sim.submit(sim.grippers.target('right', opening))
            for _ in range(70):
                sim.step()
            assert not sim.grippers.blocked
            hit = sim.station.check(sim.q)
            assert hit.safe and hit.clearance > 0.02

        # Verify padded RoboGuard minimum distance is conservative vs exact raw URDF coal mesh distance
        sim.grippers.reset(home=True, station=sim.station)
        hit = sim.station.check(sim.q)
        frame_a = hit.pair[0].rsplit('/', 1)[0]
        frame_b = hit.pair[1].rsplit('/', 1)[0]
        root = ET.parse(sim.spec.urdf_path).getroot()
        loader = coal.MeshLoader()
        data = sim.station.model.createData()
        pin.framesForwardKinematics(sim.station.model, data, sim.station.station_q(sim.q))
        raw_objs = []
        for fname in (frame_a, frame_b):
            col_el = root.find(f'link[@name="{fname}"]/collision')
            mesh_el = col_el.find('geometry/mesh')
            mpath = (sim.spec.urdf_path.parent / mesh_el.attrib['filename']).resolve()
            scale = np.fromstring(mesh_el.get('scale', '1 1 1'), sep=' ')
            geom = loader.load(str(mpath), scale)
            orig = col_el.find('origin')
            xyz = np.fromstring(orig.get('xyz', '0 0 0'), sep=' ') if orig is not None else np.zeros(3)
            rpy = np.fromstring(orig.get('rpy', '0 0 0'), sep=' ') if orig is not None else np.zeros(3)
            pose = data.oMf[sim.station.model.getFrameId(fname)] * pin.SE3(pin.rpy.rpyToMatrix(rpy), xyz)
            raw_objs.extend([geom, coal.Transform3s(pose.rotation, pose.translation)])
        raw_dist = coal.distance(*raw_objs, coal.DistanceRequest(), coal.DistanceResult())
        assert hit.minimum_distance <= raw_dist
    finally:
        sim.close()


def test_fk_ik_and_gripper_control():
    sim = DualArmSimulation(STATION_ID)
    try:
        # Single-arm FK trajectory (left)
        sim.duration = 0.25
        goal_left = sim.q['left'].copy()
        goal_left[-1] += np.deg2rad(6.0)
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], goal_left, strict=True))))
        for _ in range(40):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.completed == 1 and sim.holds == 0
        np.testing.assert_allclose(sim.q['left'], goal_left, atol=1e-7)

        # Dual-arm ('both') FK trajectory
        goal_both = {}
        expected = {}
        for side in SIDES:
            g = sim.home_q[side].copy()
            g[-1] -= np.deg2rad(5.0)
            expected[side] = g
            goal_both.update(zip(sim.arm_joints[side], g, strict=True))
        sim.submit(JointTarget('both', goal_both))
        for _ in range(40):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.completed == 2 and sim.holds == 0
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side], expected[side], atol=1e-7)

        # Straight-line Cartesian IK stepping (±30 mm on both arms)
        sim.reset_to_home()
        for side, delta_z in (('left', -0.030), ('right', +0.030)):
            start_pose = sim.snapshot().tcp_poses[side].copy()
            goal_pose = start_pose.copy()
            goal_pose[2, 3] += delta_z
            sim.submit(TcpTarget(side, goal_pose))
            for _ in range(25):
                sim.step()
                cur = sim.snapshot().tcp_poses[side]
                np.testing.assert_allclose(cur[:2, 3], start_pose[:2, 3], atol=0.0005, rtol=0)
            np.testing.assert_allclose(sim.snapshot().tcp_poses[side][:3, 3], goal_pose[:3, 3], atol=0.0005)
        assert sim.ik_successes > 0 and sim.ik_failures == 0 and sim.holds == 0

        # Gripper open/close (0..1), mimic expansion (-1x), and RoboGuard sync
        sim.submit(sim.grippers.target('left', 0.0))
        sim.submit(sim.grippers.target('right', 0.5))
        for _ in range(80):
            sim.step()
        assert not sim.grippers.blocked
        np.testing.assert_allclose(sim.grippers.opening('left'), 0.0, atol=1e-4)
        np.testing.assert_allclose(sim.grippers.opening('right'), 0.5, atol=1e-4)
        expanded = sim.grippers.expanded()
        np.testing.assert_allclose(
            expanded['right_tool_taccap_left_finger_joint'],
            -expanded['right_tool_taccap_right_finger_joint'],
            atol=1e-9,
        )
        assert sim.station.check(sim.q).safe
    finally:
        sim.close()


def test_roboguard_worktable_and_cross_arm_interception_and_recovery():
    sim = DualArmSimulation(STATION_ID)
    try:
        # 1. Downward drive into the worktable (z = 0.75 m) intercepted on both arms + clean retreat
        for side in SIDES:
            sim.reset_to_home()
            table_goal = sim.snapshot().tcp_poses[side].copy()
            table_goal[2, 3] = 0.60
            holds_before = sim.holds
            sim.submit(TcpTarget(side, table_goal))
            for _ in range(300):
                sim.step()
                if sim.holds > holds_before:
                    break
            assert sim.holds > holds_before, f'{side} arm downward table collision was not intercepted'
            hit = sim.station.check(sim.q)
            assert hit.safe and not sim.hold_reason
            assert any(name.startswith('worktable_link/') for name in hit.pair)

            stopped_z = sim.snapshot().tcp_poses[side][2, 3]
            retreat = sim.snapshot().tcp_poses[side].copy()
            retreat[2, 3] += 0.080
            holds_at_stop = sim.holds
            sim.submit(TcpTarget(side, retreat))
            for _ in range(80):
                sim.step()
            assert sim.holds == holds_at_stop
            assert sim.snapshot().tcp_poses[side][2, 3] > stopped_z + 0.060

        # 2. Dual-arm ('both') cross-arm collision rejected at preflight
        sim.reset_to_home()
        both_cross = {}
        for side in SIDES:
            q_cross = sim.home_q[side].copy()
            q_cross[1] -= 0.5
            q_cross[2] -= 0.5
            both_cross.update(zip(sim.arm_joints[side], q_cross, strict=True))
        with pytest.raises(ValueError, match='轨迹预检拦截'):
            sim.submit(JointTarget('both', both_cross))

        # 3. Runtime cross-arm approach interception + safe state + clean direct withdrawal
        sim.reset_to_home()
        sim.duration = 0.6
        q_right_stage = sim.home_q['right'].copy()
        q_right_stage[2] -= 0.6
        sim.submit(JointTarget('right', dict(zip(sim.arm_joints['right'], q_right_stage, strict=True))))
        for _ in range(80):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None

        sim.duration = 2.5
        q_left_cross = sim.home_q['left'].copy()
        q_left_cross[2] -= 1.1
        holds_before = sim.holds
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], q_left_cross, strict=True))))
        for _ in range(300):
            sim.step()
            if sim.holds > holds_before:
                break
        assert sim.holds > holds_before, 'Cross-arm approach was not intercepted'
        hit = sim.station.check(sim.q)
        assert hit.safe and not sim.hold_reason
        frames_hit = {name.rsplit('/', 1)[0] for name in hit.pair}
        assert (frames_hit & EXPECTED_LEFT_FRAMES) and (frames_hit & EXPECTED_RIGHT_FRAMES), (
            f'Expected cross-arm closest pair at hold, got {hit.pair}'
        )

        # Withdraw left arm directly back to home
        sim.duration = 0.6
        holds_at_stop = sim.holds
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], sim.home_q['left'], strict=True))))
        for _ in range(80):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.holds == holds_at_stop
        np.testing.assert_allclose(sim.q['left'], sim.home_q['left'], atol=1e-4)
    finally:
        sim.close()


def test_qt_offscreen_smoke_and_rrd_recording(tmp_path):
    pytest.importorskip('PySide6')
    pytest.importorskip('rerun')
    pytest.importorskip('trimesh')

    rrd_path = tmp_path / 'flexiv_rizon4r_smoke.rrd'
    result = subprocess.run(
        [
            sys.executable,
            '-m',
            'xense_motion_viewer.qt',
            '--station',
            STATION_ID,
            '--no-viewer',
            '--no-show',
            '--save',
            str(rrd_path),
        ],
        env=_subprocess_env(),
        capture_output=True,
        text=True,
        timeout=90,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert '"qt_smoke": "passed"' in result.stdout
    summary = json.loads(result.stdout.strip().splitlines()[-1])
    assert summary['qt_smoke'] == 'passed'
    assert summary['station'] == STATION_ID
    assert summary['joint_input_checked'] is True
    assert summary['cartesian_input_checked'] is True
    assert summary['gripper_input_checked'] is True
    assert summary['collision_toggle_checked'] is True
    assert summary['reset_checked'] is True
    assert rrd_path.is_file() and rrd_path.stat().st_size > 0
