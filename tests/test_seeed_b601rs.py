"""Integration and RoboGuard safety tests for the Seeed reBot Arm B601-RS + TacCap station."""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys

import numpy as np
import pytest

pytest.importorskip('pinocchio')
pytest.importorskip('xense_description')
pytest.importorskip('xense_roboguard')

from xense_motion_viewer.adapters.dual_arm import DualArmSimulation, SIDES
from xense_motion_viewer.control import JointTarget, TcpTarget
from xense_motion_viewer.stations import discover_sim_stations
from xense_motion_viewer.urdf import URDFModel

STATION_ID = 'seeed-b601rs-taccap'
EXPECTED_LABEL = 'Seeed reBot B601-RS · TacCap'
EXPECTED_URDF_SHA256 = '161eaf503018fa4cc254514cc05e44cffa79616f77c63260ef744c3dc469f78c'


def test_station_discovery_and_cli_listing():
    discovered = discover_sim_stations()
    assert STATION_ID in discovered
    assert discovered[STATION_ID] == EXPECTED_LABEL

    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
    result = subprocess.run(
        [sys.executable, '-m', 'xense_motion_viewer.qt', '--list-models'],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert f'{STATION_ID}: {EXPECTED_LABEL}' in result.stdout


def test_manifest_velocity_cap_collision_policy_and_home_safety():
    sim = DualArmSimulation(STATION_ID)
    try:
        assert sim.station is not None
        assert sim.spec.urdf_sha256 == EXPECTED_URDF_SHA256
        assert hashlib.sha256(sim.spec.urdf_path.read_bytes()).hexdigest() == EXPECTED_URDF_SHA256

        # 6-DOF per arm, velocity capped from URDF 40..50 rad/s down to pi rad/s
        for side in SIDES:
            assert len(sim.arm_joints[side]) == 6
            assert np.all(sim.velocity[side] <= np.pi + 1e-12)
            assert np.all(sim.velocity[side] > 0.0)

        # All required frames present including z=0 static virtual desktop on world
        shapes = sim.station.collision.shapes
        present_frames = {s['frame'] for s in shapes}
        assert set(sim.spec.collision.required_frames) <= present_frames

        desktop_shapes = [s for s in shapes if s['frame'] == 'world']
        assert len(desktop_shapes) >= 1
        assert all(s['group'] == 'static' and s['type'] == 'box' for s in desktop_shapes)
        top_z = max(s['xyz'][2] + 0.5 * s['size'][2] for s in desktop_shapes)
        np.testing.assert_allclose(top_z, 0.0, atol=1e-9)

        # Safety red-line audit on allowed_link_pairs
        allowed = {frozenset(p) for p in sim.station.collision.profile['allowed_link_pairs']}
        world_allowed = {next(iter(p - {'world'})) for p in allowed if 'world' in p}
        assert world_allowed == {'left_base_link', 'right_base_link'}
        for pair in allowed:
            a, b = sorted(pair)
            assert not (a.startswith('left_') and b.startswith('right_')), f'Cross-arm pair disabled: {pair}'

        # Home pose is safe across gripper openings 0%, 50%, 100%
        for opening in (0.0, 0.5, 1.0):
            sim.grippers.positions = {
                sim.grippers.drivers[s]: float(
                    np.interp(opening, sim.grippers.knots[s][:, 0], sim.grippers.knots[s][:, 1])
                )
                for s in SIDES
            }
            sim.grippers.publish(sim.station)
            q_full = sim.grippers._station_full_q(sim.station, sim.q)
            hit = sim.station.collision.check(q_full)
            assert hit.safe, f'Home unsafe at opening={opening}: {hit}'
            assert hit.clearance > 0.001

        # Full J6 rotation at Home stays safe
        sim.reset_to_home()
        for angle in np.linspace(-3.14, 3.14, 17):
            q_test = {s: sim.home_q[s].copy() for s in SIDES}
            q_test['left'][5] = angle
            q_test['right'][5] = -angle
            hit = sim.station.check(q_test)
            assert hit.safe, f'Unsafe at J6={angle:.2f}: {hit}'
    finally:
        sim.close()


def test_fk_consistency_fk_ik_trajectories_and_grippers():
    sim = DualArmSimulation(STATION_ID)
    try:
        desc = sim.describe()
        urdf = URDFModel(desc)

        def assert_fk_matches():
            state = sim.snapshot()
            links = urdf.link_transforms(state.joint_positions)
            for side in SIDES:
                tool = desc.tool_frames[side]
                tcp_urdf = links[tool.parent_link] @ tool.link_from_tool
                tcp_rg = sim.world_from_base[side] @ sim.station.pose(side, sim.q[side])
                np.testing.assert_allclose(state.tcp_poses[side], tcp_urdf, atol=1e-6)
                np.testing.assert_allclose(state.tcp_poses[side], tcp_rg, atol=1e-6)

        assert_fk_matches()

        # Single-arm FK trajectory (left J6 +10 deg)
        sim.duration = 0.25
        goal_left = sim.q['left'].copy()
        goal_left[5] += np.deg2rad(10.0)
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], goal_left, strict=True))))
        for _ in range(40):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.completed == 1 and sim.holds == 0
        np.testing.assert_allclose(sim.q['left'], goal_left, atol=1e-8)
        assert_fk_matches()

        # Dual-arm FK trajectory (both arms J1 outward 8 deg)
        goal_l = sim.q['left'].copy()
        goal_r = sim.q['right'].copy()
        goal_l[0] -= np.deg2rad(8.0)
        goal_r[0] += np.deg2rad(8.0)
        both_pos = dict(zip(sim.arm_joints['left'], goal_l, strict=True)) | dict(
            zip(sim.arm_joints['right'], goal_r, strict=True)
        )
        sim.submit(JointTarget('both', both_pos))
        for _ in range(40):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.completed == 2 and sim.holds == 0
        np.testing.assert_allclose(sim.q['left'], goal_l, atol=1e-8)
        np.testing.assert_allclose(sim.q['right'], goal_r, atol=1e-8)
        assert_fk_matches()

        # Straight-line Cartesian IK stepping (+30 mm then -30 mm in Z)
        sim.reset_to_home()
        start_pose = sim.snapshot().tcp_poses['right'].copy()
        up_pose = start_pose.copy()
        up_pose[2, 3] += 0.030
        sim.submit(TcpTarget('right', up_pose))
        for _ in range(20):
            sim.step()
            cur = sim.snapshot().tcp_poses['right']
            np.testing.assert_allclose(cur[:2, 3], start_pose[:2, 3], atol=0.001, rtol=0)
        np.testing.assert_allclose(sim.snapshot().tcp_poses['right'][:3, 3], up_pose[:3, 3], atol=0.001)
        assert sim.ik_successes > 0 and sim.ik_failures == 0

        down_pose = start_pose.copy()
        down_pose[2, 3] -= 0.030
        sim.submit(TcpTarget('right', down_pose))
        for _ in range(35):
            sim.step()
        np.testing.assert_allclose(sim.snapshot().tcp_poses['right'][:3, 3], down_pose[:3, 3], atol=0.001)
        assert sim.ik_failures == 0

        # Gripper open/close (0..1), mimic expansion, and RoboGuard sync
        sim.reset_to_home()
        sim.submit(sim.grippers.target('left', 0.0))
        sim.submit(sim.grippers.target('right', 0.5))
        for _ in range(80):
            sim.step()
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


def test_roboguard_virtual_desktop_and_cross_arm_interception_and_recovery():
    sim = DualArmSimulation(STATION_ID)
    try:
        # 1a. Virtual desktop z=0 preflight rejection on dual-arm trajectory
        q_below_desk = np.array([0.0, 2.2, 1.5, -0.5, 0.0, 0.0])
        both_desk = dict(zip(sim.arm_joints['left'], q_below_desk, strict=True)) | dict(
            zip(sim.arm_joints['right'], sim.home_q['right'], strict=True)
        )
        with pytest.raises(ValueError, match='virtual_desktop/slab'):
            sim.submit(JointTarget('both', both_desk))

        # 1b. Virtual desktop z=0 runtime interception & direct upward recovery
        holds_before = sim.holds
        sim.duration = 2.0
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], q_below_desk, strict=True))))
        for _ in range(300):
            sim.step()
            if sim.holds > holds_before or sim.trajectory is None:
                break
        assert sim.holds > holds_before
        assert sim.station.check(sim.q).safe
        assert not sim.hold_reason
        stopped_z = float(sim.snapshot().tcp_poses['left'][2, 3])
        assert stopped_z > 0.0, f'Arm penetrated z=0 virtual desktop: z={stopped_z}'

        # Directly recover upward via IK without resetting
        up_goal = sim.snapshot().tcp_poses['left'].copy()
        up_goal[2, 3] += 0.06
        sim.submit(TcpTarget('left', up_goal))
        for _ in range(50):
            sim.step()
        assert float(sim.snapshot().tcp_poses['left'][2, 3]) >= stopped_z + 0.05
        assert sim.station.check(sim.q).safe

        # 2a. Cross-arm preflight rejection (both arms swinging inward toward y=0)
        sim.reset_to_home()
        ql_in = sim.home_q['left'].copy()
        qr_in = sim.home_q['right'].copy()
        ql_in[0] = +0.65
        qr_in[0] = -0.65
        both_cross = dict(zip(sim.arm_joints['left'], ql_in, strict=True)) | dict(
            zip(sim.arm_joints['right'], qr_in, strict=True)
        )
        with pytest.raises(ValueError, match='轨迹预检拦截'):
            sim.submit(JointTarget('both', both_cross))

        # 2b. Cross-arm runtime interception & direct recovery back to Home
        sim.reset_to_home()
        qr_mid = sim.home_q['right'].copy()
        qr_mid[0] = -0.45
        sim.duration = 0.5
        sim.submit(JointTarget('right', dict(zip(sim.arm_joints['right'], qr_mid, strict=True))))
        for _ in range(100):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.station.check(sim.q).safe

        holds_before = sim.holds
        ql_clash = sim.home_q['left'].copy()
        ql_clash[0] = +0.80
        sim.duration = 1.5
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], ql_clash, strict=True))))
        for _ in range(250):
            sim.step()
            if sim.holds > holds_before or sim.trajectory is None:
                break
        assert sim.holds > holds_before
        assert sim.station.check(sim.q).safe
        assert not sim.hold_reason
        assert sim.q['left'][0] < 0.70

        # Direct recovery to Home without reset_to_home()
        sim.duration = 0.8
        sim.submit(sim.home_target())
        for _ in range(120):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None
        assert sim.station.check(sim.q).safe
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side], sim.home_q[side], atol=1e-6)
    finally:
        sim.close()


def test_qt_offscreen_smoke_and_rrd_recording(tmp_path):
    pytest.importorskip('PySide6')
    pytest.importorskip('rerun')
    pytest.importorskip('trimesh')

    rrd_path = tmp_path / 'seeed_b601rs.rrd'
    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
    result = subprocess.run(
        [
            sys.executable, '-m', 'xense_motion_viewer.qt',
            '--station', STATION_ID,
            '--no-viewer', '--no-show',
            '--save', str(rrd_path),
        ],
        env=env,
        capture_output=True,
        text=True,
        timeout=90,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    summary = json.loads(lines[-1])
    assert summary['qt_smoke'] == 'passed'
    assert summary['station'] == STATION_ID
    assert summary['joint_input_checked'] is True
    assert summary['cartesian_input_checked'] is True
    assert summary['gripper_input_checked'] is True
    assert summary['collision_toggle_checked'] is True
    assert summary['reset_checked'] is True
    assert rrd_path.is_file() and rrd_path.stat().st_size > 0


def test_wrist_refit_full_j4_j5_sweep_conservatism_and_real_self_collision():
    """Verify Seeed wrist refit clears false link3<->link5 lockup while staying conservative vs raw URDF."""
    import xml.etree.ElementTree as ET
    import coal
    import pinocchio as pin

    sim = DualArmSimulation(STATION_ID)
    try:
        profile = sim.station.collision.profile
        # Safety audit: convex vertex/face contract & non-adjacent arm links stay actively checked.
        for shape in profile['shapes']:
            if shape['type'] == 'convex':
                v_count = len(shape['vertices'])
                f_count = len(shape['faces'])
                assert 4 <= v_count <= 256
                assert 4 <= f_count <= 2 * v_count - 4

        allowed = {frozenset(p) for p in profile['allowed_link_pairs']}
        for side in SIDES:
            assert frozenset((f'{side}_link3', f'{side}_link5')) not in allowed
            assert frozenset((f'{side}_link2', f'{side}_link4')) not in allowed
            assert frozenset((f'{side}_link1', f'{side}_link3')) not in allowed

        # Load raw URDF STL meshes for link3 & link5 to verify strict conservatism (hull_dist <= raw_dist).
        root = ET.parse(sim.spec.urdf_path).getroot()
        loader = coal.MeshLoader()
        raw_meshes = {}
        for lname in ('left_link3', 'left_link5'):
            col = root.find(f'link[@name="{lname}"]/collision')
            mpath = (sim.spec.urdf_path.parent / col.find('geometry/mesh').attrib['filename']).resolve()
            raw_meshes[lname] = loader.load(str(mpath), np.ones(3))
        model = sim.station.model
        data = model.createData()

        # Full J4 x J5 sweep across URDF limits on both arms must be 100% safe and clear qp_buffer.
        qp_threshold = profile['self_margin_m'] + profile['qp_buffer_m']
        for side in SIDES:
            a4s = np.linspace(sim.lower[side][3], sim.upper[side][3], 19)
            a5s = np.linspace(sim.lower[side][4], sim.upper[side][4], 19)
            for a4 in a4s:
                for a5 in a5s:
                    q = {s: sim.home_q[s].copy() for s in SIDES}
                    q[side][3] = a4
                    q[side][4] = a5
                    sim.grippers.publish(sim.station)
                    hit = sim.station.check(q, cutoff=0.06)
                    assert hit.safe, f'{side} wrist false lockup at J4={a4:.2f}, J5={a5:.2f}: {hit}'
                    assert hit.minimum_distance > qp_threshold
                    if side == 'left' and hit.pair is not None:
                        frames = {p.rsplit('/', 1)[0] for p in hit.pair}
                        if frames == {'left_link3', 'left_link5'}:
                            pin.framesForwardKinematics(model, data, sim.station.station_q(q))
                            p3 = data.oMf[model.getFrameId('left_link3')]
                            p5 = data.oMf[model.getFrameId('left_link5')]
                            raw_d = coal.distance(
                                raw_meshes['left_link3'], coal.Transform3s(p3.rotation, p3.translation),
                                raw_meshes['left_link5'], coal.Transform3s(p5.rotation, p5.translation),
                                coal.DistanceRequest(), coal.DistanceResult(),
                            )
                            assert hit.minimum_distance <= raw_d + 1e-9

        # Live guarded_step sweep across full J4 & J5 perimeter & tightest corners completes with zero holds.
        sim.reset_to_home()
        holds_before = sim.holds
        for j4, j5 in ((-1.57, -1.57), (1.57, -1.57), (1.57, 1.57), (-1.57, 1.57), (-0.25, -1.15), (-0.5236, 0.0)):
            for side in SIDES:
                g = sim.home_q[side].copy()
                g[3], g[4] = j4, j5
                sim.submit(JointTarget(side, dict(zip(sim.arm_joints[side], g, strict=True))))
                for _ in range(150):
                    sim.step()
                    if sim.trajectory is None:
                        break
                assert sim.trajectory is None
        assert sim.holds == holds_before

        # Real same-arm fold-back self-collisions MUST still be 100% caught.
        for ql in (
            np.array([0.0, 1.1345, np.deg2rad(5.0), -1.57, 0.0, 0.0]),
            np.array([0.0, np.deg2rad(175.0), np.deg2rad(5.0), -0.5236, 0.0, 0.0]),
            np.array([0.0, 1.1345, np.deg2rad(3.0), -0.5236, 0.0, 0.0]),
        ):
            q_self = {s: sim.home_q[s].copy() for s in SIDES}
            q_self['left'] = ql
            sim.grippers.publish(sim.station)
            assert not sim.station.check(q_self).safe
    finally:
        sim.close()
