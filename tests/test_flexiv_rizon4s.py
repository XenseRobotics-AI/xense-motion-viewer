"""End-to-end integration and RoboGuard safety tests for Flexiv Rizon4s · TacCap."""
from __future__ import annotations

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
from xense_motion_viewer.stations import STATION_ASSETS, discover_sim_stations
from xense_motion_viewer.urdf import URDFModel

STATION_ID = 'flexiv-rizon4s-taccap'
EXPECTED_LABEL = 'Flexiv Rizon4s · TacCap'
EXPECTED_SHA256 = 'ee7a49b00898b7bf4c17e036ce5f28fd0f6b4d68d3aace7b23ac44eb6dc50431'

STATIC_FRAMES = {
    'q235_base_link',
    'q235_stand_link',
    'worktable_link',
    'left_arm_controller_link',
    'right_arm_controller_link',
    'head_camera_link',
    'head_rs_camera_link',
}


def _expected_arm_frames(side: str) -> set[str]:
    return (
        {f'{side}_base_link'}
        | {f'{side}_link{i}' for i in range(1, 8)}
        | {
            f'{side}_tool_taccap_mount_link',
            f'{side}_tool_taccap_base_link',
            f'{side}_tool_taccap_motor_link',
            f'{side}_tool_taccap_camera_body_link',
            f'{side}_tool_taccap_left_finger_link',
            f'{side}_tool_taccap_right_finger_link',
        }
    )


def _subprocess_env() -> dict[str, str]:
    env = dict(os.environ)
    env['QT_QPA_PLATFORM'] = 'offscreen'
    return env


def test_discovery_and_cli_list_models():
    discovered = discover_sim_stations()
    assert discovered.get(STATION_ID) == EXPECTED_LABEL

    pytest.importorskip('PySide6')
    result = subprocess.run(
        [sys.executable, '-m', 'xense_motion_viewer.qt', '--list-models'],
        env=_subprocess_env(),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert f'{STATION_ID}: {EXPECTED_LABEL}' in result.stdout


def test_collision_profile_coverage_and_allowed_pair_redlines():
    profile_path = STATION_ASSETS / STATION_ID / 'collision.json'
    profile = json.loads(profile_path.read_text(encoding='utf-8'))

    assert profile['schema'] == 1
    assert profile['urdf_sha256'] == EXPECTED_SHA256
    assert 0.005 <= profile['margin_m'] <= 0.02
    assert 0.0005 <= profile['self_margin_m'] <= 0.005
    assert 0.05 <= profile['detection_distance_m'] <= 0.08

    present_frames = {shape['frame'] for shape in profile['shapes']}
    expected_frames = STATIC_FRAMES | _expected_arm_frames('left') | _expected_arm_frames('right')
    assert expected_frames <= present_frames

    for shape in profile['shapes']:
        if shape['type'] == 'convex':
            assert 4 <= len(shape['vertices']) <= 256
            assert 4 <= len(shape['faces']) <= 2 * len(shape['vertices']) - 4

    left_frames = _expected_arm_frames('left')
    right_frames = _expected_arm_frames('right')
    for pair in profile['allowed_link_pairs']:
        a, b = pair
        pair_set = {a, b}
        # Never disable cross-arm pairs
        assert not ((a in left_frames and b in right_frames) or (a in right_frames and b in left_frames)), pair
        # Never disable arm-to-worktable or arm-to-head/base/controller pairs
        assert 'worktable_link' not in pair_set, pair
        assert 'head_camera_link' not in pair_set and 'head_rs_camera_link' not in pair_set, pair
        assert 'q235_base_link' not in pair_set, pair
        assert 'left_arm_controller_link' not in pair_set and 'right_arm_controller_link' not in pair_set, pair
        # Only arm base_link may be paired with q235_stand_link
        if 'q235_stand_link' in pair_set:
            other = (pair_set - {'q235_stand_link'}).pop()
            assert other in {'left_base_link', 'right_base_link'}, pair


def test_startup_fk_precision_and_home_gripper_openings():
    sim = DualArmSimulation(STATION_ID)
    try:
        assert sim.spec.urdf_sha256 == EXPECTED_SHA256
        assert sim.station is not None
        assert len(sim.arm_joints['left']) == 7 and len(sim.arm_joints['right']) == 7

        # Required frames fully present
        present = {s['frame'] for s in sim.station.collision.shapes}
        assert set(sim.spec.collision.required_frames) <= present

        # FK agreement across snapshot(), URDFModel, and RoboGuard Station.pose()
        desc = sim.describe()
        urdf = URDFModel(desc)
        state = sim.snapshot()
        links = urdf.link_transforms(state.joint_positions)
        for side in SIDES:
            tool = desc.tool_frames[side]
            tcp_urdf = links[tool.parent_link] @ tool.link_from_tool
            tcp_rg = sim.world_from_base[side] @ sim.station.pose(side, sim.q[side])
            np.testing.assert_allclose(tcp_urdf, state.tcp_poses[side], atol=1e-6)
            np.testing.assert_allclose(tcp_rg, state.tcp_poses[side], atol=1e-6)

        # Home pose is safe across 100%, 50%, and 0% gripper openings
        for opening in (1.0, 0.5, 0.0):
            for side in SIDES:
                sim.submit(sim.grippers.target(side, opening))
            for _ in range(80):
                sim.step()
            for side in SIDES:
                np.testing.assert_allclose(sim.grippers.opening(side), opening, atol=1e-4)
                expanded = sim.grippers.expanded()
                r_val = expanded[f'{side}_tool_taccap_right_finger_joint']
                l_val = expanded[f'{side}_tool_taccap_left_finger_joint']
                np.testing.assert_allclose(l_val, -r_val, atol=1e-9)
            assert not sim.grippers.blocked
            hit = sim.station.check(sim.q)
            assert hit.safe and hit.clearance > 0.01
    finally:
        sim.close()


def test_fk_trajectories_and_ik_straight_line_tracking():
    sim = DualArmSimulation(STATION_ID)
    try:
        # Single-arm FK joint trajectory
        sim.duration = 0.25
        goal_l = sim.home_q['left'].copy()
        goal_l[-1] += np.deg2rad(6.0)
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], goal_l, strict=True))))
        for _ in range(50):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.completed == 1 and sim.holds == 0
        np.testing.assert_allclose(sim.q['left'], goal_l, atol=1e-8)
        np.testing.assert_allclose(sim.q['right'], sim.home_q['right'], atol=1e-8)

        # Dual-arm FK joint trajectory
        goal_r = sim.home_q['right'].copy()
        goal_r[-1] -= np.deg2rad(6.0)
        both_pos = dict(zip(sim.arm_joints['left'], sim.home_q['left'], strict=True))
        both_pos.update(zip(sim.arm_joints['right'], goal_r, strict=True))
        sim.submit(JointTarget('both', both_pos))
        for _ in range(50):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.completed == 2 and sim.holds == 0
        np.testing.assert_allclose(sim.q['left'], sim.home_q['left'], atol=1e-8)
        np.testing.assert_allclose(sim.q['right'], goal_r, atol=1e-8)

        # IK straight-line TCP stepping (+/-30 mm on left arm)
        sim.reset_to_home()
        start_pose = sim.snapshot().tcp_poses['left'].copy()
        for delta_z in (-0.030, 0.030):
            base_pose = sim.snapshot().tcp_poses['left'].copy()
            target_pose = base_pose.copy()
            target_pose[2, 3] += delta_z
            sim.submit(TcpTarget('left', target_pose))
            for _ in range(25):
                sim.step()
                cur = sim.snapshot().tcp_poses['left']
                np.testing.assert_allclose(cur[:2, 3], base_pose[:2, 3], atol=0.001, rtol=0)
            np.testing.assert_allclose(sim.snapshot().tcp_poses['left'][:3, 3], target_pose[:3, 3], atol=0.001)
        np.testing.assert_allclose(sim.snapshot().tcp_poses['left'][:3, 3], start_pose[:3, 3], atol=0.001)
        assert sim.ik_successes > 0 and sim.ik_failures == 0 and sim.holds == 0
    finally:
        sim.close()


def test_roboguard_worktable_interception_and_retreat():
    sim = DualArmSimulation(STATION_ID)
    try:
        table_goal = sim.snapshot().tcp_poses['left'].copy()
        table_goal[2, 3] = 0.65  # below z=0.75 worktable surface
        sim.submit(TcpTarget('left', table_goal))
        for _ in range(300):
            sim.step()
            if sim.holds > 0:
                break
        assert sim.holds >= 1
        assert not sim.hold_reason
        hit = sim.station.check(sim.q)
        assert hit.safe
        assert hit.pair is not None and any('worktable_link' in name for name in hit.pair)

        # Direct upward retreat recovers cleanly without resetting
        retreat_pose = sim.snapshot().tcp_poses['left'].copy()
        z_held = retreat_pose[2, 3]
        retreat_pose[2, 3] += 0.050
        holds_before = sim.holds
        sim.submit(TcpTarget('left', retreat_pose))
        for _ in range(50):
            sim.step()
        assert sim.holds == holds_before
        assert sim.snapshot().tcp_poses['left'][2, 3] >= z_held + 0.045
        assert sim.station.check(sim.q).safe
    finally:
        sim.close()


def test_roboguard_cross_arm_interception_preflight_and_retreat():
    sim = DualArmSimulation(STATION_ID)
    try:
        # 1. Runtime joint-space cross-arm interception + direct retreat
        sim.duration = 2.0
        q_cross = sim.home_q['left'].copy()
        q_cross[0] = -1.6
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], q_cross, strict=True))))
        for _ in range(400):
            sim.step()
            if sim.holds > 0 or sim.trajectory is None:
                break
        assert sim.holds >= 1 and not sim.hold_reason
        hit = sim.station.check(sim.q)
        assert hit.safe
        pair_names = set(hit.pair or ()) | set(getattr(sim.rejected_path, 'pair', None) or ())
        assert any(n.startswith('left_') for n in pair_names) and any(n.startswith('right_') for n in pair_names)

        holds_before = sim.holds
        q_retreat = sim.q['left'].copy()
        q_retreat[0] += 0.4
        sim.duration = 0.5
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], q_retreat, strict=True))))
        for _ in range(100):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.holds == holds_before and sim.station.check(sim.q).safe

        # 2. Dual-arm 'both' preflight rejects cross-arm collision path up front
        sim.reset_to_home()
        both_cross = dict(zip(sim.arm_joints['left'], q_cross, strict=True))
        both_cross.update(zip(sim.arm_joints['right'], sim.home_q['right'], strict=True))
        with pytest.raises(ValueError, match='轨迹预检拦截'):
            sim.submit(JointTarget('both', both_cross))

        # 3. Cartesian fingertip-to-fingertip cross-arm interception + direct retreat
        sim.reset_to_home()
        holds_before_stage = sim.holds
        q_stage = sim.home_q['left'].copy()
        q_stage[0] = 0.6
        sim.duration = 1.0
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], q_stage, strict=True))))
        for _ in range(250):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.holds == holds_before_stage

        holds_before_cart = sim.holds
        l_goal = sim.snapshot().tcp_poses['left'].copy()
        l_goal[:3, 3] = sim.snapshot().tcp_poses['right'][:3, 3]
        sim.submit(TcpTarget('left', l_goal))
        for _ in range(300):
            sim.step()
            if sim.holds > holds_before_cart or not sim.targets:
                break
        assert sim.holds > holds_before_cart and not sim.hold_reason
        hit_cart = sim.station.check(sim.q)
        assert hit_cart.safe
        assert hit_cart.pair is not None
        assert any(n.startswith('left_') for n in hit_cart.pair) and any(n.startswith('right_') for n in hit_cart.pair)

        l_ret = sim.snapshot().tcp_poses['left'].copy()
        y_held = l_ret[1, 3]
        l_ret[1, 3] += 0.060
        holds_before = sim.holds
        sim.submit(TcpTarget('left', l_ret))
        for _ in range(60):
            sim.step()
        assert sim.holds == holds_before
        assert sim.snapshot().tcp_poses['left'][1, 3] >= y_held + 0.055
        assert sim.station.check(sim.q).safe
    finally:
        sim.close()


def test_qt_offscreen_smoke_and_rrd_recording(tmp_path):
    pytest.importorskip('PySide6')
    pytest.importorskip('rerun')
    pytest.importorskip('trimesh')

    rrd_path = tmp_path / 'flexiv_rizon4s_smoke.rrd'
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
    assert rrd_path.is_file() and rrd_path.stat().st_size > 0
