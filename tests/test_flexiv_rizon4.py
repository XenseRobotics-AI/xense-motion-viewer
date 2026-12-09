"""End-to-end tests for the Flexiv Rizon4 dual-arm tabletop (TacCap RS00) station."""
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

STATION_ID = 'flexiv-rizon4-taccap'
EXPECTED_LABEL = 'Flexiv Rizon4 · TacCap'
EXPECTED_URDF_SHA256 = 'd04609fe8b589bb6e6575e90bde43a96f89078c8b79a661a0ad2c0706f41e710'

REQUIRED_STATIC_FRAMES = {
    'worktable_link',
    'q235_base_link',
    'q235_stand_link',
    'left_arm_controller_link',
    'right_arm_controller_link',
    'head_camera_link',
    'head_rs_camera_link',
}


def _expected_side_frames(side: str) -> set[str]:
    prefix = f'{side}_comp_Rizon4_Rizon4-062123'
    arm_links = {f'{prefix}_base_link'} | {f'{prefix}_link{i}' for i in range(1, 8)}
    taccap_links = {
        f'{side}_tool_taccap_mount_link',
        f'{side}_tool_taccap_base_link',
        f'{side}_tool_taccap_motor_link',
        f'{side}_tool_taccap_camera_body_link',
        f'{side}_tool_taccap_left_finger_link',
        f'{side}_tool_taccap_right_finger_link',
    }
    return arm_links | taccap_links


def test_station_discovery_and_cli_list_models():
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


def test_collision_profile_coverage_and_allowed_pair_policy():
    profile_path = STATION_ASSETS / STATION_ID / 'collision.json'
    profile = json.loads(profile_path.read_text(encoding='utf-8'))
    assert profile['schema'] == 1
    assert profile['urdf_sha256'] == EXPECTED_URDF_SHA256

    present_frames = {shape['frame'] for shape in profile['shapes']}
    expected_frames = REQUIRED_STATIC_FRAMES | _expected_side_frames('left') | _expected_side_frames('right')
    assert expected_frames <= present_frames

    # Every convex shape must stay within RoboGuard's 4..256 vertex contract.
    for shape in profile['shapes']:
        if shape['type'] == 'convex':
            assert 4 <= len(shape['vertices']) <= 256
            assert 4 <= len(shape['faces']) <= 2 * len(shape['vertices']) - 4

    left_frames = _expected_side_frames('left')
    right_frames = _expected_side_frames('right')
    moving_left = left_frames - {'left_comp_Rizon4_Rizon4-062123_base_link'}
    moving_right = right_frames - {'right_comp_Rizon4_Rizon4-062123_base_link'}

    # Allowed pairs must never exempt cross-arm, arm-to-table, moving-arm-to-stand, or non-adjacent arm links.
    for a, b in profile['allowed_link_pairs']:
        pair = {a, b}
        assert not ((a in left_frames and b in right_frames) or (a in right_frames and b in left_frames)), (
            f'Cross-arm pair must not be allowed: {pair}'
        )
        assert 'worktable_link' not in pair, f'Worktable pair must not be allowed: {pair}'
        if 'q235_stand_link' in pair or 'head_camera_link' in pair:
            other = (pair - {'q235_stand_link', 'head_camera_link'}).pop()
            assert other in {
                'left_comp_Rizon4_Rizon4-062123_base_link',
                'right_comp_Rizon4_Rizon4-062123_base_link',
            }, f'Moving arm link must not be allowed against stand/head camera: {pair}'
        assert not (pair & (moving_left | moving_right) and pair & {
            'q235_base_link', 'left_arm_controller_link', 'right_arm_controller_link', 'head_rs_camera_link',
        }), f'Moving arm link must not be allowed against static fixture: {pair}'

        for side in SIDES:
            chain = [f'{side}_comp_Rizon4_Rizon4-062123_base_link'] + [
                f'{side}_comp_Rizon4_Rizon4-062123_link{i}' for i in range(1, 8)
            ]
            if a in chain and b in chain:
                assert abs(chain.index(a) - chain.index(b)) == 1, f'Non-adjacent arm pair allowed: {pair}'


def test_fk_ik_grippers_and_home_clearances():
    sim = DualArmSimulation(STATION_ID)
    try:
        assert sim.spec.urdf_sha256 == EXPECTED_URDF_SHA256
        assert len(sim.arm_joints['left']) == 7 and len(sim.arm_joints['right']) == 7

        # Home pose is safe across 0% / 50% / 100% gripper openings
        for opening in (1.0, 0.5, 0.0):
            sim.grippers.positions = {
                sim.grippers.drivers[side]: float(
                    np.interp(opening, sim.grippers.knots[side][:, 0], sim.grippers.knots[side][:, 1])
                )
                for side in SIDES
            }
            sim.grippers.targets = sim.grippers.positions.copy()
            sim.grippers.publish(sim.station)
            q_full = sim.grippers._station_full_q(sim.station, sim.q)
            res = sim.station.collision.check(q_full)
            assert res.safe and res.clearance > 0.01, f'Home unsafe at opening={opening}: {res}'
        sim.reset_to_home()

        # FK agreement between snapshot().tcp_poses, URDFModel.link_transforms(), and station.pose()
        desc = sim.describe()
        urdf = URDFModel(desc)
        state = sim.snapshot()
        links = urdf.link_transforms(state.joint_positions)
        for side in SIDES:
            tool = desc.tool_frames[side]
            tcp_urdf = links[tool.parent_link] @ tool.link_from_tool
            np.testing.assert_allclose(tcp_urdf, state.tcp_poses[side], atol=1e-6)
            tcp_rg = sim.world_from_base[side] @ sim.station.pose(side, sim.q[side])
            np.testing.assert_allclose(tcp_rg, state.tcp_poses[side], atol=1e-6)

        # Single-arm FK joint trajectory
        sim.duration = 0.25
        left_goal = sim.q['left'].copy()
        left_goal[-1] += np.deg2rad(5.0)
        sim.submit(JointTarget('left', dict(zip(sim.arm_joints['left'], left_goal, strict=True))))
        for _ in range(40):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.completed == 1 and sim.holds == 0
        np.testing.assert_allclose(sim.q['left'], left_goal, atol=1e-8)

        # Dual-arm FK joint trajectory (with RoboGuard preflight)
        both_pos = {}
        for side in SIDES:
            goal = sim.home_q[side].copy()
            goal[-1] -= np.deg2rad(5.0)
            both_pos.update(zip(sim.arm_joints[side], goal, strict=True))
        sim.submit(JointTarget('both', both_pos))
        for _ in range(50):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.completed == 2 and sim.holds == 0
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side][-1], sim.home_q[side][-1] - np.deg2rad(5.0), atol=1e-8)

        # Straight-line Cartesian IK tracking (+/-30 mm)
        sim.reset_to_home()
        for side, delta_x in (('left', -0.030), ('right', 0.030)):
            start_pose = sim.snapshot().tcp_poses[side].copy()
            goal_pose = start_pose.copy()
            goal_pose[0, 3] += delta_x
            sim.submit(TcpTarget(side, goal_pose))
            for _ in range(20):
                sim.step()
                cur = sim.snapshot().tcp_poses[side]
                np.testing.assert_allclose(cur[1:3, 3], start_pose[1:3, 3], atol=0.0005, rtol=0)
            np.testing.assert_allclose(sim.snapshot().tcp_poses[side][:3, 3], goal_pose[:3, 3], atol=0.0005)
        assert sim.ik_successes > 0 and sim.ik_failures == 0

        # Gripper opening/closing + mimic expansion + RoboGuard sync
        sim.reset_to_home()
        for target_opening in (0.0, 0.5, 1.0):
            sim.submit(sim.grippers.target('left', target_opening))
            sim.submit(sim.grippers.target('right', target_opening))
            for _ in range(80):
                sim.step()
                assert not sim.grippers.blocked
            for side in SIDES:
                np.testing.assert_allclose(sim.grippers.opening(side), target_opening, atol=1e-4)
            expanded = sim.grippers.expanded()
            for side in SIDES:
                r_val = expanded[f'{side}_tool_taccap_right_finger_joint']
                l_val = expanded[f'{side}_tool_taccap_left_finger_joint']
                np.testing.assert_allclose(l_val, -r_val, atol=1e-12)
    finally:
        sim.close()


def test_roboguard_worktable_and_cross_arm_interception_and_recovery():
    sim = DualArmSimulation(STATION_ID)
    try:
        # 1. Downward drive into worktable (z = 0.75) must be intercepted safely and allow immediate retreat
        holds_before = sim.holds
        start_pose = sim.snapshot().tcp_poses['left'].copy()
        table_goal = start_pose.copy()
        table_goal[2, 3] = 0.65
        sim.submit(TcpTarget('left', table_goal))
        for _ in range(250):
            sim.step()
            if sim.holds > holds_before:
                break
        assert sim.holds == holds_before + 1
        assert not sim.hold_reason
        chk_table = sim.station.check(sim.q)
        assert chk_table.safe
        assert chk_table.pair is not None and any('worktable_link' in name for name in chk_table.pair)

        stopped_pose = sim.snapshot().tcp_poses['left'].copy()
        retreat_pose = stopped_pose.copy()
        retreat_pose[2, 3] += 0.050
        holds_after_intercept = sim.holds
        sim.submit(TcpTarget('left', retreat_pose))
        for _ in range(60):
            sim.step()
        assert sim.holds == holds_after_intercept
        assert sim.station.check(sim.q).safe
        assert sim.snapshot().tcp_poses['left'][2, 3] > stopped_pose[2, 3] + 0.045

        # 2. Cross-arm approach must be intercepted safely and allow immediate outward retreat
        sim.reset_to_home()
        holds_before = sim.holds
        l_pose = sim.snapshot().tcp_poses['left'].copy()
        r_pose = sim.snapshot().tcp_poses['right'].copy()
        mid_y = 0.5 * (l_pose[1, 3] + r_pose[1, 3])
        l_goal = l_pose.copy()
        r_goal = r_pose.copy()
        l_goal[1, 3] = mid_y - 0.10
        r_goal[1, 3] = mid_y + 0.10
        sim.submit(TcpTarget('left', l_goal))
        sim.submit(TcpTarget('right', r_goal))
        for _ in range(250):
            sim.step()
            if sim.holds > holds_before:
                break
        assert sim.holds == holds_before + 1
        assert not sim.hold_reason
        chk_cross = sim.station.check(sim.q)
        assert chk_cross.safe
        assert chk_cross.pair is not None
        assert any('left_' in name for name in chk_cross.pair)
        assert any('right_' in name for name in chk_cross.pair)

        l_stop = sim.snapshot().tcp_poses['left'].copy()
        r_stop = sim.snapshot().tcp_poses['right'].copy()
        l_retreat = l_stop.copy()
        r_retreat = r_stop.copy()
        l_retreat[1, 3] += 0.050
        r_retreat[1, 3] -= 0.050
        holds_after_intercept = sim.holds
        sim.submit(TcpTarget('left', l_retreat))
        sim.submit(TcpTarget('right', r_retreat))
        for _ in range(60):
            sim.step()
        assert sim.holds == holds_after_intercept
        assert sim.station.check(sim.q).safe
        l_after = sim.snapshot().tcp_poses['left']
        r_after = sim.snapshot().tcp_poses['right']
        assert (l_after[1, 3] - r_after[1, 3]) > (l_stop[1, 3] - r_stop[1, 3]) + 0.080
    finally:
        sim.close()


def test_qt_offscreen_smoke_and_rrd_recording(tmp_path):
    pytest.importorskip('PySide6')
    pytest.importorskip('rerun')
    pytest.importorskip('trimesh')

    rrd_path = tmp_path / f'{STATION_ID}.rrd'
    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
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
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert '"qt_smoke": "passed"' in result.stdout
    assert rrd_path.is_file() and rrd_path.stat().st_size > 0
