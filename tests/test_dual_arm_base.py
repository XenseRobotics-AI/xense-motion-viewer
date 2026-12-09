"""Tests for the config-driven Qt-only dual-arm + RoboGuard station base."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip('pinocchio')
pytest.importorskip('xense_description')
pytest.importorskip('xense_roboguard')

from xense_description import get_assembly_urdf

from xense_motion_viewer.adapters.dual_arm import DualArmSimulation, SIDES
from xense_motion_viewer.control import JointTarget, TcpTarget
from xense_motion_viewer.stations import discover_sim_stations
from xense_motion_viewer.urdf import URDFModel


def _write_rizon4r_fixture(root: Path) -> Path:
    """Create a temporary 7-DOF asymmetric (Rizon4 + Rizon4R) station + minimal RoboGuard profile."""
    station_dir = root / 'test-rizon4r'
    station_dir.mkdir(parents=True, exist_ok=True)
    urdf = get_assembly_urdf('assembly.forward_flexiv_rizon4r_taccap_table').resolve(strict=True)
    sha = hashlib.sha256(urdf.read_bytes()).hexdigest()

    collision = {
        'schema': 1,
        'urdf_sha256': sha,
        'margin_m': 0.01,
        'self_margin_m': 0.005,
        'detection_distance_m': 0.08,
        'qp_buffer_m': 0.001,
        'gain': 0.2,
        'allowed_link_pairs': [
            ['left_tool_taccap_base_link', 'left_tool_taccap_left_finger_link'],
            ['left_tool_taccap_base_link', 'left_tool_taccap_right_finger_link'],
            ['left_tool_taccap_left_finger_link', 'left_tool_taccap_right_finger_link'],
            ['right_tool_taccap_base_link', 'right_tool_taccap_left_finger_link'],
            ['right_tool_taccap_base_link', 'right_tool_taccap_right_finger_link'],
            ['right_tool_taccap_left_finger_link', 'right_tool_taccap_right_finger_link'],
        ],
        'shapes': [
            # Worktable top slab (z in [0, 0.75], x in [0.5035, 1.2035], y in [-0.6, 0.6])
            {
                'name': 'worktable/top',
                'frame': 'worktable_link',
                'group': 'static',
                'type': 'box',
                'size': [0.70, 1.20, 0.05],
                'xyz': [0.8535, 0.0, 0.725],
                'rpy': [0.0, 0.0, 0.0],
            },
            # Left/right tool & finger envelopes for guard verification
            {
                'name': 'left_eef/body',
                'frame': 'left_tool_taccap_base_link',
                'group': 'left',
                'type': 'box',
                'size': [0.08, 0.08, 0.10],
                'xyz': [0.0, 0.0, 0.06],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'left_eef/lfinger',
                'frame': 'left_tool_taccap_left_finger_link',
                'group': 'left',
                'type': 'box',
                'size': [0.03, 0.03, 0.08],
                'xyz': [0.0, 0.0, 0.05],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'left_eef/rfinger',
                'frame': 'left_tool_taccap_right_finger_link',
                'group': 'left',
                'type': 'box',
                'size': [0.03, 0.03, 0.08],
                'xyz': [0.0, 0.0, 0.05],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'right_eef/body',
                'frame': 'right_tool_taccap_base_link',
                'group': 'right',
                'type': 'box',
                'size': [0.08, 0.08, 0.10],
                'xyz': [0.0, 0.0, 0.06],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'right_eef/lfinger',
                'frame': 'right_tool_taccap_left_finger_link',
                'group': 'right',
                'type': 'box',
                'size': [0.03, 0.03, 0.08],
                'xyz': [0.0, 0.0, 0.05],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'right_eef/rfinger',
                'frame': 'right_tool_taccap_right_finger_link',
                'group': 'right',
                'type': 'box',
                'size': [0.03, 0.03, 0.08],
                'xyz': [0.0, 0.0, 0.05],
                'rpy': [0.0, 0.0, 0.0],
            },
        ],
    }
    (station_dir / 'collision.json').write_text(json.dumps(collision), encoding='utf-8')

    home = [2.7053, 1.1345, 0.8727, 2.0071, 0.8727, 2.2689, -1.9199]
    manifest = {
        'schema': 1,
        'id': 'test-rizon4r',
        'label': 'Test Flexiv Rizon4R · TacCap',
        'order': 40,
        'xense_description_assembly_id': 'assembly.forward_flexiv_rizon4r_taccap_table',
        'urdf_sha256': sha,
        'period_s': 0.01,
        'default_trajectory_duration_s': 0.5,
        'tcp_linear_limit_mps': 0.25,
        'tcp_angular_limit_radps': 1.0,
        'arms': {
            'left': {
                'base_link': 'comp_Rizon4_Rizon4-062123_base_link',
                'tool_link': 'left_tool_taccap_eef_link',
                'joints': [f'comp_Rizon4_Rizon4-062123_joint{i}' for i in range(1, 8)],
                'home_q_rad': home,
            },
            'right': {
                'base_link': 'comp_Rizon4R_Rizon4r-062124_base_link',
                'tool_link': 'right_tool_taccap_eef_link',
                'joints': [f'comp_Rizon4R_Rizon4r-062124_joint{i}' for i in range(1, 8)],
                'home_q_rad': home,
            },
        },
        'grippers': {
            'left': {
                'driver_joint': 'left_tool_taccap_right_finger_joint',
                'calibration': [[0.0, 0.0], [1.0, 0.5047492196767601]],
                'home_opening': 1.0,
                'max_velocity_radps': 1.0,
            },
            'right': {
                'driver_joint': 'right_tool_taccap_right_finger_joint',
                'calibration': [[0.0, 0.0], [1.0, 0.5047492196767601]],
                'home_opening': 1.0,
                'max_velocity_radps': 1.0,
            },
        },
        'collision': {
            'profile': 'collision.json',
            'required_frames': ['worktable_link', 'left_tool_taccap_base_link', 'right_tool_taccap_base_link'],
            'protection_label': 'RoboGuard 已启用 · Rizon4R 测试碰撞保护',
        },
    }
    (station_dir / 'station.json').write_text(json.dumps(manifest), encoding='utf-8')
    return station_dir


def _write_seeed_fixture(root: Path) -> Path:
    """Create a temporary 6-DOF tableless Seeed B601-RS station with a virtual z=0 desktop plane."""
    station_dir = root / 'test-seeed'
    station_dir.mkdir(parents=True, exist_ok=True)
    urdf = get_assembly_urdf('assembly.seeed_rebotb601rs_bi_taccap').resolve(strict=True)
    sha = hashlib.sha256(urdf.read_bytes()).hexdigest()

    collision = {
        'schema': 1,
        'urdf_sha256': sha,
        'margin_m': 0.01,
        'self_margin_m': 0.005,
        'detection_distance_m': 0.08,
        'qp_buffer_m': 0.001,
        'gain': 0.2,
        'allowed_link_pairs': [],
        'shapes': [
            # Virtual desktop plane attached to world root (z <= 0)
            {
                'name': 'virtual_desktop/slab',
                'frame': 'world',
                'group': 'static',
                'type': 'box',
                'size': [1.60, 1.60, 0.05],
                'xyz': [0.30, 0.0, -0.025],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'left_eef/body',
                'frame': 'left_tool_taccap_base_link',
                'group': 'left',
                'type': 'box',
                'size': [0.07, 0.07, 0.10],
                'xyz': [0.0, 0.0, 0.06],
                'rpy': [0.0, 0.0, 0.0],
            },
            {
                'name': 'right_eef/body',
                'frame': 'right_tool_taccap_base_link',
                'group': 'right',
                'type': 'box',
                'size': [0.07, 0.07, 0.10],
                'xyz': [0.0, 0.0, 0.06],
                'rpy': [0.0, 0.0, 0.0],
            },
        ],
    }
    (station_dir / 'collision.json').write_text(json.dumps(collision), encoding='utf-8')

    home = [0.0, 1.1345, 1.6581, -0.5236, 0.0, 0.0]
    manifest = {
        'schema': 1,
        'id': 'test-seeed',
        'label': 'Test Seeed B601-RS · TacCap',
        'order': 50,
        'xense_description_assembly_id': 'assembly.seeed_rebotb601rs_bi_taccap',
        'urdf_sha256': sha,
        'period_s': 0.01,
        'default_trajectory_duration_s': 0.5,
        'tcp_linear_limit_mps': 0.25,
        'tcp_angular_limit_radps': 1.0,
        'joint_velocity_cap_radps': 3.141592653589793,
        'arms': {
            'left': {
                'base_link': 'left_base_link',
                'tool_link': 'left_tool_taccap_eef_link',
                'joints': [f'left_joint{i}' for i in range(1, 7)],
                'home_q_rad': home,
            },
            'right': {
                'base_link': 'right_base_link',
                'tool_link': 'right_tool_taccap_eef_link',
                'joints': [f'right_joint{i}' for i in range(1, 7)],
                'home_q_rad': home,
            },
        },
        'grippers': {
            'left': {
                'driver_joint': 'left_tool_taccap_right_finger_joint',
                'calibration': [[0.0, 0.0], [1.0, 0.5047492196767601]],
                'home_opening': 1.0,
                'max_velocity_radps': 1.0,
            },
            'right': {
                'driver_joint': 'right_tool_taccap_right_finger_joint',
                'calibration': [[0.0, 0.0], [1.0, 0.5047492196767601]],
                'home_opening': 1.0,
                'max_velocity_radps': 1.0,
            },
        },
        'collision': {
            'profile': 'collision.json',
            'required_frames': ['world', 'left_tool_taccap_base_link', 'right_tool_taccap_base_link'],
            'protection_label': 'RoboGuard 已启用 · Seeed 虚拟桌面与双臂保护',
        },
    }
    (station_dir / 'station.json').write_text(json.dumps(manifest), encoding='utf-8')
    return station_dir


def test_discover_sim_stations_ordering_and_validation(tmp_path):
    _write_seeed_fixture(tmp_path)
    _write_rizon4r_fixture(tmp_path)
    discovered = discover_sim_stations(tmp_path)
    assert list(discovered.items()) == [
        ('test-rizon4r', 'Test Flexiv Rizon4R · TacCap'),
        ('test-seeed', 'Test Seeed B601-RS · TacCap'),
    ]


def test_asymmetric_7dof_fk_ik_grippers_and_roboguard(tmp_path):
    station_dir = _write_rizon4r_fixture(tmp_path)
    sim = DualArmSimulation(station_dir)
    try:
        desc = sim.describe()
        urdf = URDFModel(desc)
        state = sim.snapshot()
        links = urdf.link_transforms(state.joint_positions)

        # Verify FK matches URDFModel AND RoboGuard Station.pose() to machine precision
        for side in SIDES:
            tool = desc.tool_frames[side]
            tcp_urdf = links[tool.parent_link] @ tool.link_from_tool
            np.testing.assert_allclose(tcp_urdf, state.tcp_poses[side], atol=1e-10)
            tcp_rg = sim.world_from_base[side] @ sim.station.pose(side, sim.q[side])
            np.testing.assert_allclose(tcp_rg, state.tcp_poses[side], atol=1e-10)

        # Joint trajectory (both arms, asymmetric joint names)
        sim.duration = 0.25
        target_pos = {}
        for side in SIDES:
            goal = sim.q[side].copy()
            goal[-1] += np.deg2rad(5.0)
            target_pos.update(zip(sim.arm_joints[side], goal, strict=True))
        sim.submit(JointTarget('both', target_pos))
        for _ in range(40):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.completed == 1 and sim.holds == 0
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side][-1], sim.home_q[side][-1] + np.deg2rad(5.0), atol=1e-8)

        # Straight-line Cartesian IK tracking
        start_pose = sim.snapshot().tcp_poses['left'].copy()
        goal_pose = start_pose.copy()
        goal_pose[0, 3] -= 0.030
        sim.submit(TcpTarget('left', goal_pose))
        for _ in range(15):
            sim.step()
            cur = sim.snapshot().tcp_poses['left']
            np.testing.assert_allclose(cur[1:3, 3], start_pose[1:3, 3], atol=0.0005, rtol=0)
        np.testing.assert_allclose(sim.snapshot().tcp_poses['left'][:3, 3], goal_pose[:3, 3], atol=0.0005)
        assert sim.ik_successes > 0 and sim.ik_failures == 0

        # Unreachable Cartesian goal rejects cleanly without latching a fatal hold
        sim.stop_motion()
        far = sim.snapshot().tcp_poses['left'].copy()
        far[0, 3] += 2.0
        sim.submit(TcpTarget('left', far))
        for _ in range(250):
            sim.step()
            if sim.ik_failures > 0 or not sim.targets:
                break
        assert sim.ik_failures >= 1 and not sim.hold_reason

        # Gripper control & RoboGuard sync
        sim.submit(sim.grippers.target('left', 0.25))
        for _ in range(60):
            sim.step()
        np.testing.assert_allclose(sim.grippers.opening('left'), 0.25, atol=1e-4)
        np.testing.assert_allclose(sim.grippers.opening('right'), 1.0, atol=1e-4)

        # RoboGuard intercepts downward drive into the worktable and preserves a safe pose
        sim.reset_to_home()
        table_goal = sim.snapshot().tcp_poses['left'].copy()
        table_goal[2, 3] = 0.65  # below z=0.75 worktable top
        sim.submit(TcpTarget('left', table_goal))
        for _ in range(250):
            sim.step()
            if sim.holds > 0:
                break
        assert sim.holds >= 1
        assert sim.station.check(sim.q).safe
        assert not sim.hold_reason
    finally:
        sim.close()


def test_6dof_seeed_velocity_cap_and_virtual_desktop_guard(tmp_path):
    station_dir = _write_seeed_fixture(tmp_path)
    sim = DualArmSimulation(station_dir)
    try:
        assert len(sim.arm_joints['left']) == 6 and len(sim.arm_joints['right']) == 6
        # URDF specifies 40-50 rad/s; station manifest caps it at pi rad/s
        for side in SIDES:
            assert np.all(sim.velocity[side] <= np.pi + 1e-12)

        # Straight-line IK tracking on 6-DOF arm
        start_pose = sim.snapshot().tcp_poses['right'].copy()
        goal_pose = start_pose.copy()
        goal_pose[2, 3] -= 0.030
        sim.submit(TcpTarget('right', goal_pose))
        for _ in range(16):
            sim.step()
        np.testing.assert_allclose(sim.snapshot().tcp_poses['right'][:3, 3], goal_pose[:3, 3], atol=0.001)

        # Virtual desktop plane (z <= 0 on world frame) intercepts downward collision
        desk_goal = sim.snapshot().tcp_poses['left'].copy()
        desk_goal[2, 3] = -0.10
        sim.submit(TcpTarget('left', desk_goal))
        for _ in range(250):
            sim.step()
            if sim.holds > 0 or sim.ik_failures > 0:
                break
        assert sim.station.check(sim.q).safe
    finally:
        sim.close()


def test_required_frames_and_off_mode(tmp_path):
    station_dir = _write_rizon4r_fixture(tmp_path)
    sim_off = DualArmSimulation(station_dir, collision_profile='off')
    try:
        assert sim_off.station is None and '已手动关闭' in sim_off.protection
    finally:
        sim_off.close()

    # Dropping a required frame from collision.json must fail startup loudly
    col_path = station_dir / 'collision.json'
    col = json.loads(col_path.read_text(encoding='utf-8'))
    col['shapes'] = [s for s in col['shapes'] if s['frame'] != 'worktable_link']
    bad_path = station_dir / 'collision_missing_table.json'
    bad_path.write_text(json.dumps(col), encoding='utf-8')
    with pytest.raises(ValueError, match='worktable_link'):
        DualArmSimulation(station_dir, collision_profile=bad_path)


def test_qt_offscreen_dual_arm_controls_and_recording(tmp_path):
    pytest.importorskip('PySide6')
    pytest.importorskip('rerun')
    pytest.importorskip('trimesh')
    import os
    import subprocess
    import sys

    _write_rizon4r_fixture(tmp_path)
    rrd_path = tmp_path / 'rizon4r.rrd'
    script = (
        'from pathlib import Path; '
        'from xense_motion_viewer import qt, stations; '
        f'stations.STATION_ASSETS = Path({str(tmp_path)!r}); '
        f'raise SystemExit(qt.main(["--station", "test-rizon4r", "--no-viewer", "--no-show", "--save", {str(rrd_path)!r}], pick=False))'
    )
    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
    result = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert '"qt_smoke": "passed"' in result.stdout
    assert rrd_path.is_file() and rrd_path.stat().st_size > 0
