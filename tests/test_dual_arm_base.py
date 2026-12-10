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


def test_dual_arm_controls_idle_throttling_and_immediate_wake(tmp_path, monkeypatch):
    pytest.importorskip('PySide6')
    from queue import Empty, SimpleQueue
    from types import SimpleNamespace
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters import dual_arm_qt
    from xense_motion_viewer.adapters.dual_arm_qt import DualArmControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    station_dir = _write_rizon4r_fixture(tmp_path)
    sim = DualArmSimulation(station_dir)

    publishes = []
    events = SimpleQueue()

    def fake_publish(state, visible, *, open_viewer=False, follow_live=False):
        drained = []
        while True:
            try:
                drained.append(events.get_nowait())
            except Empty:
                break
        publishes.append((state.time, visible, open_viewer, drained))
        return True

    display = SimpleNamespace(
        events=events,
        renderer=SimpleNamespace(recording=SimpleNamespace(_xmv_server=object())),
        worker=SimpleNamespace(publish=fake_publish),
    )

    clock = [10.0]
    monkeypatch.setattr(dual_arm_qt, 'monotonic', lambda: clock[0])

    controls = DualArmControls(sim, display)
    controls.window.render_timer.stop()
    try:
        # Initial frame and startup protection event were published immediately.
        assert len(publishes) == 1
        assert publishes[0][3] and sim.protection in publishes[0][3][0][1]

        fk_calls = []
        ik_calls = []
        orig_fk_set = controls.window.fk_status.setText
        orig_ik_set = controls.window.ik_status.setText
        monkeypatch.setattr(controls.window.fk_status, 'setText', lambda text: (fk_calls.append(text), orig_fk_set(text)))
        monkeypatch.setattr(controls.window.ik_status, 'setText', lambda text: (ik_calls.append(text), orig_ik_set(text)))

        # 1 full second (100 ticks at 100 Hz) completely idle: 0 publishes, 0 label repaints.
        for _ in range(100):
            clock[0] += 0.01
            controls.refresh()
        assert len(publishes) == 1
        assert len(fk_calls) == 0
        assert len(ik_calls) == 0

        # 1. Joint motion wakes publishing & status labels immediately, then goes idle again once settled.
        controls.duration.setValue(0.1)
        ctrl = controls.window.left_joints.controls[-1]
        ctrl.spin.setValue(ctrl.value() + 1.0)
        for _ in range(20):
            clock[0] += 0.01
            controls.refresh()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None
        after_motion = len(publishes)
        assert after_motion > 1
        assert len(fk_calls) > 0 and len(ik_calls) > 0
        fk_after_motion, ik_after_motion = len(fk_calls), len(ik_calls)
        for _ in range(25):
            clock[0] += 0.01
            controls.refresh()
        assert len(publishes) == after_motion
        assert len(fk_calls) == fk_after_motion
        assert len(ik_calls) == ik_after_motion

        # 2. Gripper motion wakes publishing while moving and returns to idle once settled.
        assert controls.gripper_panel is not None
        controls.gripper_panel.sliders['left'].setValue(500)
        for _ in range(80):
            clock[0] += 0.01
            controls.refresh()
        after_gripper = len(publishes)
        assert after_gripper > after_motion
        for _ in range(25):
            clock[0] += 0.01
            controls.refresh()
        assert len(publishes) == after_gripper

        # 3. Collision toggle immediately publishes visibility changes.
        controls.window.collision_toggle.click()
        assert len(publishes) == after_gripper + 1 and publishes[-1][1] is True
        controls.window.collision_toggle.click()
        assert len(publishes) == after_gripper + 2 and publishes[-1][1] is False

        # 4. Event logging immediately triggers a publish on the next refresh.
        before_event = len(publishes)
        controls.log_event('discrete test event')
        clock[0] += 0.01
        controls.refresh()
        assert len(publishes) == before_event + 1
        assert any(msg == 'discrete test event' for _, msg, _ in publishes[-1][3])

        # 5. open_viewer button immediately publishes with open_viewer=True.
        before_open = len(publishes)
        controls.window.open_viewer.click()
        assert len(publishes) == before_open + 1 and publishes[-1][2] is True
    finally:
        controls.window.close()
        app.processEvents()


def test_fk_slider_continuous_retargeting_zero_3s_lag(tmp_path, monkeypatch):
    """Interactive FK edits step immediately by joint velocity limits without 3s queuing."""
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters.dual_arm_qt import DualArmControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    station_dir = _write_seeed_fixture(tmp_path)
    sim = DualArmSimulation(station_dir)
    # Match production stations' 3.0 s default_trajectory_duration_s.
    sim.duration = 3.0
    controls = DualArmControls(sim)
    controls.window.render_timer.stop()
    try:
        # 1. 1-degree micro-jog finishes immediately (<= 2 ticks = 20 ms, never 300 ticks / 3 s).
        ctrl_l = controls.window.left_joints.controls[0]
        start_deg = ctrl_l.value()
        ctrl_l.spin.setValue(start_deg + 1.0)
        assert not controls.pending_joints
        for ticks in range(1, 10):
            controls.refresh()
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and ticks <= 2
        np.testing.assert_allclose(np.rad2deg(sim.q['left'][0]), start_deg + 1.0, atol=1e-2)

        # 2. Rapid continuous dragging + reversal updates goal immediately every tick without queuing.
        ctrl_r = controls.window.right_joints.controls[5]
        r_start_deg = ctrl_r.value()
        for target_deg in (start_deg + 10.0, start_deg + 25.0, start_deg + 40.0):
            ctrl_l.spin.setValue(target_deg)
            assert not controls.pending_joints
            assert sim.trajectory is not None
            np.testing.assert_allclose(np.rad2deg(sim.trajectory.goal['left'][0]), target_deg, atol=1e-2)
            controls.refresh()
        # Concurrently drag right arm while left arm is still moving and reverse left arm back to +12 deg.
        ctrl_r.spin.setValue(r_start_deg + 15.0)
        ctrl_l.spin.setValue(start_deg + 12.0)
        assert not controls.pending_joints
        np.testing.assert_allclose(np.rad2deg(sim.trajectory.goal['left'][0]), start_deg + 12.0, atol=1e-2)
        np.testing.assert_allclose(np.rad2deg(sim.trajectory.goal['right'][5]), r_start_deg + 15.0, atol=1e-2)

        for _ in range(40):
            controls.refresh()
            assert sim.station.check(sim.q).safe
            if sim.trajectory is None:
                break
        assert sim.trajectory is None and sim.holds == 0
        np.testing.assert_allclose(np.rad2deg(sim.q['left'][0]), start_deg + 12.0, atol=1e-2)
        np.testing.assert_allclose(np.rad2deg(sim.q['right'][5]), r_start_deg + 15.0, atol=1e-2)
    finally:
        controls.window.close()
        app.processEvents()


@pytest.mark.parametrize('station_id', [
    'seeed-b601rs-taccap',
    'flexiv-rizon4-taccap',
    'flexiv-rizon4s-taccap',
    'flexiv-rizon4r-taccap',
])
def test_reset_to_home_recovers_from_collision_and_hold_and_publishes(station_id, monkeypatch):
    """Reset to home reliably resets arms & grippers from collision/hold states and wakes Rerun."""
    pytest.importorskip('PySide6')
    from queue import Empty, SimpleQueue
    from types import SimpleNamespace
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters.dual_arm_qt import DualArmControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    sim = DualArmSimulation(station_id)

    publishes = []
    events = SimpleQueue()

    def fake_publish(state, visible, *, open_viewer=False, follow_live=False):
        drained = []
        while True:
            try:
                drained.append(events.get_nowait())
            except Empty:
                break
        publishes.append((state.time, dict(state.joint_positions), drained))
        return True

    display = SimpleNamespace(
        events=events,
        renderer=SimpleNamespace(recording=SimpleNamespace(_xmv_server=object())),
        worker=SimpleNamespace(publish=fake_publish),
    )

    controls = DualArmControls(sim, display)
    controls.window.render_timer.stop()
    try:
        # 1. Drive into a RoboGuard collision intercept (downward into desktop/worktable) + close gripper.
        controls.gripper_panel.sliders['left'].setValue(250)
        down_pose = sim.snapshot().tcp_poses['left'].copy()
        down_pose[2, 3] = -0.15 if station_id == 'seeed-b601rs-taccap' else 0.60
        controls.submit(TcpTarget('left', down_pose), controls.routes.legacy)
        for _ in range(250):
            controls.refresh()
            if sim.holds > 0:
                break
        assert sim.holds >= 1
        assert not np.allclose(sim.q['left'], sim.home_q['left'], atol=1e-3)

        # Click Reset to home directly from the collision boundary.
        publishes_before = len(publishes)
        controls.window.home_button.click()
        assert len(publishes) == publishes_before + 1
        assert not sim.hold_reason and sim.trajectory is None and not sim.targets
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side], sim.home_q[side], atol=1e-9)
            np.testing.assert_allclose(controls.window.joints[side].q(), sim.home_q[side], atol=1e-3)
            np.testing.assert_allclose(
                sim.grippers.opening(side), sim.grippers.home_openings[side], atol=1e-6
            )
            assert controls.gripper_panel.sliders[side].value() == round(sim.grippers.home_openings[side] * 1000)
        assert sim.station.check(sim.q).safe

        # 2. Simulate a latched hold_reason while off-Home: home_button must remain enabled and recover cleanly.
        ctrl = controls.window.left_joints.controls[-1]
        step_deg = 5.0 if ctrl.value() + 5.0 <= ctrl.spin.maximum() else -5.0
        ctrl.spin.setValue(ctrl.value() + step_deg)
        for _ in range(20):
            controls.refresh()
            if sim.trajectory is None:
                break
        sim._hold('测试保持状态')
        controls.refresh()
        assert not controls.window.tabs.isEnabled()
        assert controls.window.home_button.isEnabled()

        publishes_before = len(publishes)
        controls.window.home_button.click()
        assert len(publishes) == publishes_before + 1
        assert sim.hold_reason == ''
        assert controls.window.tabs.isEnabled()
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side], sim.home_q[side], atol=1e-9)
        assert sim.station.check(sim.q).safe

        # 3. Switching to Follow tab and clicking Reset to home clears Follow state and resets cleanly.
        controls.window.tabs.setCurrentIndex(controls.follow_index)
        assert controls.follow.active
        controls.gripper_panel.sliders['right'].setValue(400)
        publishes_before = len(publishes)
        controls.window.home_button.click()
        assert len(publishes) == publishes_before + 1
        assert not controls.follow.anchors and not controls.follow.targets
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side], sim.home_q[side], atol=1e-9)
            np.testing.assert_allclose(
                sim.grippers.opening(side), sim.grippers.home_openings[side], atol=1e-6
            )
    finally:
        controls.window.close()
        app.processEvents()


@pytest.mark.parametrize('station_id', [
    'seeed-b601rs-taccap',
    'flexiv-rizon4-taccap',
    'flexiv-rizon4s-taccap',
    'flexiv-rizon4r-taccap',
])
def test_elite_style_target_retention_sliding_and_dual_arm_independence(station_id):
    """Verify Elite-style collision behavior across all 4 stations:
    1. Target passes through desktop while arm holds safely outside barrier without clearing target.
    2. Tangential sliding along tabletop boundary with horizontal component while target stays below table.
    3. Dual-arm independence: left arm blocked by desktop never cancels or stalls right arm's legal goal.
    """
    sim = DualArmSimulation(station_id)
    try:
        start_l = sim.snapshot().tcp_poses['left'].copy()
        start_r = sim.snapshot().tcp_poses['right'].copy()
        below_z = -0.10 if station_id == 'seeed-b601rs-taccap' else 0.65

        # 1. Target below tabletop: arm stops safely outside barrier, target is retained in snapshot().targets.
        down_goal = start_l.copy()
        down_goal[2, 3] = below_z
        sim.submit(TcpTarget('left', down_goal))
        for _ in range(250):
            sim.step()
            assert sim.station.check(sim.q).safe
            if sim.holds > 0:
                break
        assert sim.holds == 1
        assert sim.collision_held['left'] and not sim.collision_held['right']
        # Step 40 more ticks while pressed into barrier: target remains retained, no hold spam, safe pose held.
        holds_at_contact = sim.holds
        for _ in range(40):
            sim.step()
            assert sim.station.check(sim.q).safe
        state_held = sim.snapshot()
        assert 'left' in state_held.targets
        np.testing.assert_allclose(state_held.targets['left'], down_goal, atol=1e-12)
        assert sim.holds == holds_at_contact
        stop_z = float(state_held.tcp_poses['left'][2, 3])
        assert stop_z > (0.0 if station_id == 'seeed-b601rs-taccap' else 0.75)

        # 2. Tangential sliding: goal slightly below safe boundary with +80 mm horizontal Y shift slides cleanly.
        slide_goal = start_l.copy()
        slide_goal[2, 3] = stop_z - 0.015
        slide_goal[1, 3] = start_l[1, 3] + 0.080
        y_before = float(sim.snapshot().tcp_poses['left'][1, 3])
        sim.submit(TcpTarget('left', slide_goal))
        for _ in range(120):
            sim.step()
            assert sim.station.check(sim.q).safe
        y_after = float(sim.snapshot().tcp_poses['left'][1, 3])
        assert (y_after - y_before) >= 0.040, f'{station_id} tangential slide too small: {(y_after - y_before) * 1000:.1f} mm'
        assert 'left' in sim.snapshot().targets
        np.testing.assert_allclose(sim.snapshot().targets['left'], slide_goal, atol=1e-12)

        # 3. Dual-arm independence: left arm stays blocked against tabletop while right arm executes legal target.
        sim.submit(TcpTarget('left', down_goal))
        r_goal = start_r.copy()
        r_goal[2, 3] += 0.040
        sim.submit(TcpTarget('right', r_goal))
        for _ in range(60):
            sim.step()
            assert sim.station.check(sim.q).safe
        state_both = sim.snapshot()
        assert 'left' in state_both.targets and 'right' in state_both.targets
        np.testing.assert_allclose(state_both.targets['left'], down_goal, atol=1e-12)
        np.testing.assert_allclose(state_both.tcp_poses['right'][:3, 3], r_goal[:3, 3], atol=0.001)
    finally:
        sim.close()


@pytest.mark.parametrize('station_id', [
    'seeed-b601rs-taccap',
    'flexiv-rizon4-taccap',
    'flexiv-rizon4s-taccap',
    'flexiv-rizon4r-taccap',
])
def test_elite_style_follow_no_reanchor_drift_no_event_spam_and_idle_throttle(station_id, monkeypatch):
    """Verify Follow zero-drift across barrier contact, edge-triggered event logging, idle throttle, and Reset."""
    pytest.importorskip('PySide6')
    from queue import Empty, SimpleQueue
    from types import SimpleNamespace
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters import dual_arm_qt
    from xense_motion_viewer.adapters.dual_arm_qt import DualArmControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    sim = DualArmSimulation(station_id)

    publishes = []
    all_events = []
    events = SimpleQueue()

    def fake_publish(state, visible, *, open_viewer=False, follow_live=False):
        drained = []
        while True:
            try:
                ev = events.get_nowait()
                drained.append(ev)
                all_events.append(ev)
            except Empty:
                break
        publishes.append((state.time, dict(state.joint_positions), dict(state.targets), drained))
        return True

    display = SimpleNamespace(
        events=events,
        renderer=SimpleNamespace(recording=SimpleNamespace(_xmv_server=object())),
        worker=SimpleNamespace(publish=fake_publish),
    )

    clock = [10.0]
    monkeypatch.setattr(dual_arm_qt, 'monotonic', lambda: clock[0])

    controls = DualArmControls(sim, display)
    controls.window.render_timer.stop()
    try:
        # Switch to Follow tab and grab left virtual hand.
        controls.window.tabs.setCurrentIndex(controls.follow_index)
        assert controls.follow.active
        controls.follow.begin_grip('left')
        anchor_hand_0, anchor_tcp_0 = (
            controls.follow.anchors['left'][0].copy(),
            controls.follow.anchors['left'][1].copy(),
        )
        start_z = float(anchor_tcp_0[2, 3])

        # Press hand deeply into tabletop/virtual desktop (-0.55 m on Seeed, -0.40 m on Flexiv).
        push_dz = -0.55 if station_id == 'seeed-b601rs-taccap' else -0.40
        controls.follow.move_hand('left', (0.0, 0.0, push_dz))
        for _ in range(250):
            clock[0] += 0.01
            controls.refresh()
            assert sim.station.check(sim.q).safe
            if sim.collision_held['left']:
                break
        assert sim.collision_held['left']

        # Anchor MUST NOT be reanchored/drifted by barrier hold!
        np.testing.assert_allclose(controls.follow.anchors['left'][0], anchor_hand_0, atol=1e-12)
        np.testing.assert_allclose(controls.follow.anchors['left'][1], anchor_tcp_0, atol=1e-12)
        assert 'left' in controls.state.targets
        np.testing.assert_allclose(controls.state.targets['left'][2, 3], start_z + push_dz, atol=1e-6)

        # Hold stationary inside obstacle for 60 ticks (600 ms): ZERO event spam and ZERO idle display publishes!
        events_at_hold = len(all_events)
        publishes_at_hold = len(publishes)
        for _ in range(60):
            clock[0] += 0.01
            controls.refresh()
            assert sim.station.check(sim.q).safe
        assert len(all_events) == events_at_hold, f'Event spam while held: {all_events[events_at_hold:]}'
        assert len(publishes) == publishes_at_hold, 'Idle throttling failed while held stationary against barrier'

        # Lift hand back by -push_dz (exact original hand pose): arm lifts off smoothly back to start_z!
        controls.follow.move_hand('left', (0.0, 0.0, -push_dz))
        for _ in range(250):
            clock[0] += 0.01
            controls.refresh()
            assert sim.station.check(sim.q).safe
        assert not sim.collision_held['left']
        assert len(publishes) > publishes_at_hold
        np.testing.assert_allclose(controls.state.tcp_poses['left'][2, 3], start_z, atol=0.002)

        # Press down again, then verify Reset to home recovers cleanly and immediately publishes to Rerun.
        controls.follow.move_hand('left', (0.0, 0.0, push_dz))
        for _ in range(250):
            clock[0] += 0.01
            controls.refresh()
            if sim.collision_held['left']:
                break
        publishes_before_home = len(publishes)
        controls.window.home_button.click()
        assert len(publishes) == publishes_before_home + 1
        assert not any(sim.collision_held.values())
        assert not controls.follow.anchors and not controls.follow.targets
        for side in SIDES:
            np.testing.assert_allclose(sim.q[side], sim.home_q[side], atol=1e-9)
    finally:
        controls.window.close()
        app.processEvents()
