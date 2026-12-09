from pathlib import Path
import os
import subprocess
import sys

import numpy as np
import pytest

pytest.importorskip('libpytianji')
pytest.importorskip('xense_description')
pytest.importorskip('xense_roboguard')

from xense_motion_viewer.adapters.tianji import GROUPS, MODELS, SIDES, TianjiSimulation
from xense_motion_viewer.control import JointTarget, TcpTarget
from xense_motion_viewer.stations import STATION_ASSETS
from xense_motion_viewer.urdf import URDFModel
from xense_description.assets import ASSET_ROOT


@pytest.mark.parametrize('model', MODELS)
def test_feedback_in_station_frame_and_named_joint_order(model):
    sim = TianjiSimulation(model)
    try:
        # TianjiArmConfig.left/right_home_joint_position_rad in LeRobot, in A/B order.
        home = np.array([[90, -60, -90, -90, 60, 0, 0], [-90, -60, 90, -90, -60, 0, 0]])
        np.testing.assert_allclose(np.rad2deg(sim.q), home, atol=.01)
        left, right = np.deg2rad(home + [[-1, 2, 1, 2, -2, 1, -2], [2, 1, -1, 1, 2, -1, 1]])
        names = GROUPS['left'] + GROUPS['right']
        sim.duration = .4
        # Reverse the map order to exercise the public named-input boundary.
        sim.submit(JointTarget('both', dict(reversed(list(zip(names, [*left, *right], strict=True))))))
        # Submitting and sampling leave the simulation stationary until XMV takes a step.
        np.testing.assert_allclose(np.rad2deg(sim.q), home, atol=.01)
        first = sim.snapshot()
        assert sim.snapshot().time == first.time
        for _ in range(500):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.completed == sim.trajectory_sequence
        state = sim.snapshot()
        np.testing.assert_allclose([state.joint_positions[n] for n in names], [*left, *right], atol=.0003)
        desc = sim.describe()
        source = STATION_ASSETS / 'tianji-bare' if model == 'tianji-bare' else ASSET_ROOT
        assert desc.urdf_path.is_relative_to(source)
        if sim.station:
            assert sim.station.urdf == desc.urdf_path
            assert sim.station.profile.is_file()
        urdf = URDFModel(desc)
        if model == 'tianji-wuji':
            assert desc.urdf_path.name == 'humanoid-tianji-m6ccs-wujihand2-table.urdf'
            assert 'worktable_link' in urdf.links
        links = urdf.link_transforms(state.joint_positions)
        for side, suffix in zip(SIDES, ('L', 'R'), strict=True):
            tool = desc.tool_frames[side]
            tcp = links[tool.parent_link] @ tool.link_from_tool
            np.testing.assert_allclose(tcp, state.tcp_poses[side], atol=1e-5, rtol=0)
            if sim.station:
                arm_q = [state.joint_positions[n] for n in GROUPS[side]]
                np.testing.assert_allclose(links['Base_' + suffix] @ sim.station.pose(side, arm_q), tcp, atol=1e-12)
        if sim.station:
            # Fine internal envelopes can be attached to Pinocchio joint frames.
            # Compare every rendered envelope to the native scene at the same q.
            q = sim.station.station_q(np.array(list(state.joint_positions.values())).reshape(2, 7))
            placements = sim.station.collision.placements(q)
            for mesh, native in zip(desc.collision_meshes, placements, strict=True):
                np.testing.assert_allclose(links[mesh.parent_link] @ mesh.link_from_mesh,
                                           native.homogeneous, atol=1e-9)
        else:
            assert '不可用' in sim.protection
            assert any(layer == 'visual' for layer, _ in urdf.load_geometry())
    finally:
        sim.close()


def test_joint_trajectory_can_land_on_urdf_limit():
    sim = TianjiSimulation('tianji-bare')
    try:
        target = dict(zip(GROUPS['left'], sim.q[0], strict=True))
        first = GROUPS['left'][0]
        target[first] = sim.capabilities().joints[first].lower
        sim.submit(JointTarget('left', target))
        for _ in range(sim.trajectory.ticks):
            sim.step()
        assert sim.completed == sim.trajectory_sequence and not sim.hold_reason
        assert sim.snapshot().joint_positions[first] == target[first]
    finally:
        sim.close()


def test_wuji_wrist_jog_reaches_goal_with_station_protection():
    sim = TianjiSimulation('tianji-wuji')
    try:
        sim.duration = .75
        left = sim.q[0].copy()
        left[5] = np.deg2rad(-25)
        sim.submit(JointTarget('left', dict(zip(GROUPS['left'], left, strict=True))))
        for _ in range(100):
            sim.step()
            if sim.trajectory is None:
                break
        assert sim.station is not None and sim.station.check(sim.q).safe
        assert not sim.hold_reason and sim.holds == 0
        np.testing.assert_allclose(sim.q[0], left, atol=1e-8)
    finally:
        sim.close()


def test_wuji_tcp_speed_limits_match_default_elite_station():
    pytest.importorskip('libpyelite')
    from xense_motion_viewer.collision import GuardedStationSimulation

    elite = GuardedStationSimulation(end_effector='taccap', collision_profile='auto')
    sim = TianjiSimulation('tianji-wuji')
    try:
        for arm in elite.arms.values():
            assert sim.tcp_linear_limit == arm.config.max_linear_velocity
            assert sim.tcp_angular_limit == arm.config.max_angular_velocity
    finally:
        sim.close()


def test_wuji_projected_reference_drives_the_certified_step(monkeypatch):
    sim = TianjiSimulation()
    native = sim.station.guard
    phases = []

    class ObservedGuard:
        def begin_tick(self, inputs, dt):
            phases.append('begin')
            np.testing.assert_array_equal([i.q for i in inputs], sim.q)
            np.testing.assert_array_equal([i.reference for i in inputs], sim.reference)
            return native.begin_tick(inputs, dt)

        def project_reference(self, context, inputs):
            phases.append('project')
            self.inputs = inputs
            self.requested = np.array([i.reference for i in inputs])
            self.projected = native.project_reference(context, inputs)
            return self.projected

        def certify_step(self, context, inputs, candidate):
            phases.append('certify')
            self.candidate = np.array(candidate)
            self.certified = native.certify_step(context, inputs, candidate)
            return self.certified

        def __getattr__(self, name):
            return getattr(native, name)

    guard = ObservedGuard()
    monkeypatch.setattr(sim.station, 'guard', guard)
    try:
        pose = sim.q[0].copy()
        pose[0] = np.deg2rad(104.)
        sim.submit(JointTarget('left', dict(zip(GROUPS['left'], pose, strict=True))))
        for _ in range(sim.trajectory.ticks):
            sim.step()
        assert guard.inputs[0].joint_mode and not guard.projected.ran

        goal = sim.snapshot().tcp_poses['left'].copy()
        goal[2, 3] -= .060
        sim.submit(TcpTarget('left', goal))
        for _ in range(100):
            phases.clear()
            previous = sim.q.copy()
            if 'right' not in sim.targets and sim.snapshot().tcp_poses['left'][2, 3] < goal[2, 3] + .050:
                right_goal = sim.snapshot().tcp_poses['right'].copy()
                right_goal[0, 3] += .040
                sim.submit(TcpTarget('right', right_goal))
            sim.step()
            assert phases == ['begin', 'project', 'certify']
            left, right = guard.inputs
            assert left.active and left.pending and not left.joint_mode
            assert left.joint_motion_limits and right.active == right.pending
            np.testing.assert_allclose(sim.world_from_base['left'] @ np.reshape(left.goal, (4, 4)), goal)
            assert guard.projected.ran
            np.testing.assert_allclose(guard.candidate, guard.projected.reference, atol=1e-10, rtol=0)
            np.testing.assert_array_equal(sim.q, guard.certified.q)
            if sim.holds:
                break
        assert sim.holds == 1
        assert np.max(np.abs(guard.candidate - guard.requested)) > 1e-5
        assert np.max(np.abs(sim.q[1] - previous[1])) > 1e-5
        np.testing.assert_array_equal(sim.reference, sim.q)
        assert not sim.targets and sim.station.check(sim.q).safe
    finally:
        sim.close()


def test_wuji_guarded_tcp_preserves_straight_line_and_follow_speed():
    sim = TianjiSimulation()
    try:
        for dx in (.030, -.030):
            start = sim.snapshot().tcp_poses['left'].copy()
            goal = start.copy()
            goal[0, 3] += dx
            sim.submit(TcpTarget('left', goal))
            for _ in range(13):
                sim.step()
                pose = sim.snapshot().tcp_poses['left']
                np.testing.assert_allclose(pose[1:3, 3], start[1:3, 3], atol=.0003, rtol=0)
                np.testing.assert_allclose(pose[:3, :3], goal[:3, :3], atol=.001, rtol=0)
            np.testing.assert_allclose(pose[:3, 3], goal[:3, 3], atol=.0003, rtol=0)
        assert sim.holds == 0
    finally:
        sim.close()


def test_explicit_off_is_visible_and_bad_profile_cannot_start(tmp_path):
    sim = TianjiSimulation(collision_profile='off')
    try:
        assert sim.station is None and '已手动关闭' in sim.protection
    finally:
        sim.close()
    with pytest.raises(FileNotFoundError):
        TianjiSimulation(collision_profile=str(tmp_path/'absent.json'))


@pytest.mark.parametrize('record', [False, True], ids=['controls', 'recording'])
def test_production_qt_motion_and_collision(tmp_path, record):
    pytest.importorskip('PySide6')
    if record:
        for module in ('rerun', 'trimesh', 'collada'):
            pytest.importorskip(module)
    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
    probe = Path(__file__).with_name('tianji_qt_probe.py')
    args = [sys.executable, str(probe), str(tmp_path)]
    if record:
        args.append('--record')
    result = subprocess.run(args, env=env, capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr


def test_unreachable_wuji_follow_can_reverse_without_sync(monkeypatch):
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters.tianji_qt import TianjiControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    sim = TianjiSimulation('tianji-wuji')
    controls = TianjiControls(sim)
    window = controls.window
    window.render_timer.stop()
    try:
        window.tabs.setCurrentIndex(controls.follow_index)
        follow = controls.follow
        follow.begin_grip('left')
        follow.move_hand('left', [.30, 0., 0.])
        for _ in range(700):
            controls.refresh()
            if sim.ik_failures:
                break
        assert sim.ik_failures == 1 and 'IK 拒绝' in window.receipt_status.text()
        assert window.tabs.isEnabled() and not sim.targets and not follow.targets
        accepted = sim.q.copy()
        tcp = sim.snapshot().tcp_poses['left'].copy()
        for _ in range(20):
            controls.refresh()
        np.testing.assert_array_equal(sim.q, accepted)
        follow.move_hand('left', [-.015, 0., 0.])
        for _ in range(65):
            controls.refresh()
        np.testing.assert_allclose(sim.snapshot().tcp_poses['left'][:3, 3], tcp[:3, 3] - [.015, 0., 0.], atol=.0003)
        assert sim.ik_failures == 1 and sim.station.check(sim.q).safe
        np.testing.assert_array_equal(sim.q[1], accepted[1])
        # A fresh FK command can also take over from the active TCP command.
        window.tabs.setCurrentIndex(0)
        controls.home()
        assert sim.trajectory is not None and not sim.targets
    finally:
        window.close()


def test_invalid_candidate_keeps_pose_and_distinguishes_limits_from_faults(monkeypatch):
    from xense_motion_viewer.control import TcpTarget

    sim = TianjiSimulation('tianji-bare')
    try:
        accepted = sim.q.copy()
        command = TcpTarget('left', sim.snapshot().tcp_poses['left'])
        candidate = accepted.copy()
        candidate[0, 0] = sim.upper[0, 0] + .01
        monkeypatch.setattr(sim, '_cartesian_reference', lambda goals: candidate)
        sim.submit(command)
        sim.step()
        np.testing.assert_array_equal(sim.q, accepted)
        assert not sim.hold_reason and '关节限位' in sim.last_rejection and not sim.targets
        candidate[0, 0] = np.nan
        sim.submit(command)
        sim.step()
        np.testing.assert_array_equal(sim.q, accepted)
        with pytest.raises(ValueError, match='非有限'):
            sim.submit(command)
    finally:
        sim.close()


def test_follow_keeps_grips_and_discards_stale_targets_on_collision(monkeypatch):
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters.tianji_qt import TianjiControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    sim = TianjiSimulation()
    controls = TianjiControls(sim)
    controls.window.render_timer.stop()
    try:
        pose = sim.q[0].copy()
        pose[0] = np.deg2rad(104.)
        sim.submit(JointTarget('left', dict(zip(GROUPS['left'], pose, strict=True))))
        for _ in range(sim.trajectory.ticks):
            sim.step()

        controls.window.tabs.setCurrentIndex(controls.follow_index)
        follow = controls.follow
        for side in SIDES:
            follow.begin_grip(side)
        def ticks(count):
            for _ in range(count):
                controls.refresh()

        right_start = sim.snapshot().tcp_poses['right'][0, 3]
        follow.move_hand('left', [0., 0., -.060])
        start_z = sim.snapshot().tcp_poses['left'][2, 3]
        for _ in range(100):
            ticks(1)
            if start_z - sim.snapshot().tcp_poses['left'][2, 3] >= .010:
                break
        assert start_z - sim.snapshot().tcp_poses['left'][2, 3] >= .010 and sim.holds == 0
        # The other hand still has an outstanding goal when the left is intercepted.
        follow.move_hand('right', [.040, 0., 0.])
        follow.angular_rates['right'][2] = .01
        ticks(100)
        assert 0 < sim.snapshot().tcp_poses['right'][0, 3] - right_start < .039
        assert sim.holds == 1 and controls.window.tabs.isEnabled()
        assert set(follow.anchors) == set(SIDES) and not follow.targets
        assert not follow.angular_rates['right'].any()
        accepted = sim.q.copy()
        ticks(25)
        np.testing.assert_array_equal(sim.q, accepted)
        assert sim.holds == 1 and sim.station.check(sim.q).safe

        follow.move_hand('left', [0., 0., -.010])
        ticks(40)
        assert sim.holds == 2 and sim.station.check(sim.q).safe
        before = sim.snapshot().tcp_poses['left'][:3, 3].copy()
        follow.move_hand('left', [0., 0., .005])
        ticks(35)
        np.testing.assert_allclose(sim.snapshot().tcp_poses['left'][:3, 3], before + [0., 0., .005], atol=.0003)
        np.testing.assert_allclose(sim.q[1], accepted[1], atol=1e-10)
        assert sim.holds == 2
        follow.end_grip('right')
        follow.begin_grip('right')
        before = sim.snapshot().tcp_poses['right'][:3, 3].copy()
        follow.move_hand('right', [.003, 0., 0.])
        ticks(35)
        np.testing.assert_allclose(sim.snapshot().tcp_poses['right'][:3, 3], before + [.003, 0., 0.], atol=.0003)
    finally:
        controls.window.close()


def test_follow_applies_current_drag_on_each_control_tick(monkeypatch):
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication
    from xense_motion_viewer.adapters.tianji_qt import TianjiControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    controls = TianjiControls(TianjiSimulation('tianji-wuji'))
    window = controls.window
    try:
        window.render_timer.stop()
        window.tabs.setCurrentIndex(controls.follow_index)
        controls.follow.begin_grip('left')
        start = controls.state.tcp_poses['left'][0, 3]
        controls.follow.move_hand('left', [.003, 0., 0.])
        controls.refresh()
        forward = controls.state.tcp_poses['left'][0, 3]
        assert start < forward < start + .003
        controls.follow.move_hand('left', [-.006, 0., 0.])
        controls.refresh()
        assert controls.state.tcp_poses['left'][0, 3] < forward
    finally:
        window.close()
