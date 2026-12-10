"""Qt inputs and step clock for config-driven offline dual-arm workcells."""
from __future__ import annotations

import json
from queue import Empty, SimpleQueue
import sys
from time import monotonic

import numpy as np
from PySide6.QtWidgets import QDoubleSpinBox, QMessageBox
from libpyelite.sim import pose_to_xyz_rpy

from ..control import JointTarget, RobotSession, TcpTarget
from ..follow import FollowInput, QtInputRoutes
from ..station_window import StationWindow
from ..urdf import xyz_rpy
from .dual_arm import DualArmSimulation, SIDES
from .elite import _LatestDisplay, _open_recording_viewer, _recording
from .elite_follow import VirtualHandsPage
from .elite_gripper import make_gripper_panel


class _StationDisplay:
    """Coalesce poses like Elite/Tianji while preserving discrete control events."""

    def __init__(self, renderer, instance_id: str, port: int, hz: int):
        self.renderer = renderer
        self.instance_id = instance_id
        self.events: SimpleQueue = SimpleQueue()
        self.port = port
        self.worker = _LatestDisplay(self.render, self.finish, hz=hz, open_callback=self.reopen)

    def reopen(self, state, visible):
        def keyframe():
            self.renderer.refresh_static(self.instance_id)
            self.renderer._last_poses.clear()
            self.renderer._frames[self.instance_id].clear()
            self.renderer.set_collision_visible(visible, force=True)
            self.renderer.update(self.instance_id, state)
        return _open_recording_viewer(self.renderer.recording, self.port, prepare=keyframe)

    def write_events(self):
        import rerun as rr
        recording = self.renderer.recording
        while True:
            try:
                at, message, values = self.events.get_nowait()
            except Empty:
                return
            recording.set_time(self.renderer.timeline, duration=at)
            components = [rr.TextLog(message)]
            if values:
                components.append(rr.AnyValues(**values))
            recording.log(f'{self.instance_id}/events', *components)

    def render(self, state, visible):
        self.write_events()
        self.renderer.set_collision_visible(visible)
        self.renderer.update(self.instance_id, state)

    def finish(self):
        recording = self.renderer.recording
        try:
            self.write_events()
            recording.flush(timeout_sec=2)
        except RuntimeError as exc:
            if not (str(exc).startswith('gRPC connection to rerun+') and str(exc).endswith('gracefully disconnected')):
                raise
        finally:
            recording.disconnect()


class DualArmControls:
    """Drive DualArmSimulation from the shared StationWindow and publish accepted feedback."""

    def __init__(self, sim: DualArmSimulation, display: _StationDisplay | None = None, *, xyz_range: float = 0.3):
        self.sim = sim
        self.display = display
        self.session = RobotSession(sim)
        self.routes = QtInputRoutes(self.session)
        self.state = sim.snapshot()
        limits = self.session.capabilities.joints
        bounds = {
            side: [(limits[n].lower, limits[n].upper) for n in sim.arm_joints[side]]
            for side in SIDES
        }
        self.window = w = StationWindow(
            sim.label,
            sim.describe().urdf_path,
            sim.protection,
            sim.display_joint_names,
            bounds,
            self.state.tcp_poses,
            xyz_range=xyz_range,
        )
        w.mesh_status.setText(
            f'离线仿真 · 手动 TCP 上限 {sim.tcp_linear_limit * 1000:g} mm/s，'
            f'{np.rad2deg(sim.tcp_angular_limit):.0f}°/s'
        )
        w.runtime, w.session = self, self.session

        self.duration = QDoubleSpinBox()
        self.duration.setRange(0.1, 60.0)
        self.duration.setValue(sim.duration)
        self.duration.setSuffix(' s')
        w.sync_button.setText('停止并同步反馈')
        w.home_button.setText('Reset to home · 恢复启动姿态（仿真重置）')

        self.pending_joints: dict[str, np.ndarray] = {}
        self.synced: dict[tuple[str, str], tuple[np.ndarray, np.ndarray]] = {}
        self.follow = FollowInput(
            self.routes.follow,
            lambda side: sim.snapshot().tcp_poses[side],
            period=sim.period,
            rate_hz=1.0 / sim.period,
        )
        self.panel = VirtualHandsPage(self.follow, self.routes.follow, w.receipt_status.setText)
        self.follow_index = w.tabs.addTab(self.panel, 'Follow · 虚拟手柄')
        w.follow_panel = self.panel

        self.gripper_panel = None
        if sim.grippers is not None and sim.grippers.drivers:
            self.gripper_panel = make_gripper_panel(
                self.routes.legacy,
                sim.grippers,
                {side: w.joints[side].widget.layout() for side in SIDES},
                ik_layouts={side: w.poses[side].widget.layout() for side in SIDES},
                follow_layouts=self.panel.gripper_layouts,
                follow_inputs=self.routes.follow,
            )
            w.gripper_panel = self.gripper_panel
            w.ik_gripper_panel = self.gripper_panel.ik
            w.follow_gripper_panel = self.gripper_panel.follow

        w.tabs.currentChanged.connect(self.select_tab)
        w.joint_edit.connect(self.edit_joints)
        w.joint_apply.connect(self.apply_joints)
        w.tcp_apply.connect(self.apply_tcp)
        w.synchronize.connect(self.stop)
        w.home_requested.connect(self.home)
        w.closing.connect(self.close)
        w.open_viewer.setEnabled(
            display is not None and getattr(display.renderer.recording, '_xmv_server', None) is not None
        )
        self._last_fk_text: str | None = None
        self._last_ik_text: str | None = None
        self._event_seq = 0
        self._last_published_event_seq = 0
        self._last_published_signature = None
        self._last_published_visible: bool | None = None
        if display is not None:
            w.open_viewer.clicked.connect(
                lambda: self._publish_display(self.state, w.collision_toggle.isChecked(), open_viewer=True)
            )
            w.collision_toggle.toggled.connect(
                lambda checked: self._publish_display(self.state, checked)
            )
        w.collision_toggle.setEnabled(bool(display and sim.station))

        self.completed = sim.completed
        self.last_rejection = sim.rejections
        self.last_hold = 0
        self._was_collision_held = False
        self._last_collision_pair: tuple[str, str] | None = None
        self.collision = self.clearance = self.last_reason = ''
        self.last_check = -1.0
        self.log_event(sim.protection)
        self.sync(self.state)
        w.render_timer.timeout.connect(self.refresh)
        w.render_timer.start(10)
        self.refresh()

    def sync(self, state):
        joints = {
            side: np.array([state.joint_positions[n] for n in self.sim.arm_joints[side]], dtype=float)
            for side in SIDES
        }
        self.window.sync_controls(joints, state.tcp_poses)
        for side in SIDES:
            self.synced['joint', side] = (self.window.joints[side].q(), joints[side])
            self.synced['tcp', side] = (self.window.poses[side].values(), pose_to_xyz_rpy(state.tcp_poses[side]))
        if self.gripper_panel is not None:
            self.gripper_panel.sync()

    def _sync_settled(self, state):
        joints = {
            side: np.array([state.joint_positions[n] for n in self.sim.arm_joints[side]], dtype=float)
            for side in SIDES
        }
        for side in SIDES:
            dragging_joint = any(c.slider.isSliderDown() for c in self.window.joints[side].controls)
            if not dragging_joint:
                self.window.joints[side].set_q(joints[side])
                self.synced['joint', side] = (self.window.joints[side].q(), joints[side])
            self.window.poses[side].include_pose(state.tcp_poses[side])
            self.window.poses[side].set_pose(state.tcp_poses[side])
            self.synced['tcp', side] = (self.window.poses[side].values(), pose_to_xyz_rpy(state.tcp_poses[side]))
        if self.gripper_panel is not None:
            self.gripper_panel.sync()

    def select_tab(self, index: int):
        self.pending_joints.clear()
        selected = index == self.follow_index
        self.routes.select('follow' if selected else 'qt')
        self.panel.set_active(selected)
        if self.gripper_panel is not None:
            self.gripper_panel.refresh()

    def stop(self):
        self.pending_joints.clear()
        self.follow.reset()
        self.sim.stop_motion()
        self.state = self.sim.snapshot()
        self._was_collision_held = False
        self._last_collision_pair = None
        self.collision = ''
        self.last_check = -1.0
        self.sync(self.state)
        self.window.tabs.setEnabled(True)
        self.window.home_button.setEnabled(True)
        self.window.receipt_status.setText('双臂已停稳，输入已同步至模拟反馈')

    def home(self):
        self.pending_joints.clear()
        self.follow.reset()
        try:
            with self.routes.lease.guard():
                self.sim.reset_to_home()
        except (RuntimeError, ValueError) as exc:
            self.window.receipt_status.setText(f'回 Home 被拒绝: {exc}')
            self.log_event(f'回 Home 被拒绝: {exc}')
            return
        self.state = self.sim.snapshot()
        self.completed = self.sim.completed
        self.last_reason = ''
        self.last_rejection = self.sim.rejections
        self.last_hold = self.sim.holds
        self._was_collision_held = False
        self._last_collision_pair = None
        self.collision = ''
        self.last_check = -1.0
        self.sync(self.state)
        self.window.tabs.setEnabled(True)
        self.window.home_button.setEnabled(True)
        self.window.receipt_status.setText('已恢复启动姿态与夹爪，并同步控制反馈')
        self.log_event('已恢复启动姿态与夹爪')
        self._update_status(self.state)
        self._publish_display(self.state, self.window.collision_toggle.isChecked())

    def values(self, kind: str, side: str) -> np.ndarray:
        shown, exact = self.synced[kind, side]
        current = self.window.joints[side].q() if kind == 'joint' else self.window.poses[side].values()
        return np.where(current == shown, exact, current)

    def edit_joints(self, side: str):
        self.apply_joints(side)

    def apply_joints(self, side: str):
        selected = SIDES if side == 'both' else (side,)
        self.pending_joints.clear()
        self.send_joints({s: self.values('joint', s) for s in selected})

    def send_joints(self, arms: dict[str, np.ndarray]):
        positions = {
            n: float(q)
            for s, values in arms.items()
            for n, q in zip(self.sim.arm_joints[s], values, strict=True)
        }
        group = 'both' if len(arms) == 2 else next(iter(arms))
        self.submit(JointTarget(group, positions), self.routes.legacy)

    def apply_tcp(self, side: str):
        for s in SIDES if side == 'both' else (side,):
            values = self.values('tcp', s)
            if not self.submit(TcpTarget(s, xyz_rpy(values[:3], values[3:])), self.routes.legacy):
                break

    def submit(self, command, inputs) -> bool:
        try:
            self.sim.duration = self.duration.value()
            receipt = inputs.submit(command)
        except (RuntimeError, ValueError) as exc:
            self.window.receipt_status.setText(str(exc))
            self.log_event(str(exc))
            return False
        self.window.receipt_status.setText(f'已提交目标 #{receipt.sequence}')
        return True

    @staticmethod
    def _state_signature(state):
        return (
            tuple(state.joint_positions.items()),
            tuple((k, v.tobytes()) for k, v in state.tcp_poses.items()),
            tuple((k, v.tobytes()) for k, v in state.targets.items()),
            None if state.base_transform is None else state.base_transform.tobytes(),
        )

    def _publish_display(self, state, visible: bool, *, open_viewer: bool = False):
        if self.display is None:
            return
        visible = bool(visible)
        self.display.worker.publish(state, visible, open_viewer=open_viewer)
        self._last_published_signature = self._state_signature(state)
        self._last_published_visible = visible
        self._last_published_event_seq = self._event_seq

    def log_event(self, message: str, **values):
        if self.display is not None:
            self.display.events.put((self.sim.time, message, values))
            self._event_seq += 1

    def refresh(self):
        w, sim = self.window, self.sim
        try:
            following = self.follow.active and sim.trajectory is None and not sim.hold_reason
            if following:
                try:
                    self.follow.before_step()
                except (RuntimeError, ValueError) as exc:
                    self.panel.error(exc)
                    self.follow.clear_gestures()
            sim.step()
            if following:
                self.follow.after_step()
            self.state = state = sim.snapshot()
            reason = sim.hold_reason
            if reason:
                self.pending_joints.clear()
                if reason != self.last_reason:
                    self.follow.reset()
                    self.log_event(reason)
                w.receipt_status.setText(reason)
            elif sim.rejections != self.last_rejection:
                self.last_rejection = sim.rejections
                self.pending_joints.clear()
                w.receipt_status.setText(sim.last_rejection)
                if sim.holds == self.last_hold:
                    self.log_event(sim.last_rejection)
            elif sim.trajectory is None and self.pending_joints:
                pending, self.pending_joints = self.pending_joints, {}
                self.send_joints(pending)
            w.tabs.setEnabled(not reason)
            w.home_button.setEnabled(True)
            self.last_reason = reason
            if self.completed != sim.completed:
                self.completed = sim.completed
                if not self.pending_joints and not sim.targets and sim.trajectory is None:
                    self._sync_settled(state)
            if self.gripper_panel is not None:
                self.gripper_panel.refresh()
            self._update_status(state)
            if w.tabs.currentIndex() == self.follow_index:
                samples = {
                    side: {
                        'collision_hold': bool(sim.collision_held[side]),
                        'collision_limited': bool(sim.collision_limited[side]),
                    }
                    for side in SIDES
                }
                self.panel.show_feedback(state.tcp_poses, state.targets, samples)
            if self.display is not None:
                visible = w.collision_toggle.isChecked()
                signature = self._state_signature(state)
                has_events = (
                    self._event_seq != self._last_published_event_seq
                    or not self.display.events.empty()
                )
                if (
                    self._last_published_signature is None
                    or signature != self._last_published_signature
                    or visible != self._last_published_visible
                    or has_events
                ):
                    self._publish_display(state, visible)
        except (RuntimeError, ValueError) as exc:
            w.render_timer.stop()
            sim.close()
            w.tabs.setEnabled(False)
            w.home_button.setEnabled(False)
            w.sync_button.setEnabled(False)
            w.receipt_status.setText(f'仿真已停止，请重新启动 · {exc}')

    def _update_status(self, state):
        w, sim = self.window, self.sim
        q = {
            side: np.array([state.joint_positions[n] for n in sim.arm_joints[side]], dtype=float)
            for side in SIDES
        }
        if sim.station is not None:
            self.update_collision(q)
        feedback = '\n'.join(
            f'{s} J1–J{len(q[s])} [deg] ' + np.array2string(np.rad2deg(q[s]), precision=2)
            for s in SIDES
        )
        fk_text = f'{feedback}\n轨迹完成序号 {self.completed}  {self.clearance}\n{self.collision}'
        if fk_text != self._last_fk_text:
            w.fk_status.setText(fk_text)
            self._last_fk_text = fk_text
        tcp = '\n'.join(s + ' TCP [m] ' + np.array2string(state.tcp_poses[s][:3, 3], precision=4) for s in SIDES)
        ik_text = (
            f'{tcp}\nIK 成功 / 拒绝 {sim.ik_successes} / {sim.ik_failures}  '
            f'{self.clearance}\n{self.collision}'
        )
        if ik_text != self._last_ik_text:
            w.ik_status.setText(ik_text)
            self._last_ik_text = ik_text

    def update_collision(self, q: dict[str, np.ndarray]):
        station = self.sim.station
        now = monotonic()
        if now - self.last_check >= 0.2:
            hit = station.check(q, cutoff=station.collision.detection_distance)
            pose_status = '当前姿态安全' if hit.safe else '当前姿态已越过安全余量'
            self.clearance = (
                f'{pose_status} · 检测带内无物体对' if hit.pair is None else
                f"{pose_status} · {' ↔ '.join(hit.pair)} · 净余量 {hit.clearance * 1000:.3f} mm"
            )
            self.last_check = now
        is_held = any(self.sim.collision_held.values())
        hit = self.sim.last_collision
        current_pair = tuple(hit.pair) if (hit is not None and hit.pair) else None
        if current_pair is None and self.sim.rejected_path is not None and self.sim.rejected_path.pair:
            current_pair = tuple(self.sim.rejected_path.pair)

        if is_held:
            pair_text = ' ↔ '.join(current_pair) if current_pair else '检测带内无物体对'
            clearance_mm = hit.clearance * 1000.0 if hit is not None else 0.0
            rejected = self.sim.rejected_path
            if rejected is not None and not rejected.safe and rejected.pair:
                cause = f"候选路径受阻 · {' ↔ '.join(rejected.pair)} · 净余量 {rejected.clearance * 1000:.3f} mm"
            else:
                cause = f'屏障限位中 · {pair_text} · 净余量 {clearance_mm:.3f} mm'
            entered_or_changed = (
                not self._was_collision_held
                or current_pair != self._last_collision_pair
                or self.sim.holds > self.last_hold
            )
            self.collision = (
                f'RoboGuard 屏障限位中 #{self.sim.holds}（目标已保留） · {cause}\n'
                f'当前安全边界最近对 {pair_text} · 净余量 {clearance_mm:.3f} mm'
            )
            if entered_or_changed:
                self.last_hold = self.sim.holds
                self._was_collision_held = True
                self._last_collision_pair = current_pair
                self.window.receipt_status.setText(f'RoboGuard 屏障限位中（目标已保留） · {pair_text}')
                flat_q = np.concatenate([q[s] for s in SIDES]).tolist()
                self.log_event(
                    self.collision,
                    accepted_q_rad=flat_q,
                    trajectory=self.sim.failed_trajectory or 0,
                    clearance_m=hit.clearance if hit is not None else 0.0,
                )
        elif self._was_collision_held:
            self._was_collision_held = False
            self._last_collision_pair = None
            self.collision = 'RoboGuard 已解除限位 · 当前姿态安全'
            self.log_event(self.collision)
        elif self.sim.holds > self.last_hold:
            # Handle brief single-tick hold that already cleared before this refresh.
            self.last_hold = self.sim.holds
            pair_text = ' ↔ '.join(current_pair) if current_pair else '检测带内无物体对'
            clearance_mm = hit.clearance * 1000.0 if hit is not None else 0.0
            self.collision = (
                f'上次 RoboGuard 屏障限位 #{self.last_hold} · '
                f'最近对 {pair_text} · 净余量 {clearance_mm:.3f} mm'
            )
            flat_q = np.concatenate([q[s] for s in SIDES]).tolist()
            self.log_event(
                self.collision,
                accepted_q_rad=flat_q,
                trajectory=self.sim.failed_trajectory or 0,
                clearance_m=hit.clearance if hit is not None else 0.0,
            )

    def close(self):
        self.routes.close()
        self.sim.close()


def _exercise_no_show(app, controls: DualArmControls) -> dict:
    w, sim = controls.window, controls.sim
    w.render_timer.stop()
    controls.duration.setValue(0.2)

    # 1. FK edit + step
    ctrl = w.left_joints.controls[-1]
    step_deg = 1.0 if ctrl.value() + 1.0 <= ctrl.spin.maximum() else -1.0
    ctrl.spin.setValue(ctrl.value() + step_deg)
    assert controls.session.last_receipt.status == 'submitted'
    for _ in range(30):
        controls.refresh()
        if sim.trajectory is None:
            break
    assert sim.trajectory is None

    # 2. IK small step
    pose_ctrl = w.left_pose.controls['x']
    pose_ctrl.spin.setValue(pose_ctrl.value() + 0.005)
    for _ in range(5):
        controls.refresh()

    # 3. Gripper check (when present)
    gripper_checked = False
    if controls.gripper_panel is not None:
        controls.gripper_panel.sliders['left'].setValue(500)
        for _ in range(60):
            controls.refresh()
        gripper_checked = True

    # 4. Collision toggle check (when display + station present)
    collision_toggled = bool(controls.display is not None and sim.station is not None)
    assert w.collision_toggle.isEnabled() == collision_toggled
    if collision_toggled:
        w.collision_toggle.click()
        assert w.collision_toggle.isChecked()
        w.collision_toggle.click()
        assert not w.collision_toggle.isChecked()

    # 5. Stop & Home check
    controls.stop()
    w._reset_home()
    for _ in range(40):
        controls.refresh()
        if sim.trajectory is None:
            break
    app.processEvents()
    w.close()
    return {
        'qt_smoke': 'passed',
        'station': sim.id,
        'simulation_seconds': sim.snapshot().time,
        'joint_input_checked': True,
        'cartesian_input_checked': True,
        'gripper_input_checked': gripper_checked,
        'collision_toggle_checked': collision_toggled,
        'reset_checked': True,
    }


def run(app, model: str, args) -> int:
    instance_id = model if getattr(args, 'instance_id', 'elite_station') == 'elite_station' else args.instance_id
    sim = DualArmSimulation(model, collision_profile=args.collision_profile, instance_id=instance_id)
    recording = display = None
    display_error = None
    try:
        if args.save is not None or not args.no_viewer:
            from ..rerun_renderer import RerunRenderer
            recording = _recording(
                args.save,
                viewer_port=None if args.no_viewer else args.port,
                application_id=f'xense-motion-viewer-{sim.id}',
            )
            renderer = RerunRenderer(recording, timeline='sandbox_elapsed', compact=True, tcp_markers=True)
            renderer.add_robot(sim.describe())
            display = _StationDisplay(renderer, sim.describe().instance_id, args.port, args.display_hz)
        controls = DualArmControls(sim, display, xyz_range=args.xyz_range)
        if args.no_show:
            summary = _exercise_no_show(app, controls)
            print(json.dumps(summary))
            result = 0
        else:
            controls.window.show()
            result = app.exec()
    finally:
        sim.close()
        if display is not None:
            if not display.worker.close(timeout=3):
                display_error = '显示线程仍在退出，录制可能不完整'
            elif display.worker.stats.errors:
                display_error = display.worker.stats.last_error
        elif recording is not None:
            recording.disconnect()
    if display_error:
        print(display_error, file=sys.stderr)
        if not args.no_show:
            QMessageBox.warning(None, 'Rerun 显示或录制异常', display_error)
        return 1
    return result
