"""Qt inputs and feedback for a native, simulation-only Tianji controller."""
from time import monotonic

import numpy as np
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QCheckBox, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel, QPushButton,
    QTabWidget, QVBoxLayout, QWidget,
)
from pinocchio.rpy import matrixToRpy

from ..control import JointTarget, RobotSession, TcpTarget
from ..urdf import xyz_rpy
from .elite import _recording
from .tianji import GROUPS, HOME, SIDES, TianjiSimulation


def _spin(low, high, decimals, step):
    field = QDoubleSpinBox()
    field.setDecimals(decimals)
    field.setRange(low, high)
    field.setSingleStep(step)
    field.setKeyboardTracking(False)
    return field


class TianjiWindow(QWidget):
    def __init__(self, sim, renderer=None):
        super().__init__()
        self.sim = sim
        self.renderer = renderer
        self.session = RobotSession(sim)
        self.inputs = self.session.activate('qt')
        self.setWindowTitle(f'{sim.label} · 离线仿真')
        layout = QVBoxLayout(self)
        protection = QLabel(sim.protection)
        protection.setObjectName('protection')
        protection.setStyleSheet('font-weight: bold; color: ' + ('#247357' if sim.station else '#a24b13'))
        layout.addWidget(protection)
        self.controls = tabs = QTabWidget()
        layout.addWidget(tabs)
        self.fields = {}
        for kind, tab, rows in (
            ('joint', '关节 / 轨迹', [f'J{i} (°)' for i in range(1, 8)]),
            ('tcp', '工位坐标 TCP', ['X (m)', 'Y (m)', 'Z (m)', 'Roll (°)', 'Pitch (°)', 'Yaw (°)']),
        ):
            page = QWidget()
            grid = QGridLayout(page)
            tabs.addTab(page, tab)
            for row, label in enumerate(rows, 1):
                grid.addWidget(QLabel(label), row, 0)
            for col, side in enumerate(SIDES, 1):
                grid.addWidget(QLabel('左臂 A 目标' if side == 'left' else '右臂 B 目标'), 0, col)
                fields = []
                for i in range(len(rows)):
                    if kind == 'joint':
                        limits = self.session.capabilities.joints[GROUPS[side][i]]
                        # Round the editable degree limits inward to stay within the URDF radians.
                        low = np.ceil(np.rad2deg(limits.lower) * 1000) / 1000
                        high = np.floor(np.rad2deg(limits.upper) * 1000) / 1000
                        field = _spin(low, high, 3, 1.)
                    elif i < 3:
                        field = _spin(-3., 3., 5, .001)
                    else:
                        field = _spin(-180., 180., 3, 1.)
                    field.setObjectName(f'{kind}_{side}_{i + 1}')
                    grid.addWidget(field, i + 1, col)
                    fields.append(field)
                self.fields[kind, side] = fields
                button = QPushButton('提交关节目标' if kind == 'joint' else '跟踪 TCP 目标')
                button.setObjectName(f'submit_{kind}_{side}')
                button.clicked.connect(lambda checked=False, k=kind, s=side: self._submit(k, s))
                grid.addWidget(button, len(rows) + 1, col)
            if kind == 'joint':
                self.duration = _spin(.1, 60., 2, .25)
                self.duration.setSuffix(' s')
                self.duration.setValue(sim.duration)
                grid.addWidget(QLabel('请求时长'), 9, 0)
                grid.addWidget(self.duration, 9, 1, 1, 2)
                both = QPushButton('运行双臂轨迹')
                both.setObjectName('trajectory')
                both.clicked.connect(lambda: self._submit('joint', 'both'))
                grid.addWidget(both, 10, 1)
                home = QPushButton('双臂回 Home')
                home.clicked.connect(lambda: self._submit('home', 'both'))
                grid.addWidget(home, 10, 2)

        buttons = QHBoxLayout()
        layout.addLayout(buttons)
        self.stop_button = stop = QPushButton('停止并同步反馈')
        stop.setObjectName('stop')
        stop.clicked.connect(self.stop_and_sync)
        buttons.addWidget(stop)
        overlay = QCheckBox('显示硬碰撞包络')
        overlay.setObjectName('overlay')
        overlay.setEnabled(renderer is not None and sim.station is not None)
        if renderer is not None:
            overlay.toggled.connect(renderer.set_collision_visible)
        buttons.addWidget(overlay)
        self.feedback = QLabel()
        self.feedback.setObjectName('feedback')
        self.clearance = QLabel()
        self.collision = QLabel()
        self.collision.setObjectName('collision')
        self.message = QLabel()
        for widget in (self.feedback, self.clearance, self.collision, self.message):
            widget.setWordWrap(True)
            layout.addWidget(widget)
        self.resize(680, 640)
        self.last_check = -1.
        self.last_hold = 0
        self.completed = 0
        self.log_event(sim.protection)
        self.sync()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)
        self.refresh()

    def sync(self):
        state = self.session.snapshot()
        for side in SIDES:
            for field, name in zip(self.fields['joint', side], GROUPS[side], strict=True):
                field.setValue(np.rad2deg(state.joint_positions[name]))
        self.sync_tcp(state)

    def sync_tcp(self, state):
        for side, pose in state.tcp_poses.items():
            values = np.r_[pose[:3, 3], np.rad2deg(matrixToRpy(pose[:3, :3]))]
            for field, value in zip(self.fields['tcp', side], values, strict=True):
                field.setValue(value)

    def stop_and_sync(self):
        self.sim.stop_motion()
        self.sync()
        self.message.setText('已停止，输入已同步至模拟反馈')

    def _submit(self, kind, side):
        try:
            self.sim.duration = self.duration.value()
            if kind == 'tcp':
                values = [f.value() for f in self.fields['tcp', side]]
                command = TcpTarget(side, xyz_rpy(values[:3], np.deg2rad(values[3:])))
            else:
                positions = {}
                for i, selected in enumerate(SIDES):
                    if side in (selected, 'both'):
                        values = HOME[i] if kind == 'home' else np.deg2rad(
                            [f.value() for f in self.fields['joint', selected]])
                        positions.update(zip(GROUPS[selected], values, strict=True))
                command = JointTarget(side, positions)
            receipt = self.inputs.submit(command)
            if kind == 'home':
                for selected in SIDES:
                    for field, name in zip(self.fields['joint', selected], GROUPS[selected], strict=True):
                        field.setValue(np.rad2deg(command.positions[name]))
            self.message.setText(f'已提交目标 #{receipt.sequence}')
        except (ValueError, RuntimeError) as exc:
            self.message.setText(str(exc))
            self.log_event(str(exc))

    def log_event(self, message, **values):
        if self.renderer is None:
            return
        import rerun as rr
        recording = self.renderer.recording
        recording.set_time(self.renderer.timeline, duration=monotonic() - self.sim.started)
        components = [rr.TextLog(message)]
        if values:
            components.append(rr.AnyValues(**values))
        recording.log('tianji/events', *components)

    def refresh(self):
        try:
            status = self.sim.native.get_status().as_dict()
            if status['fault_code']:
                raise RuntimeError(status['fault_message'])
            if not status['filter_latched']:
                self.sim.refresh_tcp()
            state = self.session.snapshot()
            if status['trajectory_done_sequence'] != self.completed:
                self.completed = status['trajectory_done_sequence']
                if not self.sim.targets:
                    self.sync_tcp(state)
            q = np.array([state.joint_positions[n] for n in self.sim.describe().joint_names]).reshape(2, 7)
            lines = []
            for i, s in enumerate(SIDES):
                joints = '  '.join(f'{v:.2f}' for v in np.rad2deg(q[i]))
                xyz = '  '.join(f'{v:.4f}' for v in state.tcp_poses[s][:3, 3])
                lines.append(f'{s}   J1–J7 (°)   {joints}     TCP (m)   {xyz}')
            lines.append(f"SDK {status['mode']}    轨迹完成序号 {status['trajectory_done_sequence']}    "
                         f"IK 成功 / 拒绝 {status['ik_success_count']} / {status['ik_failure_count']}")
            self.feedback.setText('\n'.join(lines))
            if self.sim.station is not None:
                if monotonic() - self.last_check >= .2:
                    hit = self.sim.station.check(q, cutoff=self.sim.station.collision.detection_distance)
                    closest = '检测带内无物体对' if hit.pair is None else (
                        f"{' ↔ '.join(hit.pair)} · 净余量 {hit.clearance * 1000:.3f} mm")
                    self.clearance.setText('当前姿态 · ' + closest)
                    self.last_check = monotonic()
                if status['filter_hold_count'] > self.last_hold:
                    self.last_hold = status['filter_hold_count']
                    collision = self.sim.station.collision
                    index = status['filter_detail_index']
                    pair = (' ↔ '.join(collision.shapes[i]['name'] for i in collision.pairs[index])
                            if 0 <= index < len(collision.pairs) else '未返回物体对')
                    self.collision.setText(f"上次 RoboGuard 拦停 #{self.last_hold} · {pair} · "
                                           f"净余量 {status['filter_detail_value'] * 1000:.3f} mm")
                    self.log_event(self.collision.text(), accepted_q_rad=status['filter_accepted_q'],
                                   trajectory=status['filter_failed_trajectory_sequence'],
                                   clearance_m=status['filter_detail_value'])
                if status['filter_latched']:
                    self.message.setText('运动已拦停，请停止并同步反馈后提交新目标')
            if self.renderer is not None:
                self.renderer.update(self.sim.describe().instance_id, state)
        except (ValueError, RuntimeError) as exc:
            self.timer.stop()
            self.sim.close()
            self.controls.setEnabled(False)
            self.stop_button.setEnabled(False)
            self.message.setText(f'仿真已停止，请重新启动 · {exc}')

    def closeEvent(self, event):
        self.timer.stop()
        self.sim.close()
        super().closeEvent(event)


def run(app, model, args):
    sim = TianjiSimulation(model, assembly=args.assembly, collision_profile=args.collision_profile)
    renderer = None
    recording = None
    try:
        if args.save is not None or not args.no_viewer:
            from ..rerun_renderer import RerunRenderer
            recording = _recording(args.save, viewer_port=None if args.no_viewer else args.port,
                                   application_id='xense-motion-viewer-tianji')
            renderer = RerunRenderer(recording, timeline='sandbox_elapsed', compact=True, tcp_markers=True)
            renderer.add_robot(sim.describe())
        window = TianjiWindow(sim, renderer)
        window.show()
        return app.exec()
    finally:
        sim.close()
        if recording is not None:
            recording.flush()
            recording.disconnect()
