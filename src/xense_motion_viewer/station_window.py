"""The Viewer station window. Robot adapters provide their axes, feedback and control callbacks."""
from PySide6.QtCore import QTimer, Signal
from PySide6.QtWidgets import (
    QHBoxLayout, QLabel, QMainWindow, QPushButton, QTabWidget, QVBoxLayout, QWidget,
)
from libpyelite.qt_layout import ControlPage
from libpyelite.sim import _JointSliders, _PoseSliders, _load_qt


def _label(text=''):
    label = QLabel(text)
    label.setWordWrap(True)
    return label


class StationWindow(QMainWindow):
    joint_edit = Signal(str)
    joint_apply = Signal(str)
    tcp_apply = Signal(str)
    synchronize = Signal()
    home_requested = Signal()
    closing = Signal()

    def __init__(self, label, urdf, profile, names, limits, poses, *, xyz_range=.3):
        super().__init__()
        self.setWindowTitle(f'{label} FK / IK / Follow — Rerun offline sandbox')
        self.resize(1180, 820)
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        title = _label(f'{label} 双臂 FK / IK / Follow 仿真')
        title.setStyleSheet('font-size: 20px; font-weight: 600;')
        root.addWidget(title)
        path = _label(f'URDF: {urdf.name}')
        path.setToolTip(str(urdf))
        root.addWidget(path)
        self.profile = _label(profile)
        root.addWidget(self.profile)
        mesh_row = QHBoxLayout()
        root.addLayout(mesh_row)
        self.mesh_status = _label('Rerun · offline simulation · no hardware connection')
        mesh_row.addWidget(self.mesh_status, 1)
        self.open_viewer = QPushButton('打开 Rerun')
        mesh_row.addWidget(self.open_viewer)
        self.collision_toggle = QPushButton('显示碰撞包络')
        self.collision_toggle.setCheckable(True)
        mesh_row.addWidget(self.collision_toggle)

        self.tabs = QTabWidget()
        root.addWidget(self.tabs, 1)
        qt = _load_qt()
        self.joints, self.poses = {}, {}
        fk = ControlPage()
        fk.body.addWidget(_label('FK：拖动关节滑条或点击应用，向仿真规划器提交关节目标。'))
        joint_row = fk.add_row()
        ik = ControlPage()
        ik.body.addWidget(_label(f'IK：工位坐标 XYZ / RPY，XYZ 局部范围 ±{xyz_range:g} m。'))
        pose_row = ik.add_row()
        for side, arm in [('left', '左臂'), ('right', '右臂')]:
            joints = _JointSliders(qt, arm + '关节', names[side], limits[side])
            self.joints[side] = joints
            joint_row.addWidget(joints.widget)
            joints.connect(lambda _, s=side: self.joint_edit.emit(s))
            pose = _PoseSliders(qt, arm + ' TCP 目标', poses[side][:3, 3], xyz_range)
            self.poses[side] = pose
            pose_row.addWidget(pose.widget)
            pose.connect(lambda _, s=side: self.tcp_apply.emit(s))
        self.left_joints, self.right_joints = self.joints.values()
        self.left_pose, self.right_pose = self.poses.values()
        self.fk_buttons = fk.add_row()
        ik_buttons = ik.add_row()
        for side, arm in [('left', '左臂'), ('right', '右臂'), ('both', '双臂')]:
            for row, text, name, signal in (
                (self.fk_buttons, f'应用{arm} FK', 'fk', self.joint_apply),
                (ik_buttons, f'求解{arm}', 'ik', self.tcp_apply),
            ):
                button = QPushButton(text)
                button.setObjectName(f'{name}_{side}')
                button.clicked.connect(lambda checked=False, s=side, sig=signal: sig.emit(s))
                row.addWidget(button)
        sync = QPushButton('从当前 FK 同步目标')
        sync.clicked.connect(self.synchronize.emit)
        ik_buttons.addWidget(sync)
        self.fk_status, self.ik_status = _label(), _label()
        for page, status, tab in [(fk, self.fk_status, 'FK · Joint sliders'), (ik, self.ik_status, 'IK · XYZ / RPY sliders')]:
            status.setStyleSheet('font-family: monospace;')
            page.body.addWidget(status)
            page.body.addStretch(1)
            self.tabs.addTab(page, tab)

        self.home_button = QPushButton('Reset to home · 恢复启动姿态（仿真重置）')
        self.home_button.setObjectName('reset_to_home')
        self.home_button.clicked.connect(self._reset_home)
        root.addWidget(self.home_button)
        self.sync_button = QPushButton('从当前状态恢复 / 同步目标')
        self.sync_button.setObjectName('stop')
        self.sync_button.clicked.connect(self.synchronize.emit)
        root.addWidget(self.sync_button)
        self.receipt_status = _label()
        root.addWidget(self.receipt_status)
        self.render_timer = QTimer(self)
        self.render_timer.setInterval(16)

    def _reset_home(self):
        self.home_requested.emit()

    def sync_controls(self, joints, poses):
        for side, controls in self.joints.items():
            controls.set_q(joints[side])
            self.poses[side].include_pose(poses[side])
            self.poses[side].set_pose(poses[side])

    def closeEvent(self, event):
        self.render_timer.stop()
        self.closing.emit()
        super().closeEvent(event)
