from pathlib import Path
import os
import subprocess
import sys
from time import monotonic, sleep

import numpy as np
import pytest

pytest.importorskip('libpytianji')
pytest.importorskip('xense_description')
pytest.importorskip('xense_roboguard')
pytest.importorskip('_tianji_roboguard_filter')

from xense_motion_viewer.adapters.tianji import GROUPS, MODELS, SIDES, TianjiSimulation
from xense_motion_viewer.control import JointTarget
from xense_motion_viewer.urdf import URDFModel


@pytest.mark.parametrize('model', MODELS)
def test_feedback_in_station_frame_and_named_joint_order(model):
    sim = TianjiSimulation(model)
    try:
        # TianjiArmConfig.left/right_home_joint_position_rad in LeRobot, in A/B order.
        home = np.array([[90, -60, -90, -90, 60, 0, 0], [-90, -60, 90, -90, -60, 0, 0]])
        np.testing.assert_allclose(np.rad2deg(sim.native.get_state().q).reshape(2, 7), home, atol=.01)
        left, right = np.deg2rad(home + [[-1, 2, 1, 2, -2, 1, -2], [2, 1, -1, 1, 2, -1, 1]])
        names = GROUPS['left'] + GROUPS['right']
        sim.duration = .4
        # Reverse the map order to exercise the public named-input boundary.
        sim.submit(JointTarget('both', dict(reversed(list(zip(names, [*left, *right], strict=True))))))
        assert sim.native.wait_for_trajectory(5)
        state = sim.snapshot()
        np.testing.assert_allclose([state.joint_positions[n] for n in names], [*left, *right], atol=.0003)
        desc = sim.describe()
        urdf = URDFModel(desc)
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


def test_unreachable_tcp_holds_both_until_synchronized(monkeypatch):
    pytest.importorskip('PySide6')
    from PySide6.QtWidgets import QApplication, QPushButton
    from xense_motion_viewer.adapters.tianji_qt import TianjiControls

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    app = QApplication.instance() or QApplication([])
    sim = TianjiSimulation('tianji-bare')
    controls = TianjiControls(sim, xyz_range=3.)
    window = controls.window
    window.show()
    def wait_for(condition):
        deadline = monotonic() + 4
        while not condition():
            assert monotonic() < deadline, window.receipt_status.text()
            app.processEvents()
            sleep(.005)

    try:
        window.tabs.setCurrentIndex(1)
        window.left_pose.controls['x'].spin.setValue(2.5)
        wait_for(lambda: 'IK 拒绝' in window.receipt_status.text())
        before = sim.snapshot().tcp_poses['right']
        failures = sim.native.get_status().ik_failure_count
        held_sequence = sim.native.get_status().target_sequence
        x = window.right_pose.controls['x'].spin
        x.setValue(x.value() + .008)
        right = window.findChild(QPushButton, 'ik_right')
        right.click()
        for _ in range(15):
            app.processEvents()
            sleep(.01)
        assert not right.isEnabled() and not sim.targets
        assert sim.native.get_status().target_sequence == held_sequence
        assert sim.native.get_status().ik_failure_count == failures
        np.testing.assert_allclose(sim.snapshot().tcp_poses['right'], before, atol=1e-8)
        window.sync_button.click()
        wait_for(lambda: right.isEnabled())
        x.setValue(x.value() + .008)
        right.click()
        wait_for(lambda: abs(sim.snapshot().tcp_poses['right'][0, 3] - before[0, 3] - .008) < .0003)
        assert set(sim.targets) == {'right'}
    finally:
        window.close()


def test_picker_explains_an_incomplete_python(tmp_path, monkeypatch):
    import venv
    pytest.importorskip('PySide6')
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication, QComboBox, QDialogButtonBox, QMessageBox
    from xense_motion_viewer.qt import main

    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('PYTHONPATH', str(Path(__file__).resolve().parents[1] / 'src'))
    venv.EnvBuilder(symlinks=True, with_pip=False).create(tmp_path)
    python = tmp_path / 'bin' / 'python'
    app = QApplication.instance() or QApplication([])
    messages = []
    def read_dialog():
        dialog = app.activeModalWidget()
        if isinstance(dialog, QMessageBox):
            messages.append(dialog.text())
            dialog.accept()
    def select_wuji():
        picker = app.activeModalWidget()
        combo = picker.findChild(QComboBox)
        combo.setCurrentIndex(combo.findData('tianji-wuji'))
        QTimer.singleShot(0, read_dialog)
        picker.findChild(QDialogButtonBox).button(QDialogButtonBox.Open).click()

    QTimer.singleShot(0, select_wuji)
    assert main(['--no-viewer', '--tianji-python', str(python)]) == 1
    assert len(messages) == 1 and str(python) in messages[0] and 'numpy' in messages[0]
