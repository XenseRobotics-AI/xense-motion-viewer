"""Drive the production Qt entry point and persist observed native feedback."""
import hashlib
import json
from importlib import import_module
from importlib.metadata import version
import sys
import traceback
from pathlib import Path
from threading import Event
from time import monotonic, sleep

import numpy as np
from PySide6.QtCore import QTimer, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QCheckBox, QComboBox, QDialogButtonBox, QPushButton, QTabWidget

from xense_motion_viewer.qt import main
from xense_motion_viewer.adapters.tianji_qt import TianjiWindow


def drive(directory):
    app = QApplication.instance() or QApplication([])
    directory.mkdir(parents=True, exist_ok=True)
    evidence = {}
    errors = []
    def select():
        dialog = app.activeModalWidget()
        models = dialog.findChild(QComboBox)
        models.setCurrentIndex(models.findData('tianji-wuji'))
        buttons = dialog.findChild(QDialogButtonBox)
        QTest.mouseClick(buttons.button(QDialogButtonBox.StandardButton.Open), Qt.MouseButton.LeftButton)
        QTimer.singleShot(100, exercise)

    def exercise():
        window = next(w for w in app.topLevelWidgets() if isinstance(w, TianjiWindow))
        sim = window.sim
        def q():
            return np.array(sim.native.get_state().q).reshape(2, 7)
        def until(condition, timeout=8):
            deadline = monotonic() + timeout
            while not condition():
                if monotonic() >= deadline:
                    raise AssertionError(f'{window.feedback.text()} / {window.message.text()}')
                QTest.qWait(10)
                sleep(.001)  # Let the Python display worker run between QtTest event batches.
        def click(name):
            QTest.mouseClick(window.findChild(QPushButton, name), Qt.MouseButton.LeftButton)
            if name == 'stop':
                until(lambda: window.controls.isEnabled() and '输入已同步' in window.message.text())
        def degrees():
            return np.rad2deg(q()).round(4).tolist()
        try:
            assert sim.station is not None and len(sim.station.collision.pairs) > 0
            overlay = window.findChild(QCheckBox, 'overlay')
            if window.renderer:
                overlay.click()
                until(lambda: window.renderer.collision_visible)
            evidence['protection'] = sim.protection
            evidence['native'] = {}
            for module in ('libpytianji._native', 'xense_roboguard._native', '_tianji_roboguard_filter'):
                library = Path(import_module(module).__file__)
                evidence['native'][module] = {'path': str(library), 'sha256': hashlib.sha256(library.read_bytes()).hexdigest()}
            evidence['roboguard_version'] = version('xense-roboguard')
            evidence['scene'] = {'urdf': str(sim.station.urdf), 'profile': str(sim.station.profile),
                                 'shapes': len(sim.station.collision.shapes), 'pairs': len(sim.station.collision.pairs)}
            evidence['start_deg'] = degrees()
            window.duration.setValue(.8)
            window.fields['joint', 'left'][3].setValue(-25)
            window.fields['joint', 'right'][3].setValue(-20)
            click('trajectory')
            until(lambda: sim.native.get_status().trajectory_done_sequence >= 1)
            np.testing.assert_allclose(np.rad2deg(q())[:, 3], [-25, -20], atol=.05)
            evidence['safe_dual_trajectory_deg'] = degrees()
            tabs = window.findChild(QTabWidget)
            tabs.setCurrentIndex(1)
            for side in ('left', 'right'):
                click('stop')
                before = sim.snapshot().tcp_poses[side][:3, 3].copy()
                x = window.fields['tcp', side][0]
                x.setValue(x.value() + .008)
                click('submit_tcp_' + side)
                until(lambda: np.linalg.norm(sim.snapshot().tcp_poses[side][:3, 3] - before - [.008, 0, 0]) < .0003)
                evidence[side + '_tcp_delta_mm'] = ((sim.snapshot().tcp_poses[side][:3, 3] - before) * 1000).round(4).tolist()
                click('stop')
                QTest.qWait(100)
            tabs.setCurrentIndex(0)
            click('stop')
            before_hold = q()
            evidence['before_block_deg'] = degrees()
            window.fields['joint', 'left'][5].setValue(59.76)
            window.fields['joint', 'left'][6].setValue(89.67)
            target = before_hold.copy()
            target[0, 5:] = np.deg2rad([59.76, 89.67])
            attempted = sim.station.check(target)
            assert not attempted.safe
            evidence['requested_wrist'] = {'j6_j7_deg':[59.76, 89.67], 'pair': attempted.pair,
                                           'clearance_mm': attempted.clearance * 1000}
            click('trajectory')
            assert '预检拦截' in window.message.text(), window.message.text()
            evidence['preflight'] = window.message.text()
            assert sim.native.get_status().trajectory_sequence == 1
            click('submit_joint_left')
            until(lambda: '拦停 #' in window.collision.text())
            status = sim.native.get_status().as_dict()
            assert status['filter_latched'] and status['filter_failed_trajectory_sequence'] == 2
            assert status['trajectory_done_sequence'] == 1 and status['fault_code'] == 0
            accepted = np.reshape(status['filter_accepted_q'], (2, 7))
            until(lambda: np.max(np.abs(q() - accepted)) < .0002)
            QTest.qWait(250)
            np.testing.assert_allclose(q(), accepted, atol=.0002)
            assert sim.station.check(q()).safe
            assert np.linalg.norm(q()[0] - target[0]) > .2
            assert 'Link5_L' in window.collision.text() and 'Link7_L' in window.collision.text()
            evidence['hold'] = {'message': window.collision.text(), 'accepted_deg': np.rad2deg(accepted).round(4).tolist(),
                                'held_feedback_deg': degrees(), 'clearance_at_feedback_mm': sim.station.check(q()).clearance * 1000,
                                'sequence': status['filter_failed_trajectory_sequence'], 'completed': status['trajectory_done_sequence']}
            window.grab().save(str(directory/'tianji-hold.png'))
            window.fields['joint', 'right'][3].setValue(-24)
            for button in ('submit_joint_right', 'trajectory', 'submit_joint_left', 'submit_tcp_right'):
                assert not window.findChild(QPushButton, button).isEnabled()
                click(button)
            np.testing.assert_allclose(q(), accepted, atol=.0002)
            assert sim.native.get_status().trajectory_sequence == 2
            click('stop')
            QTest.qWait(80)
            # Retreat along the same joint segment at the normal Home duration.
            # The filter also certifies the return and may limit a fast reverse step.
            window.duration.setValue(3)
            retreat = accepted[0] + .15 * (before_hold[0] - accepted[0])
            for i, field in enumerate(window.fields['joint', 'left']):
                field.setValue(np.rad2deg(retreat[i]))
            click('submit_joint_left')
            until(lambda: sim.native.get_status().trajectory_done_sequence == 3)
            np.testing.assert_allclose(q()[0], retreat, atol=.002)
            evidence['recovery_deg'] = degrees()
            for i, field in enumerate(window.fields['joint', 'left']):
                field.setValue(np.rad2deg(before_hold[0, i]))
            click('submit_joint_left')
            until(lambda: sim.native.get_status().trajectory_done_sequence == 4)
            np.testing.assert_allclose(q(), before_hold, atol=.0003)
            evidence['restored_before_collision_deg'] = degrees()
            # Stop a moving, safe right-side trajectory and resubmit its unedited input.
            window.duration.setValue(1.1)
            window.fields['joint', 'right'][3].setValue(-45)
            click('submit_joint_right')
            until(lambda: np.rad2deg(q()[1, 3]) < -20)
            click('stop')
            settled = q()
            shown = window.fields['joint', 'right'][3].value()
            assert abs(shown - np.rad2deg(settled[1, 3])) <= .00051
            click('submit_joint_right')
            until(lambda: sim.native.get_status().trajectory_done_sequence == 6)
            np.testing.assert_allclose(q(), settled, atol=1e-8, rtol=0)
            evidence['stopped_resubmit_max_deg'] = float(np.max(np.rad2deg(np.abs(q() - settled))))
            if window.renderer:
                # Hold an actual Rerun update until Qt has delivered Stop and shown settled feedback.
                entered, release, finished = Event(), Event(), Event()
                render = window.renderer.update
                def stalled_render(*args):
                    window.renderer.update = render
                    entered.set()
                    release.wait(2)
                    finished.set()
                    return render(*args)
                window.renderer.update = stalled_render
                try:
                    window.fields['joint', 'right'][3].setValue(-40.)
                    click('submit_joint_right')
                    until(entered.is_set)
                    QTest.qWait(80)
                    click('stop')
                    assert not finished.is_set()
                    evidence['stopped_while_display_blocked'] = True
                finally:
                    release.set()
            print(json.dumps(evidence, ensure_ascii=False, indent=2), flush=True)
            (directory/'tianji-ui.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2))
        except Exception:
            errors.append(traceback.format_exc())
        finally:
            window.close()

    QTimer.singleShot(0, select)
    result = main(['--no-viewer', *(['--save', str(directory/'tianji.rrd')] if '--record' in sys.argv else [])])
    if errors:
        raise AssertionError(errors[0])
    assert result == 0 and 'recovery_deg' in evidence


if __name__ == '__main__':
    drive(Path(sys.argv[1]))
