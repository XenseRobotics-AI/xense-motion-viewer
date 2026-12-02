"""Operate the shared station window using the native Tianji simulation and real Qt widgets."""
import hashlib
import json
from importlib import import_module
from importlib.metadata import version
from pathlib import Path
import sys
from threading import Event
from time import monotonic, sleep
import traceback

import numpy as np
from PySide6.QtCore import QPoint, QTimer, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QComboBox, QDialogButtonBox, QPushButton

from xense_motion_viewer.qt import main
from xense_motion_viewer.station_window import StationWindow


def drive(directory, record=False):
    app = QApplication.instance() or QApplication([])
    directory.mkdir(parents=True, exist_ok=True)
    evidence, errors = {}, []

    def select():
        dialog = app.activeModalWidget()
        picker = dialog.findChild(QComboBox)
        evidence['models'] = [picker.itemData(i) for i in range(picker.count())]
        picker.setCurrentIndex(picker.findData('tianji-wuji'))
        dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.Open).click()
        QTimer.singleShot(100, exercise)

    def exercise():
        w = next(w for w in app.topLevelWidgets() if isinstance(w, StationWindow))
        controls, sim = w.runtime, w.runtime.sim

        def until(condition, timeout=8):
            deadline = monotonic() + timeout
            while not condition():
                assert monotonic() < deadline, (w.fk_status.text(), w.receipt_status.text())
                QTest.qWait(10)
                sleep(.001)

        def click(name):
            QTest.mouseClick(w.findChild(QPushButton, name), Qt.LeftButton)
            if name == 'stop':
                until(lambda: w.tabs.isEnabled() and '输入已同步' in w.receipt_status.text())

        def q():
            return np.array(sim.native.get_state().q).reshape(2, 7)

        def done():
            return sim.native.get_status().trajectory_done_sequence

        def xyz(side):
            return sim.snapshot().tcp_poses[side][:3, 3].copy()

        try:
            home = np.array([[90, -60, -90, -90, 60, 0, 0], [-90, -60, 90, -90, -60, 0, 0]])
            evidence['window'] = type(w).__name__
            evidence['tabs'] = [w.tabs.tabText(i) for i in range(w.tabs.count())]
            assert evidence['tabs'] == ['FK · Joint sliders', 'IK · XYZ / RPY sliders', 'Follow · 虚拟手柄']
            np.testing.assert_allclose(np.rad2deg(q()), home, atol=.01)
            for i, side in enumerate(('left', 'right')):
                np.testing.assert_allclose(np.rad2deg(w.joints[side].q()), home[i], atol=.01)
                np.testing.assert_allclose(w.poses[side].pose(), sim.snapshot().tcp_poses[side], atol=1e-4)
            evidence['initial_joints_deg'] = np.rad2deg(q()).round(5).tolist()
            evidence['initial_tcp_m'] = {side: xyz(side).tolist() for side in ('left', 'right')}
            w.grab().save(str(directory / 'tianji-shared-fk.png'))
            evidence['protection'] = w.profile.text()
            evidence['roboguard_version'] = version('xense-roboguard')
            evidence['native_hashes'] = {k: hashlib.sha256(Path(import_module(k).__file__).read_bytes()).hexdigest()
                for k in ('libpytianji._native', 'xense_roboguard._native', '_tianji_roboguard_filter')}
            evidence['hard_shapes'] = len(sim.station.collision.shapes)
            evidence['pairs'] = len(sim.station.collision.pairs)
            if record:
                w.collision_toggle.click()
                until(lambda: controls.display.renderer.collision_visible)

            # Exercise drag-edit queuing. The last edit wins even during the active joint plan.
            controls.duration.setValue(.6)
            wrist = w.right_joints.controls[6].spin
            wrist.setValue(1.)
            wrist.setValue(2.)
            until(lambda: abs(np.rad2deg(q()[1, 6]) - 2) < .005 and not sim.native.get_status().trajectory_active)
            evidence['right_J7_deg'] = float(np.rad2deg(q()[1, 6]))
            np.testing.assert_allclose(np.rad2deg(q()[0]), home[0], atol=.01)

            w.tabs.setCurrentIndex(1)
            for side in ('left', 'right'):
                click('stop')
                before = xyz(side)
                field = w.poses[side].controls['x'].spin
                start_x = field.value()
                for offset in (.002, .004, .006, .008):
                    field.setValue(start_x + offset)
                    until(lambda: np.linalg.norm(xyz(side) - before - [offset, 0, 0]) < .0003)
                evidence[side + '_tcp_mm'] = ((xyz(side) - before) * 1000).round(4).tolist()
            w.grab().save(str(directory / 'tianji-shared-ik.png'))
            click('stop')
            w.tabs.setCurrentIndex(2)
            pad = w.follow_panel.pads['left']
            until(pad.isEnabled)
            before = xyz('left')
            start = pad.rect().center()
            QTest.mousePress(pad, Qt.LeftButton, pos=start)
            for pixels in (2, 4, 6):
                previous = xyz('left')
                QTest.mouseMove(pad, start + QPoint(pixels, 0))
                until(lambda: np.linalg.norm(xyz('left') - previous) > .001)
            QTest.mouseRelease(pad, Qt.LeftButton, pos=start + QPoint(6, 0))
            evidence['follow_left_mm'] = ((xyz('left') - before) * 1000).round(4).tolist()
            w.grab().save(str(directory / 'tianji-shared-follow.png'))
            click('stop')
            w.tabs.setCurrentIndex(0)
            prior = done()
            before = q()
            controls.duration.setValue(1.)
            # Prepare a multi-axis edit without streaming intervening poses, then use the Apply buttons.
            for i, degree in ((5, 59.76), (6, 89.67)):
                w.left_joints.controls[i].set_value(degree)
            click('fk_both')
            assert '预检拦截' in w.receipt_status.text(), w.receipt_status.text()
            evidence['preflight'] = w.receipt_status.text()
            click('fk_left')
            until(lambda: '拦停 #' in controls.collision)
            st = sim.native.get_status().as_dict()
            assert st['filter_latched'] and done() == prior and not w.tabs.isEnabled()
            accepted = np.reshape(st['filter_accepted_q'], (2, 7))
            until(lambda: np.max(np.abs(q() - accepted)) < .0002)
            assert sim.station.check(q()).safe
            assert not w.home_button.isEnabled()
            click('fk_right')
            QTest.qWait(120)
            np.testing.assert_allclose(q(), accepted, atol=.0002)
            evidence['hold'] = dict(pair=controls.collision, accepted_deg=np.rad2deg(accepted).round(5).tolist(),
                                    clearance_mm=sim.station.check(q()).clearance*1000)
            w.grab().save(str(directory / 'tianji-shared-hold.png'))
            click('stop')
            controls.duration.setValue(3.)
            for fraction in (.15, 1.):
                retreat = accepted[0] + fraction * (before[0] - accepted[0])
                w.left_joints.set_q(retreat)
                click('fk_left')
                seq = sim.native.get_status().trajectory_sequence
                until(lambda: done() == seq)
                np.testing.assert_allclose(q()[0], retreat, atol=.0003)
            evidence['retreat_deg'] = np.rad2deg(q()).round(5).tolist()
            click('reset_to_home')
            seq = sim.native.get_status().trajectory_sequence
            until(lambda: done() == seq)
            np.testing.assert_allclose(np.rad2deg(q()), home, atol=.01)
            controls.duration.setValue(1.)
            w.right_joints.controls[3].spin.setValue(-70)
            until(lambda: np.rad2deg(q()[1, 3]) > -87)
            click('stop')
            settled = q()
            click('fk_right')
            seq = sim.native.get_status().trajectory_sequence
            until(lambda: done() == seq)
            np.testing.assert_allclose(q(), settled, atol=1e-8, rtol=0)
            evidence['stop_resubmit_max_deg'] = float(np.rad2deg(abs(q()-settled)).max())
            if record:
                renderer = controls.display.renderer
                render = renderer.update
                entered, release, finished = Event(), Event(), Event()
                def stalled(*args):
                    renderer.update = render
                    entered.set()
                    release.wait(2)
                    finished.set()
                    return render(*args)
                renderer.update = stalled
                try:
                    w.right_joints.controls[3].spin.setValue(-75.)
                    until(entered.is_set)
                    QTest.qWait(80)
                    click('stop')
                    assert not finished.is_set()
                    evidence['stop_during_display_stall'] = True
                finally:
                    release.set()
            (directory/'tianji-ui.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2))
        except Exception:
            errors.append(traceback.format_exc())
        finally:
            w.close()

    QTimer.singleShot(0, select)
    result = main(['--no-viewer', *(['--save', str(directory/'tianji.rrd')] if record else [])])
    assert not errors, errors
    assert result == 0 and 'retreat_deg' in evidence
    if record:
        import rerun.dataframe as rdf
        recording = rdf.load_recording(str(directory / 'tianji.rrd'))
        for side, expected in evidence['initial_tcp_m'].items():
            entity = f'/world/robots/tianji-wuji/tcp/{side}'
            frames = recording.view(index='sandbox_elapsed', contents=entity).select().read_all()
            first = next(pose for pose in frames[f'{entity}:Transform3D:translation'].to_pylist() if pose)
            np.testing.assert_allclose(first[0], expected, atol=1e-6, rtol=0)


if __name__ == '__main__':
    drive(Path(sys.argv[1]), '--record' in sys.argv)
