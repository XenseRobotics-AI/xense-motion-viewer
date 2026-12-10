"""Narrow Viewer lifecycle regressions; no native scheduling changes."""
from threading import Event, get_ident
from types import SimpleNamespace

import pytest

from xense_motion_viewer import RobotState
from xense_motion_viewer.adapters.elite import EliteRerunView, _LatestDisplay, _open_recording_viewer
from xense_motion_viewer.adapters import elite as elite_module


def test_finish_always_disconnects_after_failed_flush():
    calls = []
    def flush(**kwargs):
        calls.append(('flush', kwargs['timeout_sec']))
        raise RuntimeError('flush timed out')
    view = EliteRerunView.__new__(EliteRerunView)
    view.renderer = SimpleNamespace(recording=SimpleNamespace(flush=flush, disconnect=lambda: calls.append(('disconnect',))))
    with pytest.raises(RuntimeError, match='flush timed out'):
        view._finish()
    assert calls == [('flush', .5), ('disconnect',)]
    assert view.renderer.recording._xmv_server is None


@pytest.mark.parametrize('display_action', ['open_viewer', 'follow_live'])
def test_open_request_survives_state_coalescing_and_stays_on_display_owner(display_action):
    entered, release = Event(), Event()
    calls = []
    owner = get_ident()
    def consume(state, visible):
        assert get_ident() != owner
        calls.append(('state', state.time, visible))
        if state.time == 0:
            entered.set(); assert release.wait(2)
    def open_viewer(state, visible):
        assert get_ident() != owner
        calls.append(('open', state.time, visible))
    worker = _LatestDisplay(consume, lambda: None, hz=1000, open_callback=open_viewer, follow_callback=open_viewer)
    worker.publish(RobotState(0, {'q': 0}), False)
    assert entered.wait(1)
    worker.publish(RobotState(1, {'q': 1}), False, **{display_action: True})
    worker.publish(RobotState(2, {'q': 2}), True)
    release.set(); assert worker.close(timeout=1)
    expected = [('open', 2., True), ('state', 2., True)] if display_action == 'open_viewer' else [
        ('state', 2., True), ('open', 2., True)]
    assert calls == [('state', 0., False), *expected]
    assert not worker.stats.alive and worker.stats.errors == 0


def test_already_connected_open_keeps_current_blueprint_camera_and_sinks(monkeypatch):
    import rerun as rr
    calls = []
    def unexpected(*args):
        raise AssertionError('Already active recording must not be reopened or replayed')
    client = SimpleNamespace(viewer_state=lambda: SimpleNamespace(active_recording='Recording:app:abc'), open_url=unexpected)
    monkeypatch.setattr(rr, 'spawn', lambda **kwargs: calls.append('ensure-viewer'))
    monkeypatch.setattr(elite_module, 'connect_viewer', lambda url: client)
    recording = SimpleNamespace(_xmv_server=SimpleNamespace(uri='unused'), get_recording_id=lambda: 'abc')
    assert _open_recording_viewer(recording, 12345, prepare=unexpected) is False
    assert calls == ['ensure-viewer']


def test_gripper_edit_resumes_current_recording_without_changing_camera_or_blueprint(monkeypatch):
    calls = []
    client = SimpleNamespace(
        viewer_state=lambda: SimpleNamespace(active_recording='Recording:app:abc'),
        set_time=lambda *args, **kwargs: calls.append(('time', args, kwargs)))
    monkeypatch.setattr(elite_module, 'connect_viewer', lambda url: client)
    view = EliteRerunView.__new__(EliteRerunView)
    view.port, view._last_follow = 9876, 0.
    view.renderer = SimpleNamespace(timeline='sandbox_elapsed', recording=SimpleNamespace(
        get_recording_id=lambda: 'abc', flush=lambda **kwargs: calls.append(('flush', kwargs))))
    assert view._follow_live(RobotState(12.5, {'q': 0}), False)
    assert calls == [('flush', {'timeout_sec': .5}), ('time', ('sandbox_elapsed',),
                     dict(duration=12.5, play=True, recording='Recording:app:abc'))]
    # A drag's repeated valueChanged events do not cause per-frame RPCs.
    assert not view._follow_live(RobotState(12.51, {'q': 0}), False)
    assert len(calls) == 2


def test_viewer_without_state_rpc_reopens_transport_without_replacing_sinks(monkeypatch):
    import rerun as rr
    calls = []
    monkeypatch.setattr(rr, 'spawn', lambda **kwargs: calls.append('ensure-viewer'))
    monkeypatch.setattr(elite_module, 'connect_viewer', lambda url: None)
    recording = SimpleNamespace(_xmv_server=SimpleNamespace(uri='unused'))
    assert _open_recording_viewer(recording, 12345, prepare=lambda: calls.append('refresh'))
    assert calls == ['ensure-viewer', 'refresh']


@pytest.mark.parametrize('entry', ['startup', 'reopen'])
def test_viewer_launch_uses_the_installed_sdk_signature(monkeypatch, entry):
    from unittest.mock import Mock, create_autospec
    import rerun as rr

    spawn = create_autospec(rr.spawn, return_value=None)
    monkeypatch.setattr(rr, 'spawn', spawn)
    monkeypatch.setattr(elite_module, 'connect_viewer', lambda url: None)
    recording = SimpleNamespace(set_sinks=Mock())
    if entry == 'startup':
        monkeypatch.delattr(rr, 'GrpcServerSink', raising=False)
        monkeypatch.setattr(rr, 'RecordingStream', lambda *args, **kwargs: recording)
        assert elite_module._recording(None, viewer_port=12345) is recording
        recording.set_sinks.assert_called_once()
    else:
        recording._xmv_server = SimpleNamespace(uri='unused')
        assert _open_recording_viewer(recording, 12345)
    assert spawn.called
    for call in spawn.call_args_list:
        assert call.kwargs['port'] == 12345
        assert call.kwargs['connect'] is False
        assert call.kwargs['memory_limit'] == '512MiB'
        assert call.kwargs['recording'] is recording


@pytest.mark.parametrize('entry', ['startup', 'reopen'])
def test_viewer_launch_prepends_venv_bin_to_path_when_missing(monkeypatch, entry):
    import os
    from pathlib import Path
    import shutil
    import sys
    from unittest.mock import Mock, create_autospec
    import rerun as rr

    venv_bin = Path(sys.executable).parent
    if not (venv_bin / 'rerun').is_file():
        pytest.skip('rerun binary not sibling to sys.executable')

    cleaned_path = os.pathsep.join(
        p for p in os.environ.get('PATH', '').split(os.pathsep)
        if p and os.path.normpath(p) != os.path.normpath(str(venv_bin))
    )
    monkeypatch.setenv('PATH', cleaned_path)
    assert os.path.normpath(str(venv_bin)) not in {
        os.path.normpath(p) for p in os.environ['PATH'].split(os.pathsep) if p
    }

    spawn = create_autospec(rr.spawn, return_value=None)
    monkeypatch.setattr(rr, 'spawn', spawn)
    monkeypatch.setattr(elite_module, 'connect_viewer', lambda url: None)
    recording = SimpleNamespace(set_sinks=Mock())
    if entry == 'startup':
        monkeypatch.delattr(rr, 'GrpcServerSink', raising=False)
        monkeypatch.setattr(rr, 'RecordingStream', lambda *args, **kwargs: recording)
        elite_module._recording(None, viewer_port=12345)
    else:
        recording._xmv_server = SimpleNamespace(uri='unused')
        _open_recording_viewer(recording, 12345)

    entries = os.environ['PATH'].split(os.pathsep)
    assert os.path.normpath(entries[0]) == os.path.normpath(str(venv_bin))
    assert shutil.which('rerun') == str(venv_bin / 'rerun')
    # Repeated calls do not duplicate the PATH entry.
    elite_module._ensure_rerun_in_path()
    assert sum(os.path.normpath(p) == os.path.normpath(str(venv_bin)) for p in os.environ['PATH'].split(os.pathsep) if p) == 1
    assert all(call.kwargs['memory_limit'] == '512MiB' for call in spawn.call_args_list)
