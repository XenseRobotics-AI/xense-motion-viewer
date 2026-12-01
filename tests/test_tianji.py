from pathlib import Path
import os
import subprocess
import sys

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
        left = np.deg2rad([3, -4, 5, -12, 2, 1, -2])
        right = np.deg2rad([-2, 3, -4, -10, -2, -1, 3])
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


def test_production_qt_motion_and_collision(tmp_path):
    pytest.importorskip('PySide6')
    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
    probe = Path(__file__).with_name('tianji_qt_probe.py')
    result = subprocess.run([sys.executable, str(probe), str(tmp_path)], env=env, capture_output=True,
                            text=True, timeout=45)
    assert result.returncode == 0, result.stdout + result.stderr
