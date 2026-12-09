import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from rrd_reader import RrdReader

pytest.importorskip('libpyelite')
from xense_description import get_assembly_urdf
from xense_description.assets import ASSET_ROOT
from xense_motion_viewer.collision import GuardedStationSimulation as StationSimulation
from xense_motion_viewer.adapters.elite import EliteStationAdapter
from xense_motion_viewer.stations import STATION_ASSETS
from xense_motion_viewer.urdf import URDFModel

pytestmark = pytest.mark.elite


@pytest.mark.parametrize('station', ['diagonal-07', 'diagonal-08', 'diagonal-08-dh-ag95'])
def test_production_pinocchio_link_tool_and_collision_parity(station):
    import pinocchio as pin
    sim = StationSimulation(station, collision_profile='auto')
    adapter = EliteStationAdapter(sim)
    description = adapter.describe()
    source = STATION_ASSETS if station == 'diagonal-08-dh-ag95' else ASSET_ROOT
    assert description.urdf_path.is_relative_to(source)
    assert all(Path(config.model_path).is_relative_to(STATION_ASSETS) for config in sim.configs.values())
    assert sim._collision_layer.urdf == description.urdf_path
    assert sim._collision_layer.profile == sim.assembly.root / 'collision.json'
    model = URDFModel(description)
    # Adapter construction/snapshot cannot reset or step the simulation.
    before = sim.q.copy()
    state = adapter.snapshot()
    np.testing.assert_array_equal(sim.q, before)
    assert state.time == 0
    assert description.dof == len(sim.q) + 2  # Independent gripper drivers; mimic fingers follow in the URDF.
    data = sim.model.createData()
    for delta in [0, 0.03]:
        q = sim.viewer_q().copy()
        for indices in sim.indices.values():
            q[indices] += delta
        named = dict(state.joint_positions)
        for side, indices in sim.indices.items():
            for joint, index in zip(sim.joint_names, indices, strict=True):
                named[f'{side}_{joint}'] = q[index]
        actual = model.link_transforms(named)
        pin.forwardKinematics(sim.model, data, q)
        pin.updateFramePlacements(sim.model, data)
        for link in model.links:
            np.testing.assert_allclose(actual[link], data.oMf[sim.model.getFrameId(link)].homogeneous, atol=2e-12)
        native_placements = sim.collision.placements(q)
        assert len(native_placements) == len(description.collision_meshes)
        for mesh, placement in zip(description.collision_meshes, native_placements, strict=True):
            np.testing.assert_allclose(actual[mesh.parent_link] @ mesh.link_from_mesh, placement.homogeneous, atol=2e-12)
        if delta == 0:
            for side, tool in description.tool_frames.items():
                np.testing.assert_allclose(actual[tool.parent_link] @ tool.link_from_tool, state.tcp_poses[side], atol=2e-12)
    for shape, mesh in zip(sim.collision.shapes, description.collision_meshes, strict=True):
        if shape['type'] == 'capsule':
            np.testing.assert_allclose([mesh.vertices[:,2].min(), mesh.vertices[:,2].max()],
                [-shape['length']/2-shape['radius'], shape['length']/2+shape['radius']], atol=1e-8)


@pytest.mark.parametrize('model', ['elite-taccap', 'elite-dh-ag95'])
def test_qt_entry_offscreen(tmp_path, model):
    path = tmp_path/'qt.rrd'
    env = os.environ | {'QT_QPA_PLATFORM': 'offscreen'}
    process = subprocess.run([sys.executable, '-m', 'xense_motion_viewer.adapters.elite',
        '--station', model, '--no-viewer', '--no-show', '--display-hz', '60', '--save', str(path), '--collision-profile', 'auto'],
        env=env, text=True, capture_output=True, timeout=120)
    assert process.returncode == 0, process.stderr
    result = json.loads(process.stdout.strip().splitlines()[-1])
    assert result['qt_smoke'] == 'passed'
    assert result['simulation_seconds'] > 0
    assert all(result[key] for key in ['joint_input_checked','cartesian_input_checked','gripper_input_checked',
                                      'ik_gripper_input_checked',
                                      'collision_toggle_checked','reset_checked'])
    assert path.stat().st_size > 1000
    marker_paths = set()
    for chunk in RrdReader(path).stream():
        batch = chunk.to_record_batch()
        if 'Points3D:positions' in batch.schema.names:
            for row in batch.select(['Points3D:positions', 'Points3D:show_labels']).to_pylist():
                if row['Points3D:positions']:
                    assert row['Points3D:show_labels'] == [False]
                    marker_paths.add(chunk.entity_path)
    for side in ('left', 'right'):
        for group in ('tcp', 'targets'):
            assert f'/world/robots/elite_station/{group}/{side}' in marker_paths
    subprocess.run([sys.executable, '-m', 'rerun', 'rrd', 'verify', str(path)], check=True, capture_output=True)


@pytest.mark.parametrize('station', ['diagonal-07', 'diagonal-08'])
def test_elite_taccap_uses_standard_xense_description_table_assembly_and_guard(station):
    sim = StationSimulation(station, collision_profile='auto')
    adapter = EliteStationAdapter(sim)
    desc = adapter.describe()
    expected = get_assembly_urdf('assembly.diagonal_elite_cs66_taccap_el05_table').resolve(strict=True)
    assert desc.urdf_path == expected
    model = URDFModel(desc)
    required_frames = {
        'worktable_120cm_base', 'elite_cs66_a1_stand_base', 'column',
        'leftCabinet', 'rightCabinet', 'head', 'head_camera_link',
        'left_tool_taccap_mount_link', 'right_tool_taccap_mount_link',
        'left_tool_taccap_base_link', 'right_tool_taccap_base_link',
        'left_tool_taccap_left_finger_link', 'left_tool_taccap_right_finger_link',
        'right_tool_taccap_left_finger_link', 'right_tool_taccap_right_finger_link',
    }
    assert required_frames <= set(model.links)
    assert required_frames <= {s['frame'] for s in sim.collision.shapes}
    geometry = model.load_geometry()
    assert any(layer == 'visual' for layer, _ in geometry)
    assert sim.collision_error is None and sim.last_collision.safe

    q_table = sim.home_q.copy()
    q_table[1] += 0.35
    table_hit = sim.collision.check(sim.viewer_q(q_table))
    assert not table_hit.safe
    assert 'worktable_120cm_base' in {n.split('/')[0] for n in table_hit.pair}

    q_cross = sim.home_q.copy()
    q_cross[0] -= 0.7
    q_cross[6] += 0.7
    cross_hit = sim.collision.check(sim.viewer_q(q_cross))
    assert not cross_hit.safe
