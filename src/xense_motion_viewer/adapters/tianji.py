"""Offline M6-40 adapter. The native SDK owns interpolation, FK, IK and the send boundary."""
from pathlib import Path
from time import monotonic
import xml.etree.ElementTree as ET

import numpy as np

from ..collision_geometry import collision_meshes
from ..contracts import RobotDescription, RobotState, ToolFrame
from ..control import ControlCapabilities, JointControl, JointTarget, TcpControl
from ..stations import STATION_ASSETS, TIANJI_MODELS as MODELS
from ..urdf import URDFModel, xyz_rpy


SIDES = ('left', 'right')
GROUPS = {side: tuple(f'Joint{i}_{suffix}' for i in range(1, 8))
          for side, suffix in zip(SIDES, ('L', 'R'), strict=True)}
HOME = np.deg2rad([[90, -60, -90, -90, 60, 0, 0], [-90, -60, 90, -90, -60, 0, 0]])


def _assembly_path(model, assembly):
    if model == 'tianji-bare':
        if assembly is not None:
            raise ValueError('Bare flange uses the XMV tianji-bare station')
        return STATION_ASSETS / model / 'urdf' / 'marvin_m6.urdf'
    variant = 'wujihand2' if model == 'tianji-wuji' else 'taccap'
    if assembly is not None:
        return Path(assembly) / 'urdf' / f'humanoid-tianji-m6ccs-{variant}.urdf'
    from xense_description import get_assembly_urdf
    return get_assembly_urdf(f'assembly.humanoid_tianji_m6ccs_{variant}')


def _guarded_station(urdf, path, tools):
    from xense_roboguard import Arm, Station

    arms = tuple(Arm(side, GROUPS[side], f'Base_{suffix}', tools[side].parent_link,
                     tools[side].link_from_tool) for side, suffix in zip(SIDES, ('L', 'R'), strict=True))
    station = Station(urdf, path, arms)
    # Same hard-frame contract as lerobot.robots.tianji_arm.collision.open_wuji_station.
    required = {'worktable_link', 'al_stand_link', 'body_shell_link', 'l_wrist', 'r_wrist', 'l_mount', 'r_mount'}
    required.update(f'Link{i}_{suffix}' for suffix in ('L', 'R') for i in range(1, 8))
    required.update(f'{side}_tool_camera{mount}_link' for side in SIDES for mount in ('', '_mount'))
    missing = required - {s['frame'] for s in station.collision.shapes}
    if missing:
        raise ValueError(f'Wuji collision profile is missing hard frames {sorted(missing)}')
    return station


class TianjiSimulation:
    def __init__(self, model='tianji-wuji', *, assembly=None, collision_profile='auto'):
        import libpytianji as sdk

        self.label = MODELS[model]
        sdk_root = Path(sdk.__file__).parent
        urdf = _assembly_path(model, assembly).resolve(strict=True)
        # grasp_demo.yaml uses a -80 mm tool. TacCap's recipe uses the factory flange.
        tool_mm = -80.0 if model == 'tianji-wuji' else 0.0
        tool_kine = [0., 0., tool_mm, 0., 0., 0.]
        bare = model == 'tianji-bare'
        tool_z = tool_mm / 1000 + (0 if bare else .007)
        tools = {side: ToolFrame(('TCP_Link_' if bare else 'flange_') + suffix,
                                 xyz_rpy((0, 0, tool_z)))
                 for side, suffix in zip(SIDES, ('L', 'R'), strict=True)}

        self.station = None
        if collision_profile == 'off':
            self.protection = 'RoboGuard 已手动关闭'
        elif model == 'tianji-wuji':
            profile = urdf.parent.parent / 'collision' / 'collision.json'
            if collision_profile != 'auto':
                profile = Path(collision_profile)
            elif assembly is None and not profile.is_file():
                profile = STATION_ASSETS / model / 'collision.json'
            self.station = _guarded_station(urdf, profile, tools)
            self.protection = 'RoboGuard 已启用 · 臂、掌腕、相机与工位 · 活动手指不参与硬拦停'
        elif collision_profile == 'auto':
            self.protection = 'RoboGuard 不可用 · 此机型无配套碰撞配置'
        else:
            raise ValueError('Only the Wuji assembly supports a Tianji collision profile')

        names = GROUPS['left'] + GROUPS['right']
        joints = {j.get('name'): j for j in ET.parse(urdf).findall('joint')}
        defaults = {n: 0. for n, j in joints.items()
                    if n not in names and j.get('type') != 'fixed' and j.find('mimic') is None}
        specs = {}
        for n in names:
            limit = joints[n].find('limit')
            specs[n] = JointControl('rad', float(limit.attrib['lower']), float(limit.attrib['upper']),
                                    'deg', 180 / np.pi)
        self._capabilities = ControlCapabilities(specs, {**GROUPS, 'both': names}, {s: TcpControl(s) for s in SIDES})
        meshes = ()
        if self.station is not None:
            # The profile also attaches fine shoulder/wrist hulls to URDF joint
            # frames. A joint and its child link share the moving frame.
            meshes = collision_meshes(
                dict(shape, frame=joints[shape['frame']].find('child').attrib['link'])
                if shape['frame'] in joints else shape for shape in self.station.collision.shapes
            )
        self._description = RobotDescription(model, urdf, names, joint_defaults=defaults,
                                             tool_frames=tools, collision_meshes=meshes)
        neutral = URDFModel(self._description).link_transforms(dict.fromkeys(names, 0.))
        self.world_from_base = {s: neutral[f'Base_{suffix}'] for s, suffix in zip(SIDES, ('L', 'R'), strict=True)}
        # A slider can jump straight to a distant pose. Pace Wuji manual jogging
        # in the native interpolator before IK and per-command collision checks.
        self.tcp_linear_limit, self.tcp_angular_limit = (
            (.05, np.deg2rad(20.)) if model == 'tianji-wuji' else (1., 3.14)
        )
        self.native = sdk.NativeTianjiController(
            robot_ip='127.0.0.1', kinematics_config_path=str(sdk_root / 'ccs_m6_40.MvKDCfg'),
            simulate=True, left_tool_kine=tool_kine, right_tool_kine=tool_kine,
            max_tcp_linear_velocity_m_s=self.tcp_linear_limit, max_tcp_angular_velocity_rad_s=self.tcp_angular_limit,
            use_application_joint_limits=True,
            left_joint_min_rad=[specs[n].lower for n in GROUPS['left']],
            left_joint_max_rad=[specs[n].upper for n in GROUPS['left']],
            right_joint_min_rad=[specs[n].lower for n in GROUPS['right']],
            right_joint_max_rad=[specs[n].upper for n in GROUPS['right']],
        )
        self.native.use_simulated_pinocchio(True)
        if self.station is not None:
            from _tianji_roboguard_filter import make_filter
            self.native.set_command_filter(make_filter(self.station))
        self.targets = {}
        self.release_sequence = None
        self.acknowledged_holds = 0
        self.acknowledged_ik_failures = 0
        self.duration = 3.0
        try:
            self.native.start()
            # LeRobot's reset_to_initial_position is the configured bilateral Home.
            # The native simulator starts at zero. Finish its checked Home before
            # any Qt editor, Follow anchor or Rerun frame can sample the station.
            self._joint_trajectory(HOME, preflight=True)
            if not self.native.wait_for_trajectory(10):
                raise RuntimeError('天机仿真未到达双臂初始姿态')
            measured = np.asarray(self.native.get_state().q).reshape(2, 7)
            if not np.allclose(measured, HOME, atol=2e-4, rtol=0):
                raise RuntimeError('天机双臂初始姿态与模拟反馈不一致')
            self.started = monotonic()
        except Exception:
            self.native.stop()
            raise

    def describe(self):
        return self._description

    def capabilities(self):
        return self._capabilities

    def snapshot(self):
        return self._snapshot(self.native.get_state())

    def _snapshot(self, state):
        positions = dict(zip(self._description.joint_names, state.q, strict=True))
        poses = {s: self.world_from_base[s] @ np.reshape(getattr(state, f'tcp_{s}'), (4, 4)) for s in SIDES}
        return RobotState(monotonic() - self.started, positions, tcp_poses=poses, targets=self.targets)

    def submit(self, command):
        command = self._capabilities.validate(command)
        status = self.native.get_status().as_dict()
        if status['fault_code']:
            raise RuntimeError(status['fault_message'])
        reason = self.hold_reason(status)
        if reason:
            raise ValueError(reason)
        if status['trajectory_active']:
            raise RuntimeError('轨迹运行中，请等待完成或先停止')
        if isinstance(command, JointTarget):
            q = np.array(self.native.get_state().q).reshape(2, 7)
            if command.group == 'both':
                q[:] = np.array(tuple(command.positions.values())).reshape(2, 7)
            else:
                q[SIDES.index(command.group)] = tuple(command.positions.values())
            self._joint_trajectory(q, preflight=command.group == 'both')
        else:
            targets = {**self.targets, command.tcp: command.world_from_tcp}
            self._send_tcp(targets)
            self.targets = targets

    def _joint_trajectory(self, q, *, preflight):
        if self.targets:
            raise ValueError('TCP 控制中，请先停止并同步反馈')
        if preflight and self.station is not None:
            start = np.array(self.native.get_state().q).reshape(2, 7)
            # Bound the continuous segment proof budget as in the LeRobot Home path.
            count = max(1, int(np.ceil(np.max(np.abs(q - start)) / .02)))
            prev = start
            for step in range(1, count + 1):
                end = start + (q - start) * (step / count)
                hit = self.station.check_joint_path(prev, end)
                if not hit.safe:
                    raise ValueError(f'轨迹预检拦截 · {hit.pair} · 净余量 {hit.clearance * 1000:.3f} mm')
                prev = end
        self.native.request_joint_trajectory(*q, self.duration)

    def hold_reason(self, status):
        if status['filter_latched'] or status['filter_hold_count'] > self.acknowledged_holds:
            return 'RoboGuard 已拦停双臂，请停止并同步反馈后提交新的安全目标'
        if self.release_sequence is not None:
            return '正在停止双臂，等候停稳反馈'
        if status['ik_failure_count'] > self.acknowledged_ik_failures:
            return 'IK 拒绝目标，双臂已保持。请停止并同步反馈后提交新目标'
        return ''

    def refresh_tcp(self, status):
        reason = self.hold_reason(status)
        if reason:
            self.targets.clear()
        elif self.targets:
            self._send_tcp(self.targets)
        return reason

    def _send_tcp(self, targets):
        active = [s in targets for s in SIDES]
        poses = [np.linalg.solve(self.world_from_base[s], targets[s]) if s in targets
                 else np.eye(4) for s in SIDES]
        self.native.submit_cartesian_targets(poses[0].ravel(), poses[1].ravel(), active, active)

    def stop_motion(self):
        self.targets.clear()
        self.native.cancel()
        identity = np.eye(4).ravel()
        self.release_sequence = self.native.submit_cartesian_targets(identity, identity, [False, False], [True, True])

    def stopped_feedback(self, status):
        """Wait for the planner's release and the simulator's measured position/velocity."""
        if (self.release_sequence is None or status['consumed_sequence'] < self.release_sequence
                or status['filter_latched'] or status['trajectory_active']):
            return None
        state = self.native.get_state()
        if (not state.valid or state.as_dict()['command_target_sequence'] < self.release_sequence
                or np.max(np.abs(state.dq)) > 1e-6
                or not np.allclose(state.q, state.last_command_q, rtol=0, atol=1e-8)):
            return None
        self.release_sequence = None
        self.acknowledged_holds = status['filter_hold_count']
        self.acknowledged_ik_failures = status['ik_failure_count']
        return self._snapshot(state)

    def close(self):
        self.targets.clear()
        self.native.stop()
