"""XMV-driven M6-40 simulation using SDK kinematics and station step certification."""
from dataclasses import dataclass
from pathlib import Path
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


@dataclass
class JointTrajectory:
    start: np.ndarray
    goal: np.ndarray
    ticks: int
    index: int = 0


class TianjiSimulation:
    period = .01  # One Qt control tick, also usable without Qt or a wall clock.

    def __init__(self, model='tianji-wuji', *, assembly=None, collision_profile='auto'):
        import libpytianji as sdk

        self.label = MODELS[model]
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
        self.tcp_linear_limit, self.tcp_angular_limit = (
            (.25, 1.) if model == 'tianji-wuji' else (1., 3.14)
        )
        self.kinematics = sdk.PinkIKModel(tool_kine, tool_kine)
        self.interpolation = sdk.NativeTianjiController  # Only the SDK's stateless interpolation functions.
        self.lower = np.array([specs[n].lower for n in names]).reshape(2, 7)
        self.upper = np.array([specs[n].upper for n in names]).reshape(2, 7)
        self.velocity = np.minimum(np.pi, [float(joints[n].find('limit').attrib['velocity']) for n in names]).reshape(2, 7)
        self.duration = 3.
        self.time = 0.
        self.targets = {}
        self.trajectory = None
        self.trajectory_sequence = self.completed = 0
        self.ik_successes = self.ik_failures = 0
        self.hold_reason = ''
        self.rejections = 0
        self.last_rejection = ''
        self.holds = 0
        self.last_collision = None
        self.rejected_path = None
        self.failed_trajectory = None

        self.q = np.zeros_like(HOME)
        self.submit(JointTarget('both', dict(zip(names, HOME.ravel(), strict=True))))
        for _ in range(self.trajectory.ticks):
            self.step()
            if self.trajectory is None:
                break
        if self.holds:
            raise RuntimeError('RoboGuard 拦停天机启动轨迹，未到达 Home')
        if self.hold_reason or not np.allclose(self.q, HOME, atol=1e-8, rtol=0):
            raise RuntimeError(f'天机启动轨迹未到达 Home · {self.hold_reason}')
        self.time = 0.

    def describe(self):
        return self._description

    def capabilities(self):
        return self._capabilities

    def _tcp(self, arm):
        return np.asarray(self.kinematics.forward_kinematics(arm, self.q[arm])).reshape(4, 4)

    def snapshot(self):
        positions = dict(zip(self._description.joint_names, self.q.ravel(), strict=True))
        poses = {side: self.world_from_base[side] @ self._tcp(i) for i, side in enumerate(SIDES)}
        return RobotState(self.time, positions, tcp_poses=poses, targets=self.targets)

    def _preflight(self, start, goal):
        # Divide long segments to bound the continuous-path verifier's proof budget.
        count = max(1, int(np.ceil(np.max(np.abs(goal - start)) / .005)))
        previous = start
        for index in range(1, count + 1):
            end = start + (goal - start) * (index / count)
            hit = self.station.check_joint_path(previous, end)
            if not hit.safe:
                raise ValueError(f'轨迹预检拦截 · {hit.pair} · 净余量 {hit.clearance * 1000:.3f} mm')
            previous = end

    def submit(self, command):
        command = self._capabilities.validate(command)
        if self.hold_reason:
            raise ValueError(self.hold_reason)
        if self.trajectory is not None:
            raise ValueError('轨迹运行中，请等待完成或先停止')
        if not isinstance(command, JointTarget):
            self.targets[command.tcp] = command.world_from_tcp
            return
        if not np.isfinite(self.duration) or self.duration <= 0:
            raise ValueError('轨迹时长必须为有限正数')
        goal = self.q.copy()
        for index, side in enumerate(SIDES):
            if command.group in ('both', side):
                goal[index] = [command.positions[n] for n in GROUPS[side]]
        if command.group == 'both' and self.station:
            self._preflight(self.q, goal)
        # The peak slope of the SDK's quintic minimum-jerk curve is 1.875.
        duration = max(self.duration, float(np.max(1.875 * np.abs(goal - self.q) / self.velocity)))
        self.targets.clear()
        self.trajectory = JointTrajectory(self.q.copy(), goal, int(np.ceil(duration / self.period)))
        self.trajectory_sequence += 1

    def _cartesian_candidate(self):
        candidate = self.q.copy()
        for index, side in enumerate(SIDES):
            if side not in self.targets:
                continue
            current = self._tcp(index).ravel()
            target = np.linalg.solve(self.world_from_base[side], self.targets[side]).ravel()
            linear = self.interpolation.pose_translation_distance(current, target)
            angular = self.interpolation.pose_angular_distance(current, target)
            duration = max(self.period, linear / self.tcp_linear_limit, angular / self.tcp_angular_limit)
            waypoint = self.interpolation.interpolate_pose(current, target, self.period / duration)
            max_step = self.period * self.velocity[index]
            result = self.kinematics.solve(index, waypoint, self.q[index], max_step)
            if not result['success']:
                self.ik_failures += 1
                self._reject_target('IK 拒绝目标，双臂保持。可直接拖回或提交新目标。')
                return None
            delta = np.asarray(result['q']) - self.q[index]
            # Preserve the IK direction when a joint reaches its per-tick speed limit.
            candidate[index] += delta / max(1., np.max(np.abs(delta) / max_step))
        self.ik_successes += 1
        return candidate

    def _certify(self, candidate):
        from xense_roboguard import ArmInput, StepStatus

        inputs = []
        for i, q in enumerate(self.q):
            arm = ArmInput()
            arm.active = bool(np.any(q != candidate[i]))
            arm.q = arm.reference = q
            arm.joint_mode = True
            arm.joint_lower, arm.joint_upper = self.lower[i], self.upper[i]
            arm.max_velocity = self.velocity[i]
            inputs.append(arm)
        guard = self.station.guard
        context = guard.begin_tick(inputs, self.period)
        result = guard.certify_step(context, inputs, candidate)
        if result.status not in (StepStatus.SAFE, StepStatus.RETREAT, StepStatus.INTERCEPTED_HOLD):
            raise RuntimeError(f'未支持的 RoboGuard 检查结果 {result.status}')
        if result.status == StepStatus.INTERCEPTED_HOLD:
            # The minimum clearance at the accepted position can belong to a different pair.
            # Ask about the proposed segment separately when reporting a stop to the operator.
            self.rejected_path = self.station.check_joint_path(self.q, candidate)
            self.last_collision = self.station.check(result.q, cutoff=self.station.collision.detection_distance)
            self.failed_trajectory = self.trajectory_sequence if self.trajectory else None
            self.holds += 1
            # Discard the intercepted plan. A fresh command will start from result.q
            # and pass through the same whole-step certificate. Faults still latch.
            self._reject_target('RoboGuard 已拦停上个目标。可直接拖回或提交新的安全目标。')
        return np.asarray(result.q)

    def step(self):
        """Advance exactly one simulation tick. Reads and command submission never advance time."""
        self.time += self.period
        plan = self.trajectory
        if plan is not None:
            plan.index = min(plan.index + 1, plan.ticks)
            if plan.index == plan.ticks:
                candidate = plan.goal
            else:
                alpha = self.interpolation.minimum_jerk(plan.index / plan.ticks)
                # Roundoff near a legal endpoint must stay within the requested segment.
                candidate = np.clip(plan.start + alpha * (plan.goal - plan.start),
                                    np.minimum(plan.start, plan.goal), np.maximum(plan.start, plan.goal))
        elif self.targets:
            candidate = self._cartesian_candidate()
            if candidate is None:
                return
        else:
            return
        if not np.isfinite(candidate).all():
            self._hold('候选位置含非有限数值，双臂已保持。请停止并同步反馈')
            return
        if (candidate < self.lower).any() or (candidate > self.upper).any():
            self._reject_target('目标超出关节限位，双臂保持。可直接拖回或提交新目标。')
            return
        if self.station and np.any(candidate != self.q):
            try:
                candidate = self._certify(candidate)
            except (RuntimeError, ValueError) as exc:
                self._hold(f'RoboGuard 检查失败，双臂已保持 · {exc}')
                raise
        self.q = candidate.copy()
        if (self.trajectory is not None and plan.index == plan.ticks
                and np.allclose(self.q, plan.goal, atol=1e-10, rtol=0)):
            self.trajectory = None
            self.completed = self.trajectory_sequence

    def _reject_target(self, message):
        self.trajectory = None
        self.targets.clear()
        self.rejections += 1
        self.last_rejection = message

    def _hold(self, reason):
        self.trajectory = None
        self.targets.clear()
        self.hold_reason = reason

    def stop_motion(self):
        self._hold('')
        if self.station:
            self.station.guard.reset()

    def close(self):
        self.stop_motion()
