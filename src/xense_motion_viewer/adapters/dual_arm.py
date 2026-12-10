"""Config-driven Qt-only dual-arm simulation using Pinocchio kinematics and RoboGuard."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from time import monotonic
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

from ..collision_geometry import collision_meshes
from ..contracts import RobotDescription, RobotState, ToolFrame
from ..control import ControlCapabilities, JointControl, JointTarget, TcpControl
from ..guarded_step import guarded_step
from .. import stations as _stations
from ..urdf import URDFModel, xyz_rpy

SIDES = ('left', 'right')


def _compact_joint_names(joints: tuple[str, ...]) -> tuple[str, ...]:
    names = []
    for index, joint in enumerate(joints):
        if len(joint) <= 20:
            names.append(joint)
        else:
            tail = joint.split('_')[-1]
            names.append(tail if tail else f'joint{index + 1}')
    return tuple(names)


@dataclass(frozen=True)
class IKSpec:
    damping: float = 0.01
    position_weight: float = 1.0
    orientation_weight: float = 1.0
    nullspace_gain: float = 0.05
    max_iterations: int = 12
    position_tolerance_m: float = 2e-4
    orientation_tolerance_rad: float = 1e-3
    reject_position_m: float = 2e-3
    reject_orientation_rad: float = 0.02

    @classmethod
    def from_dict(cls, data: dict | None) -> IKSpec:
        raw = data or {}
        spec = cls(
            damping=float(raw.get('damping', cls.damping)),
            position_weight=float(raw.get('position_weight', cls.position_weight)),
            orientation_weight=float(raw.get('orientation_weight', cls.orientation_weight)),
            nullspace_gain=float(raw.get('nullspace_gain', cls.nullspace_gain)),
            max_iterations=int(raw.get('max_iterations', cls.max_iterations)),
            position_tolerance_m=float(raw.get('position_tolerance_m', cls.position_tolerance_m)),
            orientation_tolerance_rad=float(raw.get('orientation_tolerance_rad', cls.orientation_tolerance_rad)),
            reject_position_m=float(raw.get('reject_position_m', cls.reject_position_m)),
            reject_orientation_rad=float(raw.get('reject_orientation_rad', cls.reject_orientation_rad)),
        )
        if (not np.isfinite([
                spec.damping, spec.position_weight, spec.orientation_weight, spec.nullspace_gain,
                spec.position_tolerance_m, spec.orientation_tolerance_rad,
                spec.reject_position_m, spec.reject_orientation_rad,
            ]).all()
                or spec.damping <= 0 or spec.position_weight <= 0 or spec.orientation_weight <= 0
                or spec.nullspace_gain < 0 or spec.max_iterations < 1
                or spec.position_tolerance_m <= 0 or spec.orientation_tolerance_rad <= 0
                or spec.reject_position_m < spec.position_tolerance_m
                or spec.reject_orientation_rad < spec.orientation_tolerance_rad):
            raise ValueError('Invalid IK parameters in station manifest')
        return spec


@dataclass(frozen=True)
class ArmConfig:
    side: str
    base_link: str
    tool_link: str
    tool_offset: np.ndarray
    joints: tuple[str, ...]
    display_names: tuple[str, ...]
    home_q: np.ndarray
    max_joint_velocity: np.ndarray | None = None


@dataclass(frozen=True)
class GripperConfig:
    side: str
    driver_joint: str
    calibration: np.ndarray
    home_opening: float = 1.0
    max_velocity: float | None = None


@dataclass(frozen=True)
class CollisionConfig:
    profile: Path | None
    required_frames: tuple[str, ...]
    protection_label: str
    gripper_max_age_s: float = 0.1


@dataclass(frozen=True)
class StationSpec:
    id: str
    label: str
    root: Path
    urdf_path: Path
    urdf_sha256: str | None
    period: float
    default_duration: float
    tcp_linear_limit: float
    tcp_angular_limit: float
    joint_velocity_cap: float
    ik: IKSpec
    arms: dict[str, ArmConfig]
    grippers: dict[str, GripperConfig]
    collision: CollisionConfig
    viewer_joint_defaults: dict[str, float]


def load_station_spec(station: str | Path) -> StationSpec:
    """Load and validate a config-driven dual-arm station manifest."""
    if isinstance(station, Path):
        manifest = station / 'station.json' if station.is_dir() else station
    else:
        candidate = Path(station)
        if candidate.is_file():
            manifest = candidate
        elif candidate.is_dir() and (candidate / 'station.json').is_file():
            manifest = candidate / 'station.json'
        else:
            manifest = _stations.STATION_ASSETS / station / 'station.json'
    manifest = manifest.resolve(strict=True)
    root = manifest.parent
    data = json.loads(manifest.read_text(encoding='utf-8'))
    if data.get('schema') != 1:
        raise ValueError(f'Unsupported station manifest schema: {data.get("schema")!r}')
    station_id = str(data['id'])
    label = str(data['label'])
    if not station_id or not label:
        raise ValueError('Station id and label must be nonempty')

    assembly_id = data.get('xense_description_assembly_id')
    if assembly_id is not None:
        from xense_description import get_assembly_urdf
        urdf_path = get_assembly_urdf(assembly_id).resolve(strict=True)
    elif data.get('urdf') is not None:
        urdf_path = (root / data['urdf']).resolve(strict=True)
    else:
        raise ValueError(f'Station {station_id!r} must specify xense_description_assembly_id or urdf')

    expected_sha = data.get('urdf_sha256')
    if expected_sha is not None:
        actual_sha = hashlib.sha256(urdf_path.read_bytes()).hexdigest()
        if actual_sha != expected_sha:
            raise ValueError(
                f'Station {station_id!r} URDF sha256 mismatch: expected {expected_sha}, got {actual_sha}'
            )

    period = float(data.get('period_s', 0.01))
    default_duration = float(data.get('default_trajectory_duration_s', 3.0))
    tcp_linear_limit = float(data.get('tcp_linear_limit_mps', 0.25))
    tcp_angular_limit = float(data.get('tcp_angular_limit_radps', 1.0))
    joint_velocity_cap = float(data.get('joint_velocity_cap_radps', np.pi))
    if (not np.isfinite([period, default_duration, tcp_linear_limit, tcp_angular_limit, joint_velocity_cap]).all()
            or min(period, default_duration, tcp_linear_limit, tcp_angular_limit, joint_velocity_cap) <= 0):
        raise ValueError(f'Station {station_id!r} motion timing/speed parameters must be finite and positive')

    raw_arms = data.get('arms')
    if not isinstance(raw_arms, dict) or set(raw_arms) != set(SIDES):
        raise ValueError(f'Station {station_id!r} must declare both left and right arms')
    arms = {}
    for side in SIDES:
        entry = raw_arms[side]
        joints = tuple(str(j) for j in entry['joints'])
        if not joints or len(set(joints)) != len(joints):
            raise ValueError(f'Invalid joints for {station_id!r} {side} arm')
        home_q = np.asarray(entry['home_q_rad'], dtype=float)
        if home_q.shape != (len(joints),) or not np.isfinite(home_q).all():
            raise ValueError(f'home_q_rad length/values invalid for {station_id!r} {side} arm')
        max_vel_raw = entry.get('max_joint_velocity_radps')
        max_vel = None
        if max_vel_raw is not None:
            max_vel = np.asarray(max_vel_raw, dtype=float)
            if max_vel.shape != (len(joints),) or not np.isfinite(max_vel).all() or np.any(max_vel <= 0):
                raise ValueError(f'max_joint_velocity_radps invalid for {station_id!r} {side} arm')
        display_raw = entry.get('display_joint_names')
        if display_raw is not None:
            display_names = tuple(str(n) for n in display_raw)
            if len(display_names) != len(joints):
                raise ValueError(f'display_joint_names length mismatch for {station_id!r} {side} arm')
        else:
            display_names = _compact_joint_names(joints)
        tool_offset = xyz_rpy(entry.get('tool_offset_xyz', (0.0, 0.0, 0.0)),
                              entry.get('tool_offset_rpy', (0.0, 0.0, 0.0)))
        arms[side] = ArmConfig(
            side=side,
            base_link=str(entry['base_link']),
            tool_link=str(entry['tool_link']),
            tool_offset=tool_offset,
            joints=joints,
            display_names=display_names,
            home_q=home_q,
            max_joint_velocity=max_vel,
        )

    raw_grippers = data.get('grippers') or {}
    if not isinstance(raw_grippers, dict) or not set(raw_grippers) <= set(SIDES):
        raise ValueError(f'Station {station_id!r} grippers must be keyed by left/right')
    grippers = {}
    for side in SIDES:
        if side not in raw_grippers:
            continue
        entry = raw_grippers[side]
        knots = np.asarray(entry['calibration'], dtype=float)
        home_opening = float(entry.get('home_opening', 1.0))
        if not np.isfinite(home_opening) or not 0.0 <= home_opening <= 1.0:
            raise ValueError(f'Invalid home_opening for {station_id!r} {side} gripper')
        max_vel_g = entry.get('max_velocity_radps')
        max_vel_g = None if max_vel_g is None else float(max_vel_g)
        if max_vel_g is not None and (not np.isfinite(max_vel_g) or max_vel_g <= 0):
            raise ValueError(f'Invalid gripper max_velocity_radps for {station_id!r} {side}')
        grippers[side] = GripperConfig(
            side=side,
            driver_joint=str(entry['driver_joint']),
            calibration=knots,
            home_opening=home_opening,
            max_velocity=max_vel_g,
        )

    raw_collision = data.get('collision') or {}
    profile_raw = raw_collision.get('profile', 'collision.json')
    profile_path = None if profile_raw is None else (root / profile_raw)
    required_frames = tuple(str(f) for f in raw_collision.get('required_frames', ()))
    protection_label = str(raw_collision.get('protection_label', 'RoboGuard 已启用 · 双臂与工位碰撞保护'))
    gripper_max_age_s = float(raw_collision.get('gripper_max_age_s', 0.1))
    if not np.isfinite(gripper_max_age_s) or gripper_max_age_s <= 0:
        raise ValueError(f'Invalid gripper_max_age_s for {station_id!r}')
    collision = CollisionConfig(
        profile=profile_path,
        required_frames=required_frames,
        protection_label=protection_label,
        gripper_max_age_s=gripper_max_age_s,
    )

    viewer_defaults = {str(k): float(v) for k, v in (data.get('viewer_joint_defaults') or {}).items()}
    return StationSpec(
        id=station_id,
        label=label,
        root=root,
        urdf_path=urdf_path,
        urdf_sha256=expected_sha,
        period=period,
        default_duration=default_duration,
        tcp_linear_limit=tcp_linear_limit,
        tcp_angular_limit=tcp_angular_limit,
        joint_velocity_cap=joint_velocity_cap,
        ik=IKSpec.from_dict(data.get('ik')),
        arms=arms,
        grippers=grippers,
        collision=collision,
        viewer_joint_defaults=viewer_defaults,
    )


class PinocchioArmKinematics:
    """Per-arm FK, SE(3) pose interpolation, and damped least squares IK via Pinocchio."""

    def __init__(self, urdf_path: Path, arms: dict[str, ArmConfig]):
        self.model = pin.buildModelFromUrdf(str(urdf_path))
        self.data = self.model.createData()
        self.neutral = pin.neutral(self.model)
        self.arms = arms
        self.q_indices: dict[str, list[int]] = {}
        self.v_indices: dict[str, list[int]] = {}
        self.base_fids: dict[str, int] = {}
        self.tool_fids: dict[str, int] = {}
        self.tool_offsets: dict[str, pin.SE3] = {}
        self.tool_action_inv: dict[str, np.ndarray] = {}
        self.world_from_base: dict[str, np.ndarray] = {}
        self.world_from_base_se3: dict[str, pin.SE3] = {}

        pin.forwardKinematics(self.model, self.data, self.neutral)
        pin.updateFramePlacements(self.model, self.data)
        for side in SIDES:
            arm = arms[side]
            if not self.model.existFrame(arm.base_link):
                raise ValueError(f'Unknown base_link frame in URDF: {arm.base_link!r}')
            if not self.model.existFrame(arm.tool_link):
                raise ValueError(f'Unknown tool_link frame in URDF: {arm.tool_link!r}')
            q_idx, v_idx = [], []
            for joint_name in arm.joints:
                if not self.model.existJointName(joint_name):
                    raise ValueError(f'Unknown arm joint in URDF: {joint_name!r}')
                joint = self.model.joints[self.model.getJointId(joint_name)]
                if joint.nq != 1 or joint.nv != 1:
                    raise ValueError(f'Arm joint must be 1-DOF scalar joint: {joint_name!r}')
                q_idx.append(joint.idx_q)
                v_idx.append(joint.idx_v)
            self.q_indices[side] = q_idx
            self.v_indices[side] = v_idx
            self.base_fids[side] = self.model.getFrameId(arm.base_link)
            self.tool_fids[side] = self.model.getFrameId(arm.tool_link)
            offset = pin.SE3(arm.tool_offset[:3, :3].copy(), arm.tool_offset[:3, 3].copy())
            self.tool_offsets[side] = offset
            self.tool_action_inv[side] = offset.toActionMatrixInverse()
            base_se3 = self.data.oMf[self.base_fids[side]].copy()
            self.world_from_base_se3[side] = base_se3
            self.world_from_base[side] = np.array(base_se3.homogeneous, dtype=float)

    def _full_q(self, side: str, q_arm: np.ndarray) -> np.ndarray:
        q_full = self.neutral.copy()
        q_full[self.q_indices[side]] = q_arm
        return q_full

    def fk_world(self, side: str, q_arm: np.ndarray) -> np.ndarray:
        q_full = self._full_q(side, q_arm)
        pin.forwardKinematics(self.model, self.data, q_full)
        pin.updateFramePlacement(self.model, self.data, self.tool_fids[side])
        pose = self.data.oMf[self.tool_fids[side]] * self.tool_offsets[side]
        return np.array(pose.homogeneous, dtype=float)

    def fk_base(self, side: str, q_arm: np.ndarray) -> np.ndarray:
        q_full = self._full_q(side, q_arm)
        pin.forwardKinematics(self.model, self.data, q_full)
        pin.updateFramePlacement(self.model, self.data, self.tool_fids[side])
        world_from_tcp = self.data.oMf[self.tool_fids[side]] * self.tool_offsets[side]
        base_from_tcp = self.world_from_base_se3[side].actInv(world_from_tcp)
        return np.array(base_from_tcp.homogeneous, dtype=float)

    @staticmethod
    def interpolate_pose(current: np.ndarray, target: np.ndarray, dt: float,
                         linear_limit: float, angular_limit: float) -> np.ndarray:
        cur_p, tgt_p = current[:3, 3], target[:3, 3]
        cur_r, tgt_r = current[:3, :3], target[:3, :3]
        linear = float(np.linalg.norm(tgt_p - cur_p))
        rot_vec = pin.log3(cur_r.T @ tgt_r)
        angular = float(np.linalg.norm(rot_vec))
        duration = max(dt, linear / linear_limit, angular / angular_limit)
        alpha = min(1.0, dt / duration)
        result = np.eye(4)
        result[:3, 3] = cur_p + alpha * (tgt_p - cur_p)
        result[:3, :3] = cur_r @ pin.exp3(alpha * rot_vec)
        return result

    def solve_ik(self, side: str, waypoint_base: np.ndarray, q_start: np.ndarray,
                 max_step: np.ndarray, q_home: np.ndarray, lower: np.ndarray, upper: np.ndarray,
                 spec: IKSpec) -> tuple[bool, np.ndarray]:
        q_idx = self.q_indices[side]
        v_idx = self.v_indices[side]
        tool_fid = self.tool_fids[side]
        offset = self.tool_offsets[side]
        action_inv = self.tool_action_inv[side]
        dof = len(q_idx)

        target_world = self.world_from_base_se3[side] * pin.SE3(
            waypoint_base[:3, :3].copy(), waypoint_base[:3, 3].copy()
        )
        weights = np.array([
            spec.position_weight, spec.position_weight, spec.position_weight,
            spec.orientation_weight, spec.orientation_weight, spec.orientation_weight,
        ], dtype=float)
        reg = (spec.damping ** 2) * np.eye(dof)
        eye_dof = np.eye(dof)

        q = np.asarray(q_start, dtype=float).copy()
        q_full = self.neutral.copy()
        pos_err = float('inf')
        ori_err = float('inf')

        for _ in range(spec.max_iterations):
            q_full[q_idx] = q
            pin.computeJointJacobians(self.model, self.data, q_full)
            pin.updateFramePlacement(self.model, self.data, tool_fid)
            current_world = self.data.oMf[tool_fid] * offset
            pos_err = float(np.linalg.norm(target_world.translation - current_world.translation))
            ori_err = float(np.linalg.norm(pin.log3(current_world.rotation.T @ target_world.rotation)))
            if pos_err <= spec.position_tolerance_m and ori_err <= spec.orientation_tolerance_rad:
                break
            err = pin.log6(current_world.actInv(target_world)).vector
            jac_tool = pin.getFrameJacobian(self.model, self.data, tool_fid, pin.LOCAL)[:, v_idx]
            jac = action_inv @ jac_tool
            jw = weights[:, None] * jac
            ew = weights * err
            hessian = jw.T @ jw + reg
            dq = np.linalg.solve(hessian, jw.T @ ew)
            if dof > 6 and spec.nullspace_gain > 0.0:
                nullspace = eye_dof - np.linalg.solve(hessian, jw.T @ jw)
                posture = np.clip(spec.nullspace_gain * (q_home - q), -0.05, 0.05)
                dq = dq + nullspace @ posture
            step_scale = max(1.0, float(np.max(np.abs(dq)) / 0.25))
            q = np.clip(q + dq / step_scale, lower, upper)

        q_full[q_idx] = q
        pin.forwardKinematics(self.model, self.data, q_full)
        pin.updateFramePlacement(self.model, self.data, tool_fid)
        final_world = self.data.oMf[tool_fid] * offset
        pos_err = float(np.linalg.norm(target_world.translation - final_world.translation))
        ori_err = float(np.linalg.norm(pin.log3(final_world.rotation.T @ target_world.rotation)))
        if (not np.isfinite(q).all()
                or pos_err > spec.reject_position_m
                or ori_err > spec.reject_orientation_rad):
            return False, np.asarray(q_start, dtype=float).copy()

        delta = q - q_start
        vel_scale = max(1.0, float(np.max(np.abs(delta) / max_step)))
        q_next = np.clip(q_start + delta / vel_scale, lower, upper)
        return True, q_next


class SimulatedGrippers:
    """Rate-limited simulated grippers with mimic expansion and RoboGuard sync.

    Duck-type compatible with ``adapters.elite_gripper.make_gripper_panel``.
    """

    def __init__(self, urdf_joints: dict[str, ET.Element], configs: dict[str, GripperConfig],
                 max_age_s: float = 0.1):
        self.drivers: dict[str, str] = {}
        self.knots: dict[str, np.ndarray] = {}
        self.specs: dict[str, JointControl] = {}
        self.velocities: dict[str, float] = {}
        self.home: dict[str, float] = {}
        self.home_openings: dict[str, float] = {}
        self._driver_side_index: dict[str, int] = {}
        self._max_age_s = float(max_age_s)

        for side_index, side in enumerate(SIDES):
            if side not in configs:
                continue
            cfg = configs[side]
            joint = cfg.driver_joint
            if joint not in urdf_joints:
                raise ValueError(f'Unknown gripper driver joint in URDF: {joint!r}')
            element = urdf_joints[joint]
            jtype = element.attrib['type']
            limit = element.find('limit')
            knots = np.asarray(cfg.calibration, dtype=float)
            if (element.find('mimic') is not None
                    or jtype not in ('revolute', 'prismatic')
                    or limit is None
                    or knots.ndim != 2 or knots.shape[1] != 2 or len(knots) < 2
                    or not np.isfinite(knots).all() or np.any(np.diff(knots[:, 0]) <= 0)
                    or knots[0, 0] != 0.0 or knots[-1, 0] != 1.0
                    or not (np.all(np.diff(knots[:, 1]) > 0) or np.all(np.diff(knots[:, 1]) < 0))
                    or knots[:, 1].min() < float(limit.get('lower')) - 1e-12
                    or knots[:, 1].max() > float(limit.get('upper')) + 1e-12):
                raise ValueError(f'Invalid gripper opening calibration: {joint!r}')
            self.drivers[side] = joint
            self.knots[side] = knots.copy()
            self._driver_side_index[joint] = side_index
            unit = 'm' if jtype == 'prismatic' else 'rad'
            display_unit = 'mm' if jtype == 'prismatic' else 'deg'
            display_scale = 1000.0 if jtype == 'prismatic' else 180.0 / np.pi
            self.specs[joint] = JointControl(
                unit, float(knots[:, 1].min()), float(knots[:, 1].max()),
                display_unit, display_scale,
            )
            urdf_vel = float(limit.get('velocity'))
            vel = urdf_vel if cfg.max_velocity is None else min(urdf_vel, cfg.max_velocity)
            if not np.isfinite(vel) or vel <= 0:
                raise ValueError(f'Invalid gripper velocity limit: {joint!r}')
            self.velocities[joint] = vel
            self.home_openings[side] = cfg.home_opening
            self.home[joint] = float(np.interp(cfg.home_opening, knots[:, 0], knots[:, 1]))

        self.positions = self.home.copy()
        self.targets = self.home.copy()
        all_mimics = {
            name: (elem.find('mimic').get('joint'),
                   float(elem.find('mimic').get('multiplier', '1')),
                   float(elem.find('mimic').get('offset', '0')))
            for name, elem in urdf_joints.items()
            if elem.find('mimic') is not None
        }
        # Keep only mimic chains rooted at our declared gripper drivers.
        self.mimics: dict[str, tuple[str, float, float]] = {}
        self._joint_side_index: dict[str, int] = dict(self._driver_side_index)
        pending = dict(all_mimics)
        while pending:
            resolved = [n for n, (parent, _, _) in pending.items() if parent in self._joint_side_index]
            if not resolved:
                break
            for n in resolved:
                parent, scale, offset = pending.pop(n)
                self.mimics[n] = (parent, scale, offset)
                self._joint_side_index[n] = self._joint_side_index[parent]

        self._guard_configured = False
        self._sequence = 0
        self.blocked = False

    def target(self, side: str, opening: float) -> JointTarget:
        opening = float(opening)
        if not np.isfinite(opening) or not 0.0 <= opening <= 1.0:
            raise ValueError('Gripper opening must be finite in [0, 1] (closed to open)')
        knots = self.knots[side]
        return JointTarget(
            side + '_gripper',
            {self.drivers[side]: float(np.interp(opening, knots[:, 0], knots[:, 1]))},
        )

    def opening(self, side: str) -> float:
        knots = self.knots[side]
        if knots[-1, 1] < knots[0, 1]:
            knots = knots[::-1]
        return float(np.interp(self.positions[self.drivers[side]], knots[:, 1], knots[:, 0]))

    def expanded(self, positions: dict[str, float] | None = None) -> dict[str, float]:
        values = dict(self.positions if positions is None else positions)
        pending = dict(self.mimics)
        while pending:
            resolved = [n for n, (parent, _, _) in pending.items() if parent in values]
            if not resolved:
                raise ValueError('Unresolved gripper mimic joints')
            for n in resolved:
                parent, scale, offset = pending.pop(n)
                values[n] = values[parent] * scale + offset
        return values

    def _station_full_q(self, station, arm_q: dict[str, np.ndarray],
                        positions: dict[str, float] | None = None) -> np.ndarray:
        q_full = station.station_q(arm_q).copy()
        for name, value in self.expanded(positions).items():
            q_full[station.model.joints[station.model.getJointId(name)].idx_q] = value
        return q_full

    def publish(self, station) -> None:
        if station is None or not self.drivers:
            return
        values = self.expanded()
        names = sorted(values)
        if not self._guard_configured:
            side_indices = [self._joint_side_index[n] for n in names]
            station.guard.configure_grippers(names, side_indices, self._max_age_s)
            self._guard_configured = True
        self._sequence += 1
        now = monotonic()
        side_count = len(station.arms)
        station.guard.update_grippers(
            [values[n] for n in names],
            [now] * side_count,
            [self._sequence] * side_count,
            [True] * side_count,
        )

    def advance(self, period: float, arm_q: dict[str, np.ndarray], station) -> None:
        candidate = {
            n: q + float(np.clip(self.targets[n] - q, -self.velocities[n] * period, self.velocities[n] * period))
            for n, q in self.positions.items()
        }
        self.blocked = False
        if candidate != self.positions:
            if station is not None:
                q_before = self._station_full_q(station, arm_q, self.positions)
                q_after = self._station_full_q(station, arm_q, candidate)
                result = station.collision.check_segment(q_before, q_after)
                self.blocked = not result.safe
            if not self.blocked:
                self.positions = candidate
        if station is not None:
            self.publish(station)

    def stop(self) -> None:
        self.targets = self.positions.copy()
        self.blocked = False

    def reset(self, *, home: bool = False, station=None) -> None:
        if home:
            self.positions = self.home.copy()
        self.targets = self.positions.copy()
        self.blocked = False
        if station is not None:
            self.publish(station)


@dataclass
class JointTrajectory:
    start: dict[str, np.ndarray]
    goal: dict[str, np.ndarray]
    ticks: int
    index: int = 0


def _open_guarded_station(spec: StationSpec, profile: Path, tools: dict[str, ToolFrame],
                          defaults: dict[str, float]):
    from xense_roboguard import Arm, Station

    arms = tuple(
        Arm(
            side,
            spec.arms[side].joints,
            spec.arms[side].base_link,
            tools[side].parent_link,
            tools[side].link_from_tool,
        )
        for side in SIDES
    )
    station = Station(spec.urdf_path, profile, arms, defaults=defaults)
    if spec.collision.required_frames:
        present = {s['frame'] for s in station.collision.shapes}
        missing = set(spec.collision.required_frames) - present
        if missing:
            raise ValueError(f'{spec.id} collision profile is missing required frames {sorted(missing)}')
    return station


class DualArmSimulation:
    """Config-driven dual-arm Qt simulation sharing XMV's guarded_step + RoboGuard pipeline."""

    def __init__(self, station: str | Path, *, collision_profile: str | Path = 'auto',
                 instance_id: str | None = None):
        self.spec = load_station_spec(station)
        self.id = self.spec.id
        self.label = self.spec.label
        self.period = self.spec.period
        self.arm_joints = {side: self.spec.arms[side].joints for side in SIDES}
        self.display_joint_names = {side: self.spec.arms[side].display_names for side in SIDES}
        self.all_arm_joints = self.arm_joints['left'] + self.arm_joints['right']

        urdf = self.spec.urdf_path
        urdf_joints = {j.get('name'): j for j in ET.parse(urdf).findall('joint')}
        tools = {
            side: ToolFrame(self.spec.arms[side].tool_link, self.spec.arms[side].tool_offset)
            for side in SIDES
        }

        self.grippers = (
            SimulatedGrippers(urdf_joints, self.spec.grippers, self.spec.collision.gripper_max_age_s)
            if self.spec.grippers else None
        )
        gripper_driver_names = tuple(self.grippers.specs) if self.grippers is not None else ()
        controlled_names = self.all_arm_joints + gripper_driver_names

        defaults = dict(self.spec.viewer_joint_defaults)
        for name, elem in urdf_joints.items():
            if name not in controlled_names and elem.get('type') != 'fixed' and elem.find('mimic') is None:
                defaults.setdefault(name, 0.0)
        station_defaults = dict(defaults)
        if self.grippers is not None:
            station_defaults.update(self.grippers.expanded())

        self.station = None
        if collision_profile == 'off':
            self.protection = 'RoboGuard 已手动关闭'
        elif collision_profile == 'auto':
            if self.spec.collision.profile is not None:
                profile_path = self.spec.collision.profile
                self.station = _open_guarded_station(self.spec, profile_path, tools, station_defaults)
                self.protection = self.spec.collision.protection_label
            else:
                self.protection = 'RoboGuard 不可用 · 此机型无配套碰撞配置'
        else:
            profile_path = Path(collision_profile)
            self.station = _open_guarded_station(self.spec, profile_path, tools, station_defaults)
            self.protection = self.spec.collision.protection_label

        specs: dict[str, JointControl] = {}
        self.lower: dict[str, np.ndarray] = {}
        self.upper: dict[str, np.ndarray] = {}
        self.velocity: dict[str, np.ndarray] = {}
        self.acceleration: dict[str, np.ndarray] = {}
        self.jerk: dict[str, np.ndarray] = {}
        for side in SIDES:
            arm_cfg = self.spec.arms[side]
            lows, highs, vels = [], [], []
            for jname in arm_cfg.joints:
                limit = urdf_joints[jname].find('limit')
                if limit is None:
                    raise ValueError(f'Arm joint {jname!r} has no URDF <limit>')
                low, high = float(limit.attrib['lower']), float(limit.attrib['upper'])
                urdf_vel = float(limit.attrib['velocity'])
                specs[jname] = JointControl('rad', low, high, 'deg', 180.0 / np.pi)
                lows.append(low)
                highs.append(high)
                vels.append(min(self.spec.joint_velocity_cap, urdf_vel))
            self.lower[side] = np.asarray(lows, dtype=float)
            self.upper[side] = np.asarray(highs, dtype=float)
            vel_arr = np.asarray(vels, dtype=float)
            if arm_cfg.max_joint_velocity is not None:
                vel_arr = np.minimum(vel_arr, arm_cfg.max_joint_velocity)
            self.velocity[side] = vel_arr
            # Match Tianji's offline position servo envelope: |v|<=vmax => |dv/dt|<=2*vmax/dt, |da/dt|<=4*vmax/dt^2.
            self.acceleration[side] = 2.0 * vel_arr / self.period
            self.jerk[side] = 2.0 * self.acceleration[side] / self.period

        if self.grippers is not None:
            specs.update(self.grippers.specs)

        groups = {
            'left': self.arm_joints['left'],
            'right': self.arm_joints['right'],
            'both': self.all_arm_joints,
        }
        if self.grippers is not None:
            for side, driver in self.grippers.drivers.items():
                groups[side + '_gripper'] = (driver,)

        self._capabilities = ControlCapabilities(
            specs,
            groups,
            {side: TcpControl(side) for side in SIDES},
        )

        meshes = ()
        if self.station is not None:
            meshes = collision_meshes(
                dict(shape, frame=urdf_joints[shape['frame']].find('child').attrib['link'])
                if shape['frame'] in urdf_joints else shape
                for shape in self.station.collision.shapes
            )

        self._description = RobotDescription(
            instance_id or self.id,
            urdf,
            controlled_names,
            joint_defaults=defaults,
            tool_frames=tools,
            collision_meshes=meshes,
        )
        # Validate URDF graph and mimic resolution upfront via URDFModel.
        URDFModel(self._description)

        self.kinematics = PinocchioArmKinematics(urdf, self.spec.arms)
        self.world_from_base = self.kinematics.world_from_base
        self.tcp_linear_limit = self.spec.tcp_linear_limit
        self.tcp_angular_limit = self.spec.tcp_angular_limit
        self.duration = self.spec.default_duration

        self.home_q = {side: self.spec.arms[side].home_q.copy() for side in SIDES}
        for side in SIDES:
            if np.any(self.home_q[side] < self.lower[side]) or np.any(self.home_q[side] > self.upper[side]):
                raise ValueError(f'{self.id} {side} home_q_rad lies outside URDF joint limits')

        self.q = {side: self.home_q[side].copy() for side in SIDES}
        self.reference = {side: self.home_q[side].copy() for side in SIDES}
        self.time = 0.0
        self.targets: dict[str, np.ndarray] = {}
        self.trajectory: JointTrajectory | None = None
        self.trajectory_sequence = self.completed = 0
        self.ik_successes = self.ik_failures = 0
        self.ik_failed: dict[str, bool] = {side: False for side in SIDES}
        self.collision_limited: dict[str, bool] = {side: False for side in SIDES}
        self.collision_held: dict[str, bool] = {side: False for side in SIDES}
        self._in_collision_hold = False
        self._last_hold_pair: tuple[str, str] | None = None
        self.hold_reason = ''
        self.rejections = 0
        self.last_rejection = ''
        self.holds = 0
        self.last_collision = None
        self.rejected_path = None
        self.failed_trajectory = None

        if self.station is not None:
            if self.grippers is not None:
                self.grippers.publish(self.station)
            hit = self.station.check(self.q)
            self.last_collision = hit
            if not hit.safe:
                raise RuntimeError(
                    f'{self.id} 启动 Home 姿态未通过 RoboGuard 检查 · {hit.pair} · 净余量 {hit.clearance * 1000:.3f} mm'
                )

    def describe(self) -> RobotDescription:
        return self._description

    def capabilities(self) -> ControlCapabilities:
        return self._capabilities

    def home_target(self) -> JointTarget:
        positions = {
            joint: float(val)
            for side in SIDES
            for joint, val in zip(self.arm_joints[side], self.home_q[side], strict=True)
        }
        return JointTarget('both', positions)

    def snapshot(self) -> RobotState:
        positions = {
            joint: float(val)
            for side in SIDES
            for joint, val in zip(self.arm_joints[side], self.q[side], strict=True)
        }
        if self.grippers is not None:
            positions.update(self.grippers.positions)
        poses = {side: self.kinematics.fk_world(side, self.q[side]) for side in SIDES}
        return RobotState(self.time, positions, tcp_poses=poses, targets=self.targets)

    def _preflight(self, start: dict[str, np.ndarray], goal: dict[str, np.ndarray]) -> None:
        max_delta = max(float(np.max(np.abs(goal[s] - start[s]))) for s in SIDES)
        count = max(1, int(np.ceil(max_delta / 0.005)))
        previous = {s: start[s].copy() for s in SIDES}
        for index in range(1, count + 1):
            if self.grippers is not None:
                self.grippers.publish(self.station)
            alpha = index / count
            end = {s: start[s] + (goal[s] - start[s]) * alpha for s in SIDES}
            hit = self.station.check_joint_path(previous, end)
            if not hit.safe:
                raise ValueError(f'轨迹预检拦截 · {hit.pair} · 净余量 {hit.clearance * 1000:.3f} mm')
            previous = end

    def submit(self, command) -> None:
        command = self._capabilities.validate(command)
        if self.hold_reason:
            raise ValueError(self.hold_reason)
        if isinstance(command, JointTarget) and command.group.endswith('_gripper'):
            if self.grippers is None:
                raise ValueError('Station has no simulated grippers')
            self.grippers.targets.update(command.positions)
            return
        if not isinstance(command, JointTarget):
            if self.trajectory is not None:
                self.trajectory = None
                self.reference = {s: self.q[s].copy() for s in SIDES}
            self.targets[command.tcp] = command.world_from_tcp
            return
        goal = (
            {side: self.trajectory.goal[side].copy() for side in SIDES}
            if self.trajectory is not None
            else {side: self.q[side].copy() for side in SIDES}
        )
        for side in SIDES:
            if command.group in ('both', side):
                goal[side] = np.array([command.positions[n] for n in self.arm_joints[side]], dtype=float)
        if command.group == 'both' and self.station is not None:
            self._preflight(self.q, goal)
        self.targets.clear()
        self.reference = {s: self.q[s].copy() for s in SIDES}
        max_step = {s: 0.99 * self.velocity[s] * self.period for s in SIDES}
        ticks = max(
            1,
            *(int(np.ceil(float(np.max(np.abs(goal[s] - self.q[s]) / max_step[s])))) for s in SIDES),
        )
        self.trajectory = JointTrajectory(
            start={s: self.q[s].copy() for s in SIDES},
            goal=goal,
            ticks=ticks,
        )
        self.trajectory_sequence += 1

    def _cartesian_reference(self, goals: dict[str, np.ndarray]) -> list[np.ndarray] | None:
        candidate = [self.reference[side].copy() for side in SIDES]
        any_ok = False
        for index, side in enumerate(SIDES):
            if side not in goals:
                self.ik_failed[side] = False
                continue
            current = self.kinematics.fk_base(side, self.reference[side])
            target = goals[side].reshape(4, 4)
            waypoint = self.kinematics.interpolate_pose(
                current, target, self.period, self.tcp_linear_limit, self.tcp_angular_limit,
            )
            max_step = self.period * self.velocity[side]
            ok, q_next = self.kinematics.solve_ik(
                side, waypoint, self.reference[side], max_step, self.home_q[side],
                self.lower[side], self.upper[side], self.spec.ik,
            )
            if not ok:
                self.ik_failures += 1
                self.ik_failed[side] = True
                # Hold only the failing arm at its current safe reference without disturbing the other arm.
                candidate[index] = self.reference[side].copy()
                continue
            self.ik_failed[side] = False
            candidate[index] = q_next
            any_ok = True
        if any_ok:
            self.ik_successes += 1
        return candidate

    def _guard_inputs(self, goals: dict[str, np.ndarray]):
        from xense_roboguard import ArmInput

        inputs = []
        plan = self.trajectory
        for side in SIDES:
            arm = ArmInput()
            arm.active = side in goals if plan is None else bool(np.any(self.q[side] != plan.goal[side]))
            arm.pending = False
            arm.q = self.q[side]
            arm.reference = self.reference[side]
            arm.joint_mode = plan is not None
            arm.joint_lower = self.lower[side]
            arm.joint_upper = self.upper[side]
            arm.joint_motion_limits = True
            arm.max_velocity = self.velocity[side]
            arm.max_acceleration = self.acceleration[side]
            arm.max_jerk = self.jerk[side]
            if side in goals:
                arm.goal = goals[side]
            inputs.append(arm)
        return inputs

    def _advance(self, reference) -> list[np.ndarray]:
        advanced = []
        for index, side in enumerate(SIDES):
            ref = np.asarray(reference[index], dtype=float)
            delta = ref - self.q[side]
            scale = max(1.0, float(np.max(np.abs(delta) / (self.velocity[side] * self.period))))
            advanced.append(ref if scale == 1.0 else self.q[side] + delta / scale)
        return advanced

    def _record_collision_hold(self, requested, accepted, clearance=None) -> None:
        """Record an Elite-style RoboGuard barrier hold without clearing targets or disturbing the other arm."""
        acc_dict = {side: np.asarray(accepted[i], dtype=float) for i, side in enumerate(SIDES)}
        if clearance is not None:
            hit = self.station.collision.result(clearance)
        else:
            hit = self.station.check(acc_dict, cutoff=self.station.collision.detection_distance)
        self.last_collision = hit
        pair = tuple(hit.pair) if hit.pair else None
        if not self._in_collision_hold or pair != self._last_hold_pair:
            req_dict = {side: np.asarray(requested[i], dtype=float) for i, side in enumerate(SIDES)}
            self.rejected_path = self.station.check_joint_path(self.q, req_dict)
            if pair is None and self.rejected_path.pair:
                pair = tuple(self.rejected_path.pair)
            self.failed_trajectory = self.trajectory_sequence if self.trajectory else None
            self.holds += 1
            self._in_collision_hold = True
            self._last_hold_pair = pair

    def _clear_collision_state(self) -> None:
        self.collision_limited = {side: False for side in SIDES}
        self.collision_held = {side: False for side in SIDES}
        self._in_collision_hold = False
        self._last_hold_pair = None

    def _guarded_step(self, goals: dict[str, np.ndarray]) -> list[np.ndarray] | None:
        from xense_roboguard import StepStatus

        inputs = self._guard_inputs(goals)

        def plan_reference(items):
            reference = self._plan_reference(goals)
            if reference is None:
                return False
            for item, target in zip(items, reference, strict=True):
                item.pending = item.active and (
                    not np.array_equal(target, item.reference)
                    or not np.array_equal(target, item.q)
                )
                item.reference = target
            return True

        context, projected, result = guarded_step(
            self.station.guard, inputs, self.period, plan_reference, self._advance,
        )
        if context.hold:
            current = [self.q[s].copy() for s in SIDES]
            self.collision_held = {side: True for side in SIDES}
            self.collision_limited = {side: True for side in SIDES}
            self._record_collision_hold(current, current, context.clearance)
            self.reference = {side: self.q[side].copy() for side in SIDES}
            return current
        if result is None:
            return None
        if result.status not in (StepStatus.SAFE, StepStatus.RETREAT, StepStatus.INTERCEPTED_HOLD):
            raise RuntimeError(f'未支持的 RoboGuard 检查结果 {result.status}')
        accepted = [np.asarray(q_arm, dtype=float) for q_arm in result.q]
        requested = [np.asarray(item.reference, dtype=float) for item in inputs]

        held_flags = [
            bool(projected.held[i]) or bool(result.measured_geometry_hold)
            for i in range(len(SIDES))
        ]
        if result.status == StepStatus.INTERCEPTED_HOLD:
            for i, side in enumerate(SIDES):
                if not inputs[i].active or held_flags[i]:
                    continue
                stalled = float(np.max(np.abs(accepted[i] - self.q[side]))) < 1e-4
                if stalled and bool(result.limited[i]):
                    held_flags[i] = True
            if not any(held_flags):
                req_dict = {side: requested[i] for i, side in enumerate(SIDES)}
                if not self.station.check_joint_path(self.q, req_dict).safe:
                    for i in range(len(SIDES)):
                        if inputs[i].active and (bool(result.limited[i]) or float(np.max(np.abs(accepted[i] - requested[i]))) > 1e-6):
                            held_flags[i] = True

        self.collision_held = {side: held_flags[i] for i, side in enumerate(SIDES)}
        self.collision_limited = {
            side: bool(result.limited[i]) or held_flags[i]
            for i, side in enumerate(SIDES)
        }
        if any(held_flags):
            self._record_collision_hold(requested, accepted, result.clearance)
        else:
            self.last_collision = self.station.collision.result(result.clearance)
            self._in_collision_hold = False
            self._last_hold_pair = None

        # Elite-style reference sync: keep free Cartesian arms on projected reference,
        # and anchor limited/held/joint-mode arms to their certified safe accepted q.
        for i, side in enumerate(SIDES):
            if self.targets and not (result.changed and result.limited[i]) and not held_flags[i]:
                self.reference[side] = np.asarray(projected.reference[i], dtype=float)
            else:
                self.reference[side] = accepted[i].copy()
        return accepted

    def _plan_reference(self, goals: dict[str, np.ndarray]) -> list[np.ndarray] | None:
        plan = self.trajectory
        if plan is not None:
            plan.index = min(plan.index + 1, plan.ticks)
            candidate = []
            for s in SIDES:
                delta = plan.goal[s] - self.q[s]
                max_step = 0.99 * self.velocity[s] * self.period
                scale = max(1.0, float(np.max(np.abs(delta) / max_step)))
                candidate.append(plan.goal[s].copy() if scale == 1.0 else self.q[s] + delta / scale)
        else:
            candidate = self._cartesian_reference(goals)
            if candidate is None:
                return None

        for side, q_arm in zip(SIDES, candidate, strict=True):
            if not np.isfinite(q_arm).all():
                self._hold('候选位置含非有限数值，双臂已保持。请停止并同步反馈')
                return None
            if (q_arm < self.lower[side]).any() or (q_arm > self.upper[side]).any():
                self._reject_target('目标超出关节限位，双臂保持。可直接拖回或提交新目标。')
                return None
        return candidate

    def step(self) -> None:
        """Advance exactly one simulation tick. Reads and command submission never advance time."""
        self.time += self.period
        if self.grippers is not None:
            if not self.hold_reason:
                self.grippers.advance(self.period, self.q, self.station)
            elif self.station is not None:
                self.grippers.publish(self.station)
        plan = self.trajectory
        if plan is None and not self.targets:
            return
        goals = {
            side: np.linalg.solve(self.world_from_base[side], target).ravel()
            for side, target in self.targets.items()
        }
        if self.station is not None:
            try:
                candidate = self._guarded_step(goals)
            except (RuntimeError, ValueError) as exc:
                self._hold(f'RoboGuard 检查失败，双臂已保持 · {exc}')
                raise
        else:
            candidate = self._plan_reference(goals)
            if candidate is not None:
                self.reference = {side: candidate[i].copy() for i, side in enumerate(SIDES)}
        if candidate is None:
            return
        self.q = {side: candidate[i].copy() for i, side in enumerate(SIDES)}
        if (self.trajectory is not None
                and all(np.allclose(self.q[s], self.trajectory.goal[s], atol=1e-10, rtol=0) for s in SIDES)):
            self.trajectory = None
            self.completed = self.trajectory_sequence

    def _reject_target(self, message: str) -> None:
        self.reference = {side: self.q[side].copy() for side in SIDES}
        self.trajectory = None
        self.targets.clear()
        self.rejections += 1
        self.last_rejection = message

    def _hold(self, reason: str) -> None:
        self.reference = {side: self.q[side].copy() for side in SIDES}
        self.trajectory = None
        self.targets.clear()
        self.ik_failed = {side: False for side in SIDES}
        self._clear_collision_state()
        self.hold_reason = reason

    def stop_motion(self) -> None:
        self._hold('')
        if self.grippers is not None:
            self.grippers.stop()
        if self.station is not None:
            self.station.guard.reset()

    def reset_to_home(self) -> None:
        home_q = {side: self.home_q[side].copy() for side in SIDES}
        hit = None
        if self.station is not None:
            if self.grippers is not None:
                self.grippers.publish(self.station)
                q_full = self.grippers._station_full_q(self.station, home_q, self.grippers.home)
                hit = self.station.collision.check(q_full)
            else:
                hit = self.station.check(home_q)
            if not hit.safe:
                raise RuntimeError(
                    f'{self.id} Home 姿态碰撞校验失败 · {hit.pair} · 净余量 {hit.clearance * 1000:.3f} mm'
                )
        self.stop_motion()
        self.q = home_q
        self.reference = {side: self.home_q[side].copy() for side in SIDES}
        self.rejected_path = None
        self.failed_trajectory = None
        if self.grippers is not None:
            self.grippers.reset(home=True, station=self.station)
        if self.station is not None:
            self.last_collision = hit

    def close(self) -> None:
        self.stop_motion()
