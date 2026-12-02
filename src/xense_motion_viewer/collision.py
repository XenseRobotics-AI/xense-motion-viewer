"""Station collision for the workbench, built on ``xense_roboguard``.

libpyelite owns planning, the joint limiters and the sender. xense-roboguard
owns collision geometry, the barrier and step certification. This module is the
host glue that used to live inside libpyelite's ``StationGuard::tick``: it feeds
each arm's planned reference and candidate step into the guard, applies the
certified step, and re-anchors a corrected arm.

Nothing here is Elite-specific beyond the station's joint/frame names, which are
read from the loaded assembly.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pinocchio as pin

from libpyelite.assembly import Assembly, AssemblyModel
from libpyelite.control_profile import native_config
from libpyelite.sim import Simulation, StationSimulation
from xense_roboguard import Arm, ArmInput, Station

from .stations import STATION_ASSETS


class _EliteAssembly(Assembly):
    """Use the SDK's calibrated frame accessors with XMV's station assets."""

    def __init__(self, name, end_effector=None):
        catalog = json.loads((STATION_ASSETS / "elite-catalog.json").read_text())
        for entry in catalog["models"]:
            if end_effector is not None and end_effector != entry["end_effector"]:
                continue
            if name in (entry["id"], *entry["aliases"]) or (end_effector and name == entry["station"]):
                break
        else:
            raise ValueError(f"Unsupported Elite model: {name!r}, end_effector={end_effector!r}")
        self.model = AssemblyModel(**entry)
        self.name = self.model.id
        self.station = self.model.station
        self.end_effector = self.model.end_effector
        self.root = STATION_ASSETS / self.model.directory
        self.metadata = json.loads((self.root / "control.json").read_text())
        self.urdf = self.root / self.metadata["assembly_urdf"]


def _result_text(result):
    return (
        f"safe={bool(result.safe)} distance={float(result.minimum_distance):.6f} m "
        f"pair={result.pair} clearance={float(result.clearance):.6f} m"
    )


class GuardedStationSimulation(StationSimulation):
    """``StationSimulation`` whose steps pass through the xense-roboguard guard.

    ``collision`` and ``guard`` are the roboguard objects, so the existing
    adapters keep the interface they used before the split (``collision.shapes``,
    ``collision.check``, ``collision.check_segment``, ``guard.configure_grippers``,
    ``guard.update_grippers``).
    """

    def __init__(self, station=None, initial_q=None, tool=None, settings=None,
                 collision_profile=None, *, end_effector=None, hardware_test_mode=False):
        requested = (settings or {}).get("native_assembly")
        self.assembly = _EliteAssembly(station or requested or "diagonal-08", end_effector)
        if requested and _EliteAssembly(requested).name != self.assembly.name:
            raise ValueError("Selected model and recipe native_assembly must agree")
        self.urdf_path = self.assembly.urdf
        self.model = pin.buildModelFromUrdf(str(self.urdf_path))
        self.indices = {
            side: [self.model.joints[self.model.getJointId(f"{side}_{joint}")].idx_q for joint in self.joint_names]
            for side in ("left", "right")
        }
        self.settings = (json.loads((self.assembly.root / "simulation_profile.json").read_text())
                         if settings is None else settings)
        self.configs = {side: native_config(self.settings, side, self.assembly, tool) for side in self.indices}
        self.arms = {
            side: Simulation(cfg.model_path, self.settings.get(f"{side}_start_position_rad",
                                                               self.assembly.initial_pose(side)),
                             np.asarray(cfg.tool).reshape(4, 4), cfg.ik, cfg.planner)
            for side, cfg in self.configs.items()
        }
        self.joint_limits = np.concatenate([
            np.column_stack((arm.model.lower_limits, arm.model.upper_limits)) for arm in self.arms.values()
        ])
        if initial_q is not None:
            self.reset(initial_q)
        self.home_q = self.q.copy()
        self.home_q.setflags(write=False)
        self.collision = None
        self.guard = None
        self.collision_error = None
        self.last_collision = None
        self._collision_layer = None
        if collision_profile is not None or hardware_test_mode:
            self._install_collision("auto" if collision_profile is None else collision_profile, hardware_test_mode)

    # -- construction -----------------------------------------------------
    def _install_collision(self, profile, hardware_test_mode):
        root = self.assembly.root
        path = root / "collision.json" if profile == "auto" else Path(profile)
        arms = tuple(
            Arm(
                name=side,
                joints=tuple(f"{side}_{name}" for name in self.joint_names),
                root_frame=f"{side}_base_link",
                tool_frame=f"{side}_tool0",
                tool=np.asarray(arm.tool, dtype=float),
            )
            for side, arm in self.arms.items()
        )
        self._collision_layer = Station(
            urdf=self.urdf_path,
            profile=path,
            defaults=self.assembly.viewer_joint_defaults(),
            arms=arms,
            **({"hardware_test_mode": True} if hardware_test_mode else {}),
        )
        self.collision = self._collision_layer.collision
        self.guard = self._collision_layer.guard
        self.last_collision = self.collision.check(self.viewer_q())
        if not self.last_collision.safe:
            self.collision_error = f"Initial collision clearance invalid: {self.last_collision}"

    # -- step -------------------------------------------------------------
    def reset(self, q, side="both"):
        """Reset joints and clear the latched collision state, like the old station layer."""
        super().reset(q, side)
        guard = getattr(self, "guard", None)
        if guard is not None:
            guard.reset()
        self.collision_error = None

    def step(self):
        if self.collision is None:
            return super().step()
        if self.collision_error:
            raise RuntimeError(
                self.collision_error + "; reset explicitly to a checked safe configuration"
            )
        previous = self.q.copy()
        try:
            return self._guarded_step(previous)
        except Exception as exc:
            # Only inconsistent hard bounds or an already-violated clearance get
            # here: halt and latch, never resume on the next timer tick.
            for index, arm in enumerate(self.arms.values()):
                arm.reset(previous[index * 6 : (index + 1) * 6])
            self.collision_error = str(exc)
            raise

    def _inputs(self):
        inputs = []
        for arm in self.arms.values():
            planner, config = arm.planner, arm.config
            item = ArmInput()
            item.active = True
            item.q = np.asarray(planner.q(), dtype=float)
            item.reference = np.asarray(planner.reference(), dtype=float)
            item.pending = bool(planner.pending)
            item.joint_mode = bool(planner.joint_mode)
            item.joint_lower = np.asarray(planner.command_lower_limits(), dtype=float)
            item.joint_upper = np.asarray(planner.command_upper_limits(), dtype=float)
            item.joint_motion_limits = bool(config.joint_motion_limits)
            item.max_velocity = (
                np.asarray(config.max_joint_velocity, dtype=float)
                if config.joint_motion_limits
                else np.asarray(arm.model.velocity_limits, dtype=float) * float(config.velocity_scale)
            )
            item.max_acceleration = np.asarray(config.max_joint_acceleration, dtype=float)
            item.max_jerk = np.asarray(config.max_joint_jerk, dtype=float)
            item.goal = np.asarray(planner.goal, dtype=float).ravel()
            inputs.append(item)
        return inputs

    def _hold(self, previous, now, clearance=None):
        samples = {}
        for index, (side, arm) in enumerate(self.arms.items()):
            arm.planner.hold(previous[index * 6 : (index + 1) * 6], now)
            arm.pending = False
            arm.time += arm.config.period
            sample = arm.sample(previous[index * 6 : (index + 1) * 6])
            sample["collision_hold"] = True
            sample["collision_limited"] = True
            if clearance is not None:
                sample["collision_distance_m"] = float(clearance.minimum_distance)
            samples[side] = sample
        return samples

    def _guarded_step(self, previous):
        for arm in self.arms.values():
            arm.submit()
        period = next(iter(self.arms.values())).config.period
        now = next(iter(self.arms.values())).time
        # Tick-start inputs keep the previous reference (r0); the barrier is
        # linearised once at the published joints.
        inputs = self._inputs()
        context = self.guard.begin_tick(inputs, period)
        if context.hold:
            self.last_collision = self.collision.result(context.clearance)
            return self._hold(previous, now, context.clearance)

        # Plan this tick's reference, then hand the guard the new one. The
        # difference from r0 is the reference motion the barrier constrains.
        for arm in self.arms.values():
            arm.pending = bool(arm.planner.plan_reference(now))
        for item, arm in zip(inputs, self.arms.values(), strict=True):
            item.reference = np.asarray(arm.planner.reference(), dtype=float)
            item.pending = bool(arm.pending)
            item.joint_mode = bool(arm.planner.joint_mode)

        # Stage 1: pull each planned reference inside the barrier. A blocked arm
        # whose slide would not get its TCP closer is held instead of drifting.
        projected = self.guard.project_reference(context, inputs)
        for index, arm in enumerate(self.arms.values()):
            if not np.array_equal(projected.reference[index], inputs[index].reference):
                arm.planner.set_reference(projected.reference[index])

        # Stage 2: advance the limiters, then certify the candidate step.
        advanced = [
            np.asarray(arm.planner.advance(), dtype=float) if arm.planner.pending
            else np.asarray(arm.planner.q(), dtype=float)
            for arm in self.arms.values()
        ]
        certified = self.guard.certify_step(context, inputs, advanced)
        if certified.measured_geometry_hold:
            self.last_collision = self.collision.result(certified.clearance)
            return self._hold(previous, now, certified.clearance)

        samples = {}
        for index, (side, arm) in enumerate(self.arms.items()):
            q = np.asarray(certified.q[index], dtype=float)
            if certified.changed:
                status = arm.planner.status()
                # Keep the limiter's own derivatives plus the velocity this
                # correction removed; finite differences lag by a period.
                velocity = np.asarray(status.joint_velocity, dtype=float) + np.asarray(
                    certified.correction[index * 6 : (index + 1) * 6], dtype=float
                ) / period
                arm.planner.reanchor(q, velocity, np.asarray(status.joint_acceleration, dtype=float))
            if arm.sender:
                status = arm.planner.status()
                gated = np.asarray(
                    arm.sender.gate(q, status.joint_velocity, status.joint_acceleration, True)
                )
                if not np.array_equal(gated, q):
                    raise RuntimeError("Sender changed a station-approved sample")
                q = gated
            arm.q = q
            arm.pending = False
            arm.time += arm.config.period
            sample = arm.sample(previous[index * 6 : (index + 1) * 6])
            sample["collision_constraints"] = len(context.h)
            sample["collision_distance_m"] = float(certified.clearance.minimum_distance)
            sample["collision_limited"] = bool(certified.limited[index])
            sample["collision_hold"] = False
            samples[side] = sample
        self.last_collision = self.collision.result(certified.clearance)
        return samples
