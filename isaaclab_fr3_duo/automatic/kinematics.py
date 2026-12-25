"""CPU Lula math for warehouse extraction; no USD, Omni, or simulator writes.

The caller supplies the *live* robot base including the spine-height offset.
Each model has only one seven-axis arm active. Finger articulation and the
other arm must not be inferred from that model's fixed frames. IK feasibility
and these arm spheres are not a complete collision/safety guarantee.

Lula and YAML are loaded lazily by construction; the caller configures its
Python library paths. There are no machine-specific import-path changes here.
"""
from __future__ import annotations

import importlib
import math
from pathlib import Path
from collections.abc import Mapping

import numpy as np


TCP_OFFSET = np.array([0.0, 0.0, 0.15])
LIMIT_MARGIN = 0.001


def _array(value, shape, name):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must be finite with shape {shape}")
    return result.copy()


def _rotation(value, name="rotation"):
    result = _array(value, (3, 3), name)
    if (not np.allclose(result.T @ result, np.eye(3), atol=1e-6, rtol=0)
            or not math.isclose(float(np.linalg.det(result)), 1.0, abs_tol=1e-6)):
        raise ValueError(f"{name} must be a proper orthonormal rotation")
    return result


def _quaternion_rotation(value):
    q = _array(value, (4,), "base_orientation_wxyz")
    length = np.linalg.norm(q)
    if length < 1e-12:
        raise ValueError("base_orientation_wxyz must be nonzero")
    w, x, y, z = q / length
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class DualArmKinematics:
    """Independent arm FK/seed-local IK plus explicit world-frame sphere maps."""

    def __init__(self, description_dir, base_position, base_orientation_wxyz):
        self._lula = importlib.import_module("lula")
        yaml = importlib.import_module("yaml")
        directory = Path(description_dir)
        urdf = directory / "mobile_fr3_duo_robotiq_2f85_usd_partial_aligned.urdf"
        self._robots, self._kinematics, self._spheres = {}, {}, {}
        self.names, self.lower, self.upper = {}, {}, {}
        for side in ("left", "right"):
            path = directory / f"{side}_arm_robotiq_tcp_description.yaml"
            robot = self._lula.load_robot(str(path), str(urdf))
            kin = robot.kinematics()
            count = kin.num_c_space_coords()
            names = [kin.c_space_coord_name(i) for i in range(count)]
            expected = [f"{side}_fr3v2_joint{i}" for i in range(1, 8)]
            if names != expected:
                raise RuntimeError(f"Unexpected {side} cspace order: {names}")
            self.names[side] = names
            self.lower[side] = np.array([kin.c_space_coord_limits(i).lower for i in range(count)])
            self.upper[side] = np.array([kin.c_space_coord_limits(i).upper for i in range(count)])
            if (not np.all(np.isfinite(self.lower[side]))
                    or not np.all(np.isfinite(self.upper[side]))
                    or np.any(self.upper[side] - self.lower[side] <= 2*LIMIT_MARGIN)):
                raise RuntimeError(f"Invalid {side} joint limits")
            self._robots[side], self._kinematics[side] = robot, kin
            frames = set(kin.frame_names())
            spheres = []
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
            for group in data.get("collision_spheres", []):
                for frame, entries in group.items():
                    if frame not in frames or not frame.startswith(f"{side}_fr3v2_link"):
                        raise RuntimeError(f"Unsupported arm collision frame: {frame}")
                    for entry in entries:
                        center = _array(entry["center"], (3,), f"{frame} sphere center")
                        radius = float(entry["radius"])
                        if not math.isfinite(radius) or radius <= 0:
                            raise RuntimeError(f"Invalid sphere radius on {frame}")
                        spheres.append((frame, center, radius))
            if not spheres:
                raise RuntimeError(f"No {side} arm collision spheres")
            self._spheres[side] = spheres
        self.set_base(base_position, base_orientation_wxyz)

    def load_arm_collision_spheres(self, description_paths):
        """Atomically replace only the guard's arm spheres from explicit YAMLs.

        ``description_paths`` must map exactly left/right to description paths.
        Every named frame must exist in that side's already-loaded FK model;
        only its ``{side}_fr3v2_link*`` spheres are retained. Known Robotiq
        frames are validated then skipped: the caller's live hand geometry
        guard owns moving fingers/gel/camera coverage. Other non-arm frames
        are rejected rather than silently weakening the arm guard.

        This does not reload Lula, alter FK/IK/cspace, or change joint limits.
        Both descriptions must validate before either side is replaced.
        Return the retained sphere count for each arm.
        """
        if not isinstance(description_paths, Mapping) or set(description_paths) != {"left", "right"}:
            raise ValueError("description_paths must map exactly left and right to YAML paths")
        yaml = importlib.import_module("yaml")
        parsed = {}
        for side in ("left", "right"):
            data = yaml.safe_load(Path(description_paths[side]).read_text(encoding="utf-8"))
            if not isinstance(data, Mapping) or not isinstance(data.get("collision_spheres"), list):
                raise ValueError(f"{side} description must contain a collision_spheres list")
            frames, spheres = set(self._kinematics[side].frame_names()), []
            for group in data["collision_spheres"]:
                if not isinstance(group, Mapping) or not group:
                    raise ValueError(f"{side} collision sphere group must be a nonempty mapping")
                for frame, entries in group.items():
                    if not isinstance(frame, str) or frame not in frames:
                        raise RuntimeError(f"Unknown FK collision frame: {frame}")
                    arm_frame = frame.startswith(f"{side}_fr3v2_link")
                    if not arm_frame and not frame.startswith(f"{side}_robotiq_"):
                        raise RuntimeError(f"Unsupported arm collision frame: {frame}")
                    if not isinstance(entries, list) or not entries:
                        raise ValueError(f"{frame} must contain a nonempty sphere list")
                    for entry in entries:
                        if not isinstance(entry, Mapping) or "center" not in entry or "radius" not in entry:
                            raise ValueError(f"{frame} sphere must contain center and radius")
                        center = _array(entry["center"], (3,), f"{frame} sphere center")
                        radius = float(entry["radius"])
                        if isinstance(entry["radius"], bool) or not math.isfinite(radius) or radius <= 0:
                            raise RuntimeError(f"Invalid sphere radius on {frame}")
                        if arm_frame:
                            spheres.append((frame, center, radius))
            if not spheres:
                raise RuntimeError(f"No {side} arm collision spheres")
            parsed[side] = spheres
        self._spheres = parsed
        return {side: len(spheres) for side, spheres in parsed.items()}

    def set_base(self, base_position, base_orientation_wxyz):
        """Update actual world base (caller must include current spine height)."""
        position = _array(base_position, (3,), "base_position")
        orientation = _quaternion_rotation(base_orientation_wxyz)
        self.base_position, self.base_rotation = position, orientation

    def _joints(self, side, q):
        if side not in self._kinematics:
            raise ValueError(f"Unknown arm side: {side!r}")
        return _array(q, (7,), f"{side} joints")

    def fk(self, side, q, frame=None):
        """Return selected frame world position and 3x3 rotation."""
        joints = self._joints(side, q)
        pose = self._kinematics[side].pose(joints, frame or f"{side}_tcp")
        position = _array(np.asarray(pose.translation).reshape(3), (3,), "FK position")
        rotation = _rotation(pose.rotation.matrix(), "FK rotation")
        return (self.base_position + self.base_rotation @ position,
                self.base_rotation @ rotation)

    def _check_limits(self, side, q):
        if (np.any(q < self.lower[side] + LIMIT_MARGIN - 1e-10)
                or np.any(q > self.upper[side] - LIMIT_MARGIN + 1e-10)):
            raise RuntimeError(f"{side} IK violates the {LIMIT_MARGIN} rad joint-limit margin")

    def solve(self, side, grasp, R, offset, q_seed, *, max_jump=0.25):
        """Seed-only IK with FK/limit/continuity checks; raises on any failure.

        R=None frees orientation but uses the seed FK orientation to convert
        the measured grasp-point offset into a TCP target. The output grasp
        position can therefore differ if orientation changes: position-only
        staging must use live feedback to recompute that offset each step.
        max_jump=None is for initial candidate diagnostics, never direct motion.
        """
        seed = self._joints(side, q_seed)
        grasp = _array(grasp, (3,), "grasp")
        offset = _array(offset, (3,), "grasp offset")
        if max_jump is not None and (not math.isfinite(float(max_jump)) or max_jump <= 0):
            raise ValueError("max_jump must be positive and finite, or None")
        orientation = self.fk(side, seed)[1] if R is None else _rotation(R)
        tcp = grasp + orientation @ (TCP_OFFSET - offset)
        local_p = self.base_rotation.T @ (tcp - self.base_position)
        local_r = self.base_rotation.T @ orientation
        config = self._lula.CyclicCoordDescentIkConfig()
        config.cspace_seeds = [seed.copy()]
        config.max_num_descents = 1  # Exactly the supplied seed; no random restart.
        config.position_tolerance = 0.001
        config.orientation_tolerance = 2*math.sin(math.radians(1)/2)
        if R is None:
            config.orientation_tolerance = 2.0
            config.ccd_orientation_weight = 0.0
            config.bfgs_orientation_weight = 0.0
        target = self._lula.Pose3(self._lula.Rotation3(local_r), local_p)
        result = self._lula.compute_ik_ccd(self._kinematics[side], target, f"{side}_tcp", config)
        if not result.success:
            raise RuntimeError(f"{side} seed-local IK did not converge")
        q = self._joints(side, result.cspace_position)
        self._check_limits(side, q)
        jump = float(np.max(np.abs(q-seed)))
        if max_jump is not None and jump > max_jump + 1e-10:
            raise RuntimeError(f"{side} IK branch jump {jump:.6f} rad exceeds {max_jump:.6f}")
        actual_p, actual_r = self.fk(side, q)
        position_error = float(np.linalg.norm(actual_p-tcp))
        angle_error = math.acos(float(np.clip((np.trace(actual_r @ orientation.T)-1)/2, -1, 1)))
        if position_error >= 0.002 or (R is not None and angle_error >= math.radians(3)):
            raise RuntimeError(f"{side} IK FK error: {position_error:.6f} m, {math.degrees(angle_error):.4f} deg")
        return q

    def arm_spheres(self, side, q):
        """List (frame, world center, radius) in explicit YAML order, not Lula order."""
        joints = self._joints(side, q)
        poses = {}
        result = []
        for frame, center, radius in self._spheres[side]:
            if frame not in poses:
                poses[frame] = self.fk(side, joints, frame)
            position, rotation = poses[frame]
            result.append((frame, position + rotation @ center, radius))
        return result

    def bounded_step(self, side, q, actual_tcp, actual_R, target_grasp,
                     target_R, offset, dt, position_only=False):
        """Return one <=0.4 rad/s bounded differential IK step; no robot writes.

        This is a proportional feedback increment, not an obstacle avoidance
        controller. The caller must run collision, inter-arm, tracking and
        contact guards before applying qnew. There is no persistent integrator.
        """
        from scipy.optimize import lsq_linear
        from scipy.spatial.transform import Rotation

        joints = self._joints(side, q)
        # The live initial state may sit on a physical hard stop. Permit only
        # tiny numerical error at the *input*, but require the next command
        # to move inside LIMIT_MARGIN without breaking the velocity bound.
        if (np.any(joints < self.lower[side] - 1e-5)
                or np.any(joints > self.upper[side] + 1e-5)):
            raise RuntimeError(f"{side} input joints exceed hard limits")
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be positive and finite")
        measured_p = _array(actual_tcp, (3,), "actual_tcp")
        measured_r = _rotation(actual_R, "actual_R")
        desired_r = measured_r if target_R is None else _rotation(target_R, "target_R")
        desired_p = (_array(target_grasp, (3,), "target_grasp")
                     + desired_r @ (TCP_OFFSET - _array(offset, (3,), "offset")))
        jac = _array(self._kinematics[side].jacobian(joints, f"{side}_tcp"), (6, 7), "Jacobian")
        jac[:3] = self.base_rotation @ jac[:3]
        jac[3:] = 0.25 * self.base_rotation @ jac[3:]
        error = 3*dt*np.r_[desired_p-measured_p,
                           0.25*Rotation.from_matrix(desired_r @ measured_r.T).as_rotvec()]
        if position_only or target_R is None:
            jac, error = jac[:3], error[:3]
        lo = np.maximum(self.lower[side] + LIMIT_MARGIN - joints, -0.4*dt)
        hi = np.minimum(self.upper[side] - LIMIT_MARGIN - joints, 0.4*dt)
        if np.any(lo >= hi):
            raise RuntimeError(f"{side} has no bounded joint-step interval")
        solution = lsq_linear(np.vstack([jac, .005*np.eye(7)]),
                              np.r_[error, np.zeros(7)], bounds=(lo, hi),
                              tol=1e-9, max_iter=50)
        if not solution.success or not np.all(np.isfinite(solution.x)):
            raise RuntimeError(f"{side} differential IK did not converge")
        result = joints + solution.x
        self._check_limits(side, result)
        if np.max(np.abs(result-joints)) > .4*dt + 1e-10:
            raise RuntimeError(f"{side} differential IK exceeded velocity bound")
        return result
