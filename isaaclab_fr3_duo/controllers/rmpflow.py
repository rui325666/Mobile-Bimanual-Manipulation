"""Measured-state RMPflow control of the two FR3 arms on one Isaac Lab articulation."""

from __future__ import annotations

import math
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

SIDES = ("left", "right")
TCP_OFFSET_M = 0.15  # Robotiq TCP along link8 +Z. The FR3 flange already includes link7 → link8.
EXTENSION = "isaacsim.robot_motion.motion_generation"


def _motion_generation():
    # A regular scene demo never needs the optional Lula extension.
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled(EXTENSION):
        manager.set_extension_enabled_immediate(EXTENSION, True)
    if not manager.is_extension_enabled(EXTENSION):
        raise RuntimeError(f"Enable {EXTENSION} and its Lula dependency in Isaac Sim 5.1.")
    from isaacsim.robot_motion.motion_generation import RmpFlow, load_supported_motion_policy_config

    paths = load_supported_motion_policy_config("FR3", "RMPflow")
    if not paths:
        raise RuntimeError("The Isaac Sim motion_generation extension has no FR3/RMPflow configuration.")
    return RmpFlow, paths


def _model_files(folder, paths, side, limits, home):
    """Adapt the installed FR3 kinematics to one side of the mobile robot, in a private temp dir."""
    source = ET.parse(paths["urdf_path"])
    arm = ET.Element("robot", name=f"{side}_fr3v2")
    links = [f"fr3_link{i}" for i in range(9)]
    for name in links:
        ET.SubElement(arm, "link", name=name)
    joints = [f"{side}_fr3v2_joint{i}" for i in range(1, 8)]
    for i in range(8):
        original = source.find(f"joint[@name='fr3_joint{i + 1}']")
        if original is None:
            raise ValueError(f"Missing fr3_joint{i + 1} in the installed FR3 model")
        # Copy only the kinematic chain. The USD already supplies the visual and physical meshes.
        joint = ET.SubElement(arm, "joint", type=original.attrib["type"], name=f"{side}_fr3v2_joint{i + 1}")
        for tag in ("parent", "child", "origin", "axis", "limit"):
            element = original.find(tag)
            if element is not None:
                joint.append(element)
        if i < 7:
            lower, upper = limits[i]
            joint.find("limit").attrib.update(lower=str(float(lower)), upper=str(float(upper)))

    tcp = f"{side}_tcp"
    ET.SubElement(arm, "link", name=tcp)
    tool = ET.SubElement(arm, "joint", name=tcp + "_joint", type="fixed")
    ET.SubElement(tool, "parent", link="fr3_link8")
    ET.SubElement(tool, "child", link=tcp)
    ET.SubElement(tool, "origin", xyz=f"0 0 {TCP_OFFSET_M}", rpy="0 0 0")
    urdf = folder / f"{side}.urdf"
    ET.ElementTree(arm).write(urdf, encoding="utf-8")

    description = yaml.safe_load(Path(paths["robot_description_path"]).read_text())
    description.update(cspace=joints, default_q=home.tolist(), cspace_to_urdf_rules=[])
    description["collision_spheres"] = [
        item for item in description["collision_spheres"] if set(item).issubset(links)
    ]
    # Stock hand and stock base collision frames do not describe this mobile platform.
    params = yaml.safe_load(Path(paths["rmpflow_config_path"]).read_text())
    params.update(body_cylinders=[], body_collision_controllers=[])
    desc_path, policy_path = folder / f"{side}_description.yaml", folder / f"{side}_policy.yaml"
    desc_path.write_text(yaml.safe_dump(description, sort_keys=False))
    policy_path.write_text(yaml.safe_dump(params, sort_keys=False))
    return dict(robot_description_path=str(desc_path), urdf_path=str(urdf),
                rmpflow_config_path=str(policy_path), end_effector_frame_name=tcp,
                maximum_substep_size=0.0034, ignore_robot_state_updates=False)


def _numpy(tensor):
    # Isaac Sim 5.1 integrates its input arrays in place. Never hand Lula a view onto the live state.
    values = tensor.detach().cpu().numpy().astype(np.float64, copy=True)
    if not np.isfinite(values).all():
        raise ValueError("Non-finite articulation state")
    return values


def tcp_poses(robot):
    """Read actual Robotiq TCPs from PhysX links without loading Kit's motion-generation extension."""
    ids = [robot.body_names.index(f"{side}_fr3v2_link8") for side in SIDES]
    links = _numpy(robot.data.body_link_pose_w[0, ids])
    orientation = Rotation.from_quat(links[:, [4, 5, 6, 3]])
    position = links[:, :3] + orientation.apply([0, 0, TCP_OFFSET_M])
    return np.column_stack([position, orientation.as_quat()])


def _follow_mount(target, start, current):
    """Carry a target defined at reset along with the measured mount (chassis and lift)."""
    delta = Rotation.from_quat(current[[4, 5, 6, 3]]) * Rotation.from_quat(start[[4, 5, 6, 3]]).inv()
    position = current[:3] + delta.apply(target[:3] - start[:3])
    return np.r_[position, (delta * Rotation.from_quat(target[3:])).as_quat()]


def _target(origin, command):
    """World-frame translation and rotation *from the initial TCP*, never accumulated per step."""
    offset = np.asarray(command.get("delta_m", [0, 0, 0]), dtype=float)
    rotvec = np.asarray(command.get("rotvec", [0, 0, 0]), dtype=float)
    if offset.shape != (3,) or rotvec.shape != (3,) or not np.isfinite([offset, rotvec]).all():
        raise ValueError("delta_m and rotvec must be finite three-vectors")
    rotation = Rotation.from_rotvec(rotvec) * Rotation.from_quat(origin[3:])
    return np.r_[origin[:3] + offset, rotation.as_quat()]


class DualArmRmpFlow:
    """One native RmpFlow instance per arm. Targets are world [x,y,z,qx,qy,qz,qw], left then right."""

    def __init__(self, robot, dt):
        if robot.num_instances != 1 or not (math.isfinite(dt) and dt > 0):
            raise ValueError("DualArmRmpFlow requires one robot and a positive physics time step")
        self.robot, self.dt = robot, float(dt)
        factory, paths = _motion_generation()
        self.policies, self.indices, self.bases, self.limits = [], [], [], []
        self.origin = np.empty((2, 7))
        self.steps = self.hold_steps = 0
        self._hold_q = None
        self.max_travel = np.zeros(2)
        self.max_request = np.zeros(2)
        self.limit_hits = 0
        with TemporaryDirectory(prefix="fr3_duo_lula_") as folder:
            for i, side in enumerate(SIDES):
                names = [f"{side}_fr3v2_joint{j}" for j in range(1, 8)]
                ids = [robot.joint_names.index(name) for name in names]
                self.indices.append(ids)
                self.bases.append(robot.body_names.index(f"{side}_fr3v2_link0"))
                limits = _numpy(robot.data.joint_pos_limits[0, ids])
                self.limits.append(limits)
                q = _numpy(robot.data.joint_pos[0, ids])
                home = np.clip(q, *limits.T)
                policy = factory(**_model_files(Path(folder), paths, side, limits, home))
                if list(policy.get_active_joints()) != names:
                    raise RuntimeError(f"Unexpected Lula joint order for {side}")
                policy.set_cspace_target(home)
                self.policies.append(policy)
                self.origin[i] = self._tcp(i, q)
        self.initial_mounts = _numpy(robot.data.body_link_pose_w[0, self.bases])
        self.targets = self.origin.copy()
        self.arm_ids = self.indices[0] + self.indices[1]

    def _tcp(self, i, q):
        # The measured shoulder includes chassis rotation, mounting angle and live lift height.
        base = _numpy(self.robot.data.body_link_pose_w[0, self.bases[i]])
        policy = self.policies[i]
        policy.set_robot_base_pose(base[:3], base[3:])  # Isaac Lab and Lula both use wxyz here.
        position, rotation = policy.get_end_effector_pose(q)
        return np.r_[np.asarray(position).reshape(3), Rotation.from_matrix(rotation).as_quat()]

    def compensate_gravity(self):
        """Support the two loaded arms while leaving the chassis, fingers and task objects under gravity."""
        gravity = self.robot.root_physx_view.get_gravity_compensation_forces()
        # This floating-base articulation prepends the 6D chassis wrench to the 36 joint torques.
        if gravity.shape != (1, self.robot.num_joints + 6):
            raise RuntimeError(f"Unexpected floating-base gravity vector: {gravity.shape}")
        tau = gravity[:, -self.robot.num_joints:][:, self.arm_ids]
        if not tau.isfinite().all():
            raise RuntimeError("Invalid gravity feed-forward")
        self.robot.set_joint_effort_target(tau, joint_ids=self.arm_ids)

    def hold(self):
        """Latch the actual joint pose once on a stop packet or timeout and cancel velocity feed-forward."""
        self.compensate_gravity()
        if self._hold_q is None:
            self._hold_q = self.robot.data.joint_pos[:, self.arm_ids].clone()
            self.targets = tcp_poses(self.robot)
        self.robot.set_joint_position_target(self._hold_q, joint_ids=self.arm_ids)
        self.robot.set_joint_velocity_target(self._hold_q.new_zeros(self._hold_q.shape), joint_ids=self.arm_ids)
        self.hold_steps += 1

    def step(self, step_index, command=None):
        """Fill targets for one physics tick. An explicit empty command holds the initial TCPs."""
        follow_mount = command is not None
        if command is None:
            # A four-second up-and-back motion. No synthetic trajectory is mixed into VR commands.
            rise = 0.015 * (1 - math.cos(2 * math.pi * step_index * self.dt / 4.0))
            command = {side: {"delta_m": [0, 0, rise]} for side in SIDES}
        targets = np.stack([_target(self.origin[i], command.get(side, {})) for i, side in enumerate(SIDES)])
        if follow_mount:
            mounts = _numpy(self.robot.data.body_link_pose_w[0, self.bases])
            for i in range(2):
                targets[i] = _follow_mount(targets[i], self.initial_mounts[i], mounts[i])
        positions, velocities = [], []
        for i, policy in enumerate(self.policies):
            q = _numpy(self.robot.data.joint_pos[0, self.indices[i]])
            dq = _numpy(self.robot.data.joint_vel[0, self.indices[i]])
            measured = self._tcp(i, q)
            self.max_travel[i] = max(self.max_travel[i], np.linalg.norm(measured[:3] - self.origin[i, :3]))
            self.max_request[i] = max(self.max_request[i], np.linalg.norm(targets[i, :3] - self.origin[i, :3]))
            policy.set_end_effector_target(targets[i, :3], targets[i, [6, 3, 4, 5]])
            policy.update_world()
            q_next, dq_next = policy.compute_joint_targets(q, dq, np.empty(0), np.empty(0), self.dt)
            if np.shape(q_next) != (7,) or np.shape(dq_next) != (7,) or not np.isfinite([q_next, dq_next]).all():
                raise RuntimeError(f"Invalid {SIDES[i]} RMPflow result at physics step {step_index}")
            bounded = np.clip(q_next, *self.limits[i].T)
            self.limit_hits += int(np.count_nonzero(bounded != q_next))
            positions.extend(bounded)
            velocities.extend(np.where(bounded != q_next, 0.0, dq_next))

        # Commit a complete pair only when both solvers succeeded. Leave the grippers and wheels alone.
        self.compensate_gravity()
        ref = self.robot.data.joint_pos
        self.robot.set_joint_position_target(ref.new_tensor([positions]), joint_ids=self.arm_ids)
        self.robot.set_joint_velocity_target(ref.new_tensor([velocities]), joint_ids=self.arm_ids)
        self._hold_q = None
        self.targets = targets
        self.steps += 1

    def summary(self):
        return {
            "solver": "isaacsim.robot_motion.motion_generation.RmpFlow",
            "arms": list(SIDES),
            "steps": self.steps,
            "hold_steps": self.hold_steps,
            "solves": len(self.policies) * self.steps,
            "tcp_frame": "world xyz xyzw",
            "start_tcp": self.origin.tolist(),
            "target_tcp": self.targets.tolist(),
            "peak_target_displacement_m": self.max_request.tolist(),
            "peak_fk_displacement_m": self.max_travel.tolist(),
            "clamped_joint_targets": self.limit_hits,
        }
