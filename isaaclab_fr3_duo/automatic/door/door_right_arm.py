"""Operate the wide door lever with the right gripper and the spine held at 0.40 m."""
import math
from pathlib import Path

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation
from omni.isaac.dynamic_control import _dynamic_control
from pxr import UsdGeom

from ...view_stage import ROOT as ROBOT
from .geometry import BodyGeometry
from ..kinematics import DualArmKinematics, TCP_OFFSET


CONTACT_PHASES = ("close", "turn", "push", "hold")
HAND = ROBOT + "/right_Robotiq_2F_85/right_Robotiq_2F_85"
MODEL = Path(__file__).resolve().parents[1] / "robot_description"


def body_pose(dc, handle):
    pose = dc.get_rigid_body_pose(handle)
    return (np.array([pose.p.x, pose.p.y, pose.p.z]),
            Rotation.from_quat([pose.r.x, pose.r.y, pose.r.z, pose.r.w]))


class DoorRightArm:
    """One writer for right arm and gripper. Call once per physics step after parking."""

    def __init__(self, stage, dt, door_root, *, dc, use_soft_jaw_drive=True):
        self.dt = float(dt)
        self.dc = dc
        self.robot = self.dc.get_articulation(ROBOT + "/base_link")
        self.arm = [self.dc.find_articulation_dof(self.robot, f"right_fr3v2_joint{i}") for i in range(1, 8)]
        self.gripper = self.dc.find_articulation_dof(self.robot, "right_right_finger_joint")
        if use_soft_jaw_drive:
            jaw_drive = self.dc.get_dof_properties(self.gripper)
            jaw_drive.drive_mode = _dynamic_control.DRIVE_FORCE
            jaw_drive.stiffness = 55.
            jaw_drive.damping = 1.3
            jaw_drive.max_effort = 1.5
            self.dc.set_dof_properties(self.gripper, jaw_drive)
        self.spine = self.dc.find_articulation_dof(self.robot, "franka_spine_vertical_joint")
        self.base = self.dc.get_rigid_body(ROBOT + "/base_link")
        self.palm = self.dc.get_rigid_body(HAND + "/base_link")
        self.leaf = self.dc.get_rigid_body(door_root + "/E_leaf_2")
        self.handle = self.dc.get_rigid_body(door_root + "/E_handle_4")
        if not all([self.robot, self.gripper, self.spine, self.base, self.palm, self.leaf, self.handle, *self.arm]):
            raise RuntimeError("Door right-hand controller could not resolve all physical bodies and DOFs")
        self.gels = []
        for side in ("left", "right"):
            path = HAND + f"/gelsight_mini_gelpad_right_{side}finger"
            self.gels.append(BodyGeometry(stage, self.dc, path, path + "/mesh"))
        # The near-side bar extends +Y from the spindle in the authored closed pose.
        # Convert the center of its straight portion to the moving body's local frame.
        handle_path = door_root + "/E_handle_4"
        mesh = stage.GetPrimAtPath(handle_path + "/E_Component3_6/P_cb4c2acd9b5c2981")
        cache = UsdGeom.XformCache()
        mesh_world = np.asarray(cache.GetLocalToWorldTransform(mesh))
        points = np.asarray(UsdGeom.Mesh(mesh).GetPointsAttr().Get()) @ mesh_world[:3, :3] + mesh_world[3, :3]
        handle_world = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(handle_path))
        pivot = np.asarray(handle_world.ExtractTranslation())
        tip = points[points[:, 1] >= points[:, 1].max() - .014]
        bar = .5 * (tip.min(axis=0) + tip.max(axis=0))
        bar[1] = pivot[1] + .70 * (bar[1] - pivot[1])
        live_pivot, live_rotation = body_pose(self.dc, self.handle)
        self.bar_offset = live_rotation.inv().apply(bar - live_pivot)
        print(f'[DOOR RIGHT] handle pivot authored={pivot} live={live_pivot} grip point={bar}', flush=True)
        self.model = DualArmKinematics(MODEL, np.zeros(3), [1, 0, 0, 0])
        self.handle_contacts = lambda: [0., 0.]
        self.phase, self.failure = "height_z", None
        self.ready = self.released = False
        self.phase_time = 0.
        self.aim_r = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        self.stage_paths = {}
        self.segment_start = None
        self.peak_frozen_error = 0.
        self.turn_peak = self.door_peak = 0.
        self.command = self.joints()
        self.hand_force = self.max_hand_force = np.zeros(2)
        self.leaf_reference = body_pose(self.dc, self.leaf)[1]
        self.relative_reference = self.leaf_reference.inv() * body_pose(self.dc, self.handle)[1]
        self.turn = self.opening = self.grip_angle = self.bar_error = 0.
        self.grasped = False
        self.bilateral_time = 0.
        self.balance_m = 0.

    def joints(self):
        return np.array([self.dc.get_dof_state(d, _dynamic_control.STATE_POS).pos for d in self.arm])

    def _transition(self, phase):
        print(f"[DOOR RIGHT] {self.phase} -> {phase}; {self.report()}", flush=True)
        self.phase, self.phase_time = phase, 0.

    def _observe(self):
        pos, base_rotation = body_pose(self.dc, self.base)
        height = self.dc.get_dof_state(self.spine, _dynamic_control.STATE_POS).pos
        self.model.set_base(pos + base_rotation.apply([0, 0, height]), np.roll(base_rotation.as_quat(), 1))
        self.joint_values = self.joints()
        pads = np.array([gel.world_geometry()[0] for gel in self.gels])
        self.actual_grip = pads.mean(axis=0)
        pad_separation = pads[0] - pads[1]
        self.axis = pad_separation / np.linalg.norm(pad_separation)
        self.palm_position, self.palm_rotation = body_pose(self.dc, self.palm)
        self.offset = self.palm_rotation.inv().apply(self.actual_grip - self.palm_position)
        self.grip_angle = math.degrees(self.dc.get_dof_state(self.gripper, _dynamic_control.STATE_POS).pos)
        self.pivot, handle_r = body_pose(self.dc, self.handle)
        _, leaf_r = body_pose(self.dc, self.leaf)
        self.bar = self.pivot + handle_r.apply(self.bar_offset)
        self.bar_error = np.linalg.norm(self.bar - self.actual_grip)
        leaf_delta = leaf_r * self.leaf_reference.inv()
        self.opening = math.degrees(leaf_delta.as_rotvec()[2])
        relative = leaf_r.inv() * handle_r
        turn_world = self.leaf_reference.apply((relative * self.relative_reference.inv()).as_rotvec())
        self.turn = math.degrees(turn_world[0])
        self.hand_force = np.asarray(self.handle_contacts(), dtype=float)
        self.max_hand_force = np.maximum(self.max_hand_force, self.hand_force)
        self.door_peak = max(self.door_peak, self.opening)
        if self.phase in CONTACT_PHASES:
            self.turn_peak = max(self.turn_peak, abs(self.turn - self.turn_at_close))
            self.bilateral_time = self.bilateral_time + self.dt if self.hand_force.min() > .4 else 0.
            # Offset the midpoint along the measured pad axis, limited to 4 mm from nominal.
            force_difference = self.hand_force[0] - self.hand_force[1]
            balance_rate = np.clip(force_difference * .00003, -.003, .003)
            self.balance_m = np.clip(self.balance_m + self.dt * balance_rate, -.004, .004)
        if self.phase == "close" and self.bar_error < .025 and np.all(self.hand_force > 1.):
            self.grasped = True

    def _drive(self, target, gripper, speed=2.5):
        diff = np.asarray(target) - self.command
        self.command += diff * min(1., speed * self.dt / max(1e-9, np.abs(diff).max()))
        for handle, q in zip(self.arm, self.command):
            self.dc.set_dof_position_target(handle, float(q))
        self.dc.set_dof_position_target(self.gripper, float(gripper))

    def _guide(self, goal, orientation, grip):
        # Lula places its TCP 15 cm from the palm. Close the loop on the actual pad midpoint.
        tcp = self.palm_position + self.palm_rotation.apply(TCP_OFFSET)
        if self.phase == "height_z":
            # The authored pose starts near the elbow stop. Use measured joints and
            # a weak v10 bent-elbow reference to descend without switching IK branches.
            kinematics = self.model._kinematics["right"]
            jacobian = kinematics.jacobian(self.joint_values, "right_tcp").copy()
            jacobian[:3] = self.model.base_rotation @ jacobian[:3]
            jacobian[3:] = .23 * self.model.base_rotation @ jacobian[3:]
            position_error = goal - self.actual_grip
            rotation_error = (orientation * self.palm_rotation.inv()).as_rotvec()
            nominal = np.array([-.465, -.392, .092, -.818, .188, .743, -.14])
            weight = .105 if self.joint_values[3] > -.86 else .012
            desired = np.r_[8.0 * position_error, .23 * 5.5 * rotation_error,
                            weight * 1.5 * (nominal - self.joint_values)] * self.dt
            system = np.vstack([jacobian, weight * np.eye(7)])
            lower = np.maximum(self.model.lower["right"] + .001 - self.command, -.85 * self.dt)
            upper = np.minimum(self.model.upper["right"] - .001 - self.command, .85 * self.dt)
            bounds = (np.minimum(lower, -1e-10), np.maximum(upper, 1e-10))
            step = lsq_linear(system, desired, bounds=bounds).x
            self._drive(self.command + step, grip)
            return
        if self.phase in CONTACT_PHASES:
            goal = goal + self.balance_m * self.axis
        target = self.model.bounded_step("right", self.command, tcp, self.palm_rotation.as_matrix(),
                                         goal, orientation.as_matrix(), self.offset, min(.2, 3 * self.dt))
        # Bound integrated position error when the hand is in physical contact.
        target = np.clip(target, self.joint_values - .19, self.joint_values + .19)
        target = np.clip(target, self.model.lower["right"] + .001, self.model.upper["right"] - .001)
        self._drive(target, grip)

    def _follow_stage(self, endpoint, end_rotation, next_phase, speed, angular_speed=.48):
        """Track a line with a fixed start and the shortest rigid rotation about its center."""
        if self.segment_start is None:
            self.segment_start = self.actual_grip.copy()
            self.segment_rotation = self.palm_rotation
            self.segment_endpoint = np.asarray(endpoint).copy()
            self.segment_delta = (end_rotation * self.segment_rotation.inv()).as_rotvec()
            self.segment_start_q = self.joint_values.copy()
            self.previous_point = self.actual_grip.copy()
            self.stage_paths[self.phase] = dict(path_m=0., max_cross_track_m=0., max_attitude_error_deg=0.,
                                                start=self.segment_start.tolist(), end=self.segment_endpoint.tolist())
        delta = self.segment_endpoint - self.segment_start
        distance = np.linalg.norm(delta)
        duration = max(distance / speed, np.linalg.norm(self.segment_delta) / angular_speed, self.dt)
        u = min(1., self.phase_time / duration)
        if self.phase == "height_z":
            u = u * u * (3. - 2. * u)
        target = self.segment_start + u * delta
        desired_rotation = Rotation.from_rotvec(u * self.segment_delta) * self.segment_rotation
        self._guide(target, desired_rotation, 0.)
        metrics = self.stage_paths[self.phase]
        metrics['path_m'] += float(np.linalg.norm(self.actual_grip - self.previous_point))
        self.previous_point = self.actual_grip.copy()
        on_line = self.segment_start + delta * np.clip(
            np.dot(self.actual_grip - self.segment_start, delta) / max(distance**2, 1.e-15), 0., 1.)
        metrics['max_cross_track_m'] = max(metrics['max_cross_track_m'], float(np.linalg.norm(self.actual_grip - on_line)))
        attitude_error = math.degrees((self.palm_rotation * desired_rotation.inv()).magnitude())
        metrics['max_attitude_error_deg'] = max(metrics['max_attitude_error_deg'], attitude_error)
        remaining = np.linalg.norm(self.actual_grip - self.segment_endpoint)
        if u == 1. and remaining < .005 and attitude_error < 3.:
            metrics['goal_error_m'] = float(remaining)
            metrics['end_joint_change_deg'] = np.degrees(self.joint_values - self.segment_start_q).round(1).tolist()
            self.segment_start = None
            self._transition(next_phase)
        elif self.phase_time > duration + 6.:
            self.failure = f"right {self.phase} stalled: {remaining:.3f} m / {attitude_error:.1f} deg"

    def step(self, release=False):
        if self.failure:
            return
        if self.released:
            self._observe()
            self.peak_frozen_error = max(self.peak_frozen_error, float(np.max(np.abs(self.joint_values - self.frozen_q))))
            self._drive(self.frozen_q, 0.)
            return
        self.phase_time += self.dt
        self.dc.wake_up_articulation(self.robot)
        self._observe()
        closed = math.radians(8.)
        if self.phase == "height_z":
            if self.segment_start is None:
                self.command = np.clip(self.joint_values, self.model.lower["right"] + .002, self.model.upper["right"] - .002)
                self.start_r = self.palm_rotation
            self._follow_stage([self.actual_grip[0], self.actual_grip[1], self.bar[2]],
                               self.start_r, "orient_fingers", .065)
        elif self.phase == "orient_fingers":
            self._follow_stage(self.actual_grip, self.aim_r, "align_tangent_y", .07)
        elif self.phase == "align_tangent_y":
            self._follow_stage([self.actual_grip[0], self.bar[1], self.bar[2]],
                               self.aim_r, "insert_normal_x", .08)
        elif self.phase == "insert_normal_x":
            self._follow_stage(self.bar, self.aim_r, "close", .075)
            if self.phase == "close":
                self.close_goal = self.bar.copy()
                self.turn_at_close = self.turn
                self.turn_peak = 0.
        elif self.phase == "close":
            self._guide(self.close_goal, self.aim_r, min(closed, math.radians(self.phase_time * 8.)))
            if self.phase_time >= 1.15 and self.grasped and self.bilateral_time >= .05:
                self.turn_start_p = self.pivot.copy()
                self.turn_start_bar = self.actual_grip - self.balance_m * self.axis
                self._transition("turn")
            elif self.phase_time > 3.:
                self.failure = "no physical right-hand grasp on the bar"
        elif self.phase == "turn":
            twist = Rotation.from_rotvec([-min(.55, .4 * self.phase_time), 0., 0.])
            goal = self.pivot + twist.apply(self.turn_start_bar - self.turn_start_p)
            self._guide(goal, twist * self.aim_r, closed)
            pressed = self.turn_at_close - self.turn >= 13. and self.turn < -10.
            in_contact = self.hand_force.max() > 1. and self.bar_error < .012
            if pressed and in_contact and self.phase_time > .3:
                self._start_push()
            elif self.phase_time > 4.:
                self.failure = "right hand grasped the bar but could not turn the lever"
        elif self.phase == "push":
            # Follow the moving lever with up to 1 cm of lead along the leaf normal.
            leaf_rotation = body_pose(self.dc, self.leaf)[1]
            leaf_delta = leaf_rotation * self.leaf_at_push.inv()
            normal = leaf_delta.apply([1., 0., 0.])
            lead = min(.010, .017 * self.phase_time)
            goal = self.bar + normal * lead
            if self.turn > self.press_at_push:
                goal[2] -= np.clip((self.turn - self.press_at_push) * .0009, 0., .012)
            self._guide(goal, leaf_delta * self.push_r, closed)
            if self.opening >= 5. and self.opening >= self.push_start_opening + 1.:
                self.ready = True
                # Keep this arm reference through left-hand contact and the entire passage.
                self.frozen_q = self.command.copy()
                self._transition("hold")
            elif self.phase_time > 9.:
                self.failure = "right-hand forward push did not open a measurable door gap"
        elif self.phase == "hold":
            # Once the leaf is ajar, preserve the arm pose and unload the jaws.
            self._drive(self.frozen_q, 0.)
            if release:
                self._drive(self.frozen_q, 0.)
                self.released = True
                self._transition("open_and_hold_joints")

    def _start_push(self):
        self.push_r = self.palm_rotation
        self.leaf_at_push = body_pose(self.dc, self.leaf)[1]
        self.press_at_push = self.turn
        self.push_start_opening = self.opening
        self._transition("push")

    def report(self):
        def xyz(a):
            return np.round(a, 4).tolist()
        return dict(phase=self.phase, phase_seconds=round(self.phase_time, 2), handle_deg=round(self.turn,2),
                    handle_travel_deg=round(self.turn_peak,2), leaf_deg=round(self.opening,2),
                    max_leaf_deg=round(self.door_peak,2), grip_deg=round(self.grip_angle,2),
                    grasped=self.grasped, bar_error_m=round(float(self.bar_error),4),
                    gel_handle_force_n=xyz(self.hand_force), peak_gel_handle_force_n=xyz(self.max_hand_force),
                    gel_center=xyz(getattr(self, "actual_grip", [])), bar_center=xyz(getattr(self, "bar", [])),
                    stages=self.stage_paths, frozen_joints=xyz(getattr(self, "frozen_q", [])),
                    max_frozen_tracking_deg=round(math.degrees(self.peak_frozen_error), 3),
                    ready=self.ready, released=self.released, failure=self.failure)
