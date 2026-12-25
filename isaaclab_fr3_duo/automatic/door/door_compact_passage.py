"""Left handoff and late retraction from the original compact wide-door sequence."""
import math

import numpy as np
from scipy.optimize import lsq_linear

from .door_passage import DoorPassage, _pose


class CompactDoorPassage(DoorPassage):
    """Keep supporting the swinging leaf until the rear has cleared the jamb."""

    def __init__(self, stage, dc, art, robot_root, door_root, dt=1/60, *, reference_tuck=False,
                 short_return_050=False, short_return_060=False):
        super().__init__(stage, dc, art, robot_root, door_root, dt)
        self.reference_tuck = reference_tuck
        self.align_before_contact = short_return_050 or short_return_060
        # Keep the pad contact trajectory relative to the raised shoulder. The
        # leaf has room above the lever; a lower reach can lead with the D405 mount.
        self.support_start_z = 1.08 if short_return_050 else .98
        if short_return_060:
            self.support_start_z = 1.18
        if not reference_tuck:
            self.tuck = np.array([-.205, 1.717, -2.246, -1.604, -.098, .445, 0.])
        self.retraction = None

    def _track(self, point, normal):
        if self.align_before_contact and not self.precontact_aligned:
            return super()._track(point, normal)
        # The calibrated fingertip TCP on the physically moving gripper, and
        # each revolute joint's live child transform, give the world Jacobian.
        p, hand = _pose(self.dc, self.wrist)
        tcp = p + hand[:, 2]*.15
        self.target_xyz, self.actual_xyz = point.copy(), tcp.copy()
        J = np.empty((6, 7))
        for i, link in enumerate(self.child):
            p, r = _pose(self.dc, link)
            axis = r @ self.axes[i]
            J[:3, i] = np.cross(axis, tcp - (p + r @ self.pivots[i]))
            J[3:, i] = .12 * (axis - hand[:,2] * np.dot(axis, hand[:,2]))
        measured = self._q()
        previous = measured if self.joint_target is None else self.joint_target
        previous = np.clip(previous, measured - .09, measured + .09)
        previous = np.clip(previous, self.lower, self.upper)
        lo = np.minimum(np.maximum(self.lower - previous, -.9*self.dt), -1e-10)
        hi = np.maximum(np.minimum(self.upper - previous, .9*self.dt), 1e-10)
        error = point - tcp
        # Modest normal preload comes from a small geometric offset, which
        # keeps the force controller well behaved after the leaf moves.
        v = error * min(3.5, .34/max(1e-8, np.linalg.norm(error)))
        step = lsq_linear(np.vstack((J, .035*np.eye(7))), np.r_[v*self.dt, .12*1.7*self.dt*np.cross(hand[:,2],normal), np.zeros(7)],
                          bounds=(lo, hi), max_iter=40).x
        self._set_q(previous + step)

    def step(self):
        if self.reference_tuck and self.phase in ('clear_and_tuck', 'settle', 'passed'):
            # Use the 42.8-second demonstration's smooth fold and braking
            # only after the compact passage has finished supporting the leaf.
            return super().step()
        if self.done or self.failure:
            self.drive(0., 0., 0.)
            return
        if not callable(self.left_contact) or not callable(self.far_clearance):
            raise RuntimeError('Bind measured left_contact() and far_clearance() before passage')
        self.time += self.dt
        self.phase_time += self.dt
        self.force = float(self.left_contact())
        self.tip_force = float(self.left_tip_contact()) if callable(self.left_tip_contact) else self.force
        self.front_clearance = self.dc.get_rigid_body_pose(self.shoulder).p.x - self.far_face
        self.peak_force = max(self.peak_force, self.force)
        self.force_time = self.force_time + self.dt if self.force > .05 else 0.
        self.no_force_time = self.no_force_time + self.dt if self.force <= .05 else 0.
        hinge, tangent, normal = self._leaf()
        base, _ = _pose(self.dc, self.base)
        self.clearance = float(self.far_clearance())
        if self.release_right:
            self.max_after_handoff = max(self.max_after_handoff, self.angle)
        if self.phase in ('left_reach', 'left_push'):
            self.dc.set_dof_position_target(self.grip, .24)
            # Keep the left hand within reach as the door turns; let it slide
            # outward on the leaf once the base has approached the threshold.
            radius = float(np.clip(.74 + .72*max(0., base[0]-.38), .74, 1.14))
            target = hinge + tangent * radius + normal * self.normal_offset
            # Lift the contact point as it slides outward, keeping the fingers
            # above the projecting lever on each waist-height trajectory.
            rise = float(np.clip((self.angle - 38.) / 41., 0., 1.))
            target[2] = self.support_start_z + .19*rise
            if self.phase == 'left_reach':
                if self.align_before_contact and not self.precontact_aligned:
                    self._align_before_contact(target, tangent, normal, max_contact_z=self.support_start_z+.18)
                    return
                if self.phase_time > .6 and self.actual_xyz is not None:
                    distance = abs((self.actual_xyz-hinge) @ normal)
                    if distance < .15:
                        self.normal_offset = -.050
                self._track(target, normal)
                # Before release only creep to reach the door when the hand
                # remains out of reach. A real contact pulse confirms pickup.
                needs_approach = self.phase_time > 1.8 and np.linalg.norm(target-self.actual_xyz) > .065
                self._forward(.072 if needs_approach and base[0] < .47 else 0.)
                if self.force_time >= .065:
                    self.release_right = True
                    self.handoff_angle, self.handoff_force = self.angle, self.force
                    self._phase('left_push')
                elif self.phase_time > 24.:
                    self._fail('left hand did not establish physical contact with door leaf')
            else:
                # Incremental lead along the actual leaf normal drives opening
                # even when stationary. Rolling progress is capped by how much
                # of the corridor the free edge has cleared.
                if self.angle < 91.:
                    normal_speed = np.clip((31. - self.force)*.0015, -.13, .05)
                    self.normal_offset = float(np.clip(self.normal_offset + self.dt*normal_speed, -.11, .005))
                self._track(target, normal)
                advance_limit = hinge[0] - .47 + 1.20*max(0., math.sin(math.radians(self.angle)))
                speed = .13 if self.angle < 64. else (.37 if base[0] < .88 else .68)
                if self.angle < 66. and base[0] > advance_limit:
                    speed = 0.
                if self.no_force_time > .8 and self.angle < 65.:
                    speed = min(speed, .055)
                self.push_samples += 1
                self.tip_samples += int(self.tip_force > .05)
                self._forward(speed)
                if self.angle > 65. and self.clearance > .44:
                    self.retraction = dict(door_deg=self.angle, full_body_clearance_m=self.clearance,
                                           shoulder_clearance_m=self.front_clearance,
                                           base_x_m=float(base[0]), seconds_from_handoff=self.phase_time)
                    if self.reference_tuck:
                        self._prepare_smooth_tuck()
                    self._phase('clear_and_tuck')
                elif self.phase_time > 40.:
                    self._fail('left push did not clear the doorway before timeout')
        elif self.phase == 'clear_and_tuck':
            q = self._q()
            previous = np.clip(self.joint_target, q - .16, q + .16)
            self._set_q(previous + np.clip(self.tuck - previous, -1.7*self.dt, 1.7*self.dt))
            # Keep moving until the rear also clears the swept leaf tip.
            if self.clearance < 1.32:
                self._forward(.68)
            else:
                self.drive(0., 0., 0.)
                self._phase('settle')
            if self.phase_time > 20.:
                self._fail('robot did not clear the return sweep of the leaf')
        elif self.phase == 'settle':
            self.drive(0., 0., 0.)
            v = self.dc.get_rigid_body_linear_velocity(self.base)
            if self.clearance > .05 and math.hypot(v.x, v.y) < .018 and self.phase_time > .35:
                self.done = True
                self._phase('passed')
            elif self.phase_time > 4.:
                self._fail('base did not settle beyond the jamb')

    def telemetry(self):
        p, base_rotation = _pose(self.dc, self.base)
        wrist, rotation = _pose(self.dc, self.wrist)
        measured_tcp = wrist + rotation[:, 2]*.15
        report = dict(phase=self.phase, failure=self.failure, done=self.done,
                    release_right=self.release_right, door_angle_deg=self.angle,
                    max_door_angle_deg=self.peak_angle, left_leaf_force_n=self.force,
                    max_left_leaf_force_n=self.peak_force, handoff_angle_deg=self.handoff_angle,
                    handoff_force_n=self.handoff_force, max_post_handoff_angle_deg=self.max_after_handoff,
                    retraction=self.retraction, left_tip_leaf_N=self.tip_force,
                    left_tip_contact_fraction=self.tip_samples / max(1, self.push_samples),
                    far_clearance_m=self.clearance, base_xyz=p.tolist(), base_cmd_vel=self.cmd_vel,
                    left_target=None if self.target_xyz is None else self.target_xyz.tolist(),
                    left_tcp=measured_tcp.tolist())
        if self.reference_tuck:
            _, camera_rotation = _pose(self.dc, self.wrist_camera)
            report.update(
                hold_joint_targets_rad=self.tuck.tolist() if self.hold_steps else None,
                settled_joint_max_error_rad=self.tuck_error,
                hold_steps=self.hold_steps, held_targets_changed=self.held_targets_changed,
                smooth_tuck_seconds=self.retract_time,
                left_wrist_optical_axis_in_base=(base_rotation.T @ camera_rotation @ self.camera_axis).tolist(),
            )
        return report
