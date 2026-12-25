"""Contact-driven left-hand push and physically steered passage through the wide door.

The right hand remains under its own controller. The task owner binds
left_contact() to the measured left-hand/leaf force, left_tip_contact() to
the distal finger assemblies' force, and far_clearance() to the minimum
live robot-shape x minus the wall's far face before starting step().
The two powered wheel modules follow the kinematics in the robot's authored
Steer_joint_Controller. No component sets a rigid body's pose.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from .door_base_drive import MODULE_XY, wheel_target


def _pose(dc, body):
    pose = dc.get_rigid_body_pose(body)
    pos = np.array((pose.p.x, pose.p.y, pose.p.z))
    rot = Rotation.from_quat((pose.r.x, pose.r.y, pose.r.z, pose.r.w)).as_matrix()
    return pos, rot


class DoorPassage:
    def __init__(self, stage, dc, art, robot_root, door_root, dt=1/60):
        from omni.isaac.dynamic_control import _dynamic_control
        from pxr import Gf, Usd, UsdGeom, UsdPhysics

        self.dc, self.dt = dc, float(dt)
        self.pos_flag = _dynamic_control.STATE_POS
        self.phase, self.failure = 'left_reach', None
        self.release_right, self.done = False, False
        self.left_tip_contact = None
        self.left_contact = None
        self.far_clearance = None
        self.time = self.phase_time = self.force_time = self.no_force_time = 0.
        self.peak_force = self.peak_angle = self.force = 0.
        self.handoff_angle = self.handoff_force = self.clearance = None
        self.max_after_handoff = 0.
        # One calibrated seven-joint posture faces the wrist camera forward
        # with a slight pitch toward the route and keeps the elbow inside the jamb.
        self.tuck = np.array([-1.855, 1.728, 2.412, -2.742, 2.249, 3.766, .920])
        self.retract_q = None
        self.retract_time = None
        self.crossing = None
        self.front_clearance = self.tip_force = self.tip_age = 0.
        self.max_tip_gap_before_crossing = 0.
        self.tip_samples = self.push_samples = 0
        self.hold_steps = 0
        self.held_targets_changed = 0
        self.tuck_error = None
        self.cmd_vel = [0., 0., 0.]
        self.target_xyz = self.actual_xyz = None
        self.previous_push_goal = self.previous_push_base = None
        self.normal_offset = -.025
        self.precontact_aligned = False
        self.axis_alignment = None
        self.angle = 0.
        self.robot_root = robot_root
        self.joint_target = None

        def dof(name):
            v = dc.find_articulation_dof(art, name)
            if not v:
                raise RuntimeError(f'Missing door controller joint {name}')
            return v

        def body(path):
            v = dc.get_rigid_body(path)
            if not v:
                raise RuntimeError(f'Missing door controller body {path}')
            return v

        self.steer = [dof(f'tmrv0_2_joint_{i}') for i in (0, 2)]
        self.roll = [dof(f'tmrv0_2_joint_{i}') for i in (1, 3)]
        self.base = body(robot_root + '/base_link')
        self.leaf = body(door_root + '/E_leaf_2')
        self.shoulder = body(robot_root + '/left_fr3v2_link0')
        # Read the far face of the authored, world-fixed frame, in meters.
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'proxy', 'render'])
        frame = stage.GetPrimAtPath(door_root + '/E_bodyM1_1')
        self.far_face = float(bounds.ComputeWorldBound(frame).ComputeAlignedRange().GetMax()[0])
        self.hand = robot_root + '/left_Robotiq_2F_85/left__Robotiq_2F_85'
        self.wrist = body(self.hand + '/base_link')
        cam_root = robot_root + '/left_d405_camera_with_mount/d405_camera_link'
        self.wrist_camera = body(cam_root)
        optical = stage.GetPrimAtPath(cam_root + '/left_Camera')
        cache = UsdGeom.XformCache()
        local = cache.GetLocalToWorldTransform(optical) * cache.GetLocalToWorldTransform(optical.GetParent()).GetInverse()
        self.camera_axis = np.asarray(local.TransformDir(Gf.Vec3d(0., 0., -1.)))
        self.camera_axis /= np.linalg.norm(self.camera_axis)
        self.grip = dof('left_right_finger_joint')
        self.arm, self.child, self.pivots, self.axes = [], [], [], []
        self.lower, self.upper = [], []
        for i in range(1, 8):
            name = f'left_fr3v2_joint{i}'
            joint = UsdPhysics.RevoluteJoint.Get(stage, robot_root + '/joints/' + name)
            child = str(joint.GetBody1Rel().GetTargets()[0])
            axis = np.eye(3)['XYZ'.index(joint.GetAxisAttr().Get())]
            q = joint.GetLocalRot1Attr().Get()
            rot = Rotation.from_quat([*q.GetImaginary(), q.GetReal()])
            self.arm.append(dof(name))
            self.child.append(body(child))
            self.pivots.append(np.asarray(joint.GetLocalPos1Attr().Get(), dtype=float))
            self.axes.append(rot.apply(axis))
            self.lower.append(math.radians(joint.GetLowerLimitAttr().Get()) + .002)
            self.upper.append(math.radians(joint.GetUpperLimitAttr().Get()) - .002)
        self.lower, self.upper = np.array(self.lower), np.array(self.upper)

    def drive(self, vx, vy, wz):
        """Body-frame planar velocity in m/s and rad/s, exclusive wheel output."""
        self.cmd_vel = [float(vx), float(vy), float(wz)]
        for handle, roller, (x, y) in zip(self.steer, self.roll, MODULE_XY):
            current = self.dc.get_dof_state(handle, self.pos_flag).pos
            target, rate, _ = wheel_target(current, vx - wz*y, vy + wz*x)
            self.dc.set_dof_position_target(handle, target)
            self.dc.set_dof_velocity_target(roller, rate)

    def _forward(self, speed):
        p, r = _pose(self.dc, self.base)
        yaw = math.atan2(r[1, 0], r[0, 0])
        lane = -0.65 if p[0] < .96 else -.83
        world = [speed, np.clip((lane-p[1])*1.2, -.15, .15), 0.]
        body = r.T @ world
        self.drive(body[0], body[1], float(np.clip(-1.2*yaw, -.22, .22)))

    def _q(self):
        return np.array([self.dc.get_dof_state(j, self.pos_flag).pos for j in self.arm])

    def _set_q(self, q):
        target = np.clip(q, self.lower, self.upper)
        if self.hold_steps and not np.array_equal(target, self.joint_target):
            self.held_targets_changed += 1
        self.joint_target = target
        for joint, target in zip(self.arm, self.joint_target):
            self.dc.set_dof_position_target(joint, float(target))

    def _track(self, point, normal):
        # The calibrated fingertip TCP on the physically moving gripper, and
        # each revolute joint's live child transform, give the world Jacobian.
        p, hand = _pose(self.dc, self.wrist)
        tcp = p + hand[:, 2]*.15
        self.axis_alignment = float(hand[:, 2] @ normal)
        self.target_xyz, self.actual_xyz = point.copy(), tcp.copy()
        J = np.empty((6, 7))
        for i, link in enumerate(self.child):
            p, r = _pose(self.dc, link)
            axis = r @ self.axes[i]
            J[:3, i] = np.cross(axis, tcp - (p + r @ self.pivots[i]))
            J[3:, i] = .24 * (axis - hand[:,2] * np.dot(axis, hand[:,2]))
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
        if self.phase == 'left_push':
            base_pos, _ = _pose(self.dc, self.base)
            if self.previous_push_goal is not None:
                relative_step = (point-self.previous_push_goal) - (base_pos-self.previous_push_base)
                feedforward = relative_step * min(1./self.dt, .25/max(1e-8, np.linalg.norm(relative_step)))
                v += .65*feedforward
            self.previous_push_goal, self.previous_push_base = point.copy(), base_pos
        step = lsq_linear(np.vstack((J, .035*np.eye(7))), np.r_[v*self.dt, .24*2.6*self.dt*np.cross(hand[:,2],normal), np.zeros(7)],
                          bounds=(lo, hi), max_iter=40).x
        self._set_q(previous + step)

    def _leaf(self):
        hinge, rot = _pose(self.dc, self.leaf)
        tangent = rot[:, 0].copy()
        tangent[2] = 0
        tangent /= np.linalg.norm(tangent)
        normal = np.array([-tangent[1], tangent[0], 0.])
        self.angle = math.degrees(math.atan2(tangent[0], -tangent[1]))
        self.peak_angle = max(self.peak_angle, self.angle)
        if self.angle > 91:
            cap = math.radians(91.)
            tangent = np.array([math.sin(cap), -math.cos(cap), 0.])
            normal = np.array([-tangent[1], tangent[0], 0.])
        return hinge, tangent, normal

    def _phase(self, name):
        self.phase, self.phase_time = name, 0.

    def _prepare_smooth_tuck(self):
        # Start at the measured release pose. The quintic blend peaks at
        # 1.875 times its average speed, giving a 1.95 rad/s joint-speed cap.
        self.target_xyz = None
        self.retract_q = self._q()
        self.retract_time = max(1.1, 1.875*np.max(np.abs(self.tuck-self.retract_q))/1.95)

    def _align_before_contact(self, target, tangent, normal, max_contact_z=1.16):
        # Stop short of the leaf until the fingers lead the wrist-camera mount.
        target = target - normal * .20
        self._track(target, normal)
        self._forward(0.)
        tangent_error = abs((self.actual_xyz-target) @ tangent)
        aligned = tangent_error < .075 and abs(self.actual_xyz[2]-target[2]) < .055
        if self.axis_alignment > .85 and (aligned or (self.force_time >= .065 and self.actual_xyz[2] < max_contact_z)):
            self.precontact_aligned = True
        elif self.phase_time > 12.:
            self._fail('left arm did not reach its pre-contact pose')

    def _fail(self, reason):
        self.failure = reason
        self.drive(0., 0., 0.)

    def step(self):
        if self.done or self.failure:
            self.drive(0., 0., 0.)
            return
        if not callable(self.left_contact) or not callable(self.far_clearance):
            raise RuntimeError('Bind measured left_contact() and far_clearance() before passage')
        self.time += self.dt
        self.phase_time += self.dt
        self.force = float(self.left_contact())
        self.tip_force = float(self.left_tip_contact()) if callable(self.left_tip_contact) else self.force
        self.tip_age = 0. if self.tip_force > .05 else self.tip_age + self.dt
        self.front_clearance = self.dc.get_rigid_body_pose(self.shoulder).p.x - self.far_face
        self.peak_force = max(self.peak_force, self.force)
        self.force_time = self.force_time + self.dt if self.tip_force > .05 else 0.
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
            # Stage the handoff in the head camera at 0.98 m. Lift the
            # contact point as it slides outward to clear the projecting lever.
            rise = float(np.clip((self.angle - 38.) / 41., 0., 1.))
            target[2] = .98 + .19*rise
            if self.phase == 'left_reach':
                if not self.precontact_aligned:
                    self._align_before_contact(target, tangent, normal)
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
                speed = .21 if self.angle < 50. else (.47 if base[0] < .88 else .68)
                if self.angle < 66. and base[0] > advance_limit:
                    speed = 0.
                if self.no_force_time > .8 and self.angle < 65.:
                    speed = min(speed, .055)
                # Allow the right jaws to open and unload before rolling.
                if self.phase_time < .65:
                    speed = 0.
                self.push_samples += 1
                self.tip_samples += int(self.tip_force > .05)
                self.max_tip_gap_before_crossing = max(self.max_tip_gap_before_crossing, self.tip_age)
                self._forward(speed)
                # A freely swinging leaf can outrun the fingers before the
                # shoulder crosses. Release at the actual threshold and keep
                # travelling rather than chasing the already-open door.
                if self.front_clearance >= 0. and self.angle > 67.:
                    self.crossing = dict(
                        shoulder_body=self.robot_root + '/left_fr3v2_link0',
                        shoulder_x_m=float(self.far_face + self.front_clearance),
                        frame_far_x_m=self.far_face, base_x_m=float(base[0]),
                        door_deg=self.angle, left_tip_N=self.tip_force, since_tip_contact_s=self.tip_age,
                        seconds_from_handoff=self.phase_time,
                    )
                    self._prepare_smooth_tuck()
                    self._phase('clear_and_tuck')
                elif self.phase_time > 40.:
                    self._fail('left push did not clear the doorway before timeout')
        elif self.phase == 'clear_and_tuck':
            # One smooth joint-space interpolation followed by an exact
            # constant target for the rest of the episode.
            u = min(1., self.phase_time/self.retract_time)
            blend = u*u*u*(10. - 15.*u + 6.*u*u)
            self._set_q(self.retract_q + blend*(self.tuck-self.retract_q) if u < 1. else self.tuck)
            if u >= 1.:
                self.hold_steps += 1
            self.tuck_error = float(np.max(np.abs(self._q()-self.tuck)))
            if self.clearance < 1.32:
                # Leave a 2 cm position margin and approach it exponentially.
                # The last forward command is only 0.025 m/s at full clearance.
                self._forward(min(.86, 1.25*(1.34-self.clearance)))
            else:
                self.drive(0., 0., 0.)
                if u >= 1.:
                    self._phase('settle')
            if self.phase_time > 20.:
                self._fail('robot did not clear the return sweep of the leaf')
        elif self.phase == 'settle':
            self.drive(0., 0., 0.)
            self._set_q(self.tuck)
            self.hold_steps += 1
            self.tuck_error = float(np.max(np.abs(self._q()-self.tuck)))
            v = self.dc.get_rigid_body_linear_velocity(self.base)
            if self.clearance > .05 and math.hypot(v.x, v.y) < .018 and self.phase_time > .35 and self.tuck_error < .06:
                self.done = True
                self._phase('passed')
            elif self.phase_time > 4.:
                self._fail('base did not settle beyond the jamb')

    def telemetry(self):
        p, base_rotation = _pose(self.dc, self.base)
        wrist_p, wrist_rotation = _pose(self.dc, self.wrist)
        measured_tcp = wrist_p + wrist_rotation[:, 2]*.15
        _, camera_rotation = _pose(self.dc, self.wrist_camera)
        axis = base_rotation.T @ camera_rotation @ self.camera_axis
        return dict(phase=self.phase, failure=self.failure, done=self.done,
                    release_right=self.release_right, door_angle_deg=self.angle,
                    max_door_angle_deg=self.peak_angle, left_leaf_force_n=self.force,
                    max_left_leaf_force_n=self.peak_force, handoff_angle_deg=self.handoff_angle,
                    handoff_force_n=self.handoff_force, max_post_handoff_angle_deg=self.max_after_handoff,
                    left_finger_axis_dot_door_normal=self.axis_alignment, crossing=self.crossing, shoulder_clearance_m=self.front_clearance,
                    left_tip_leaf_N=self.tip_force,
                    left_tip_contact_fraction=self.tip_samples / max(1, self.push_samples),
                    longest_tip_gap_before_retract_s=self.max_tip_gap_before_crossing,
                    hold_joint_targets_rad=self.tuck.tolist() if self.hold_steps else None,
                    settled_joint_max_error_rad=self.tuck_error,
                    hold_steps=self.hold_steps, held_targets_changed=self.held_targets_changed,
                    left_wrist_optical_axis_in_base=axis.tolist(),
                    far_clearance_m=self.clearance, base_xyz=p.tolist(), base_cmd_vel=self.cmd_vel,
                    left_target=None if self.target_xyz is None else self.target_xyz.tolist(),
                    left_q_target_rad=None if self.joint_target is None else self.joint_target.tolist(),
                    left_tcp=measured_tcp.tolist())
