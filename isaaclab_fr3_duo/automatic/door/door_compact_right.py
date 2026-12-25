"""Operate the demonstrated fast right-hand sequence, then fold beside the waist."""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

from .door_right_arm import DoorRightArm, ROBOT, body_pose
from ..kinematics import TCP_OFFSET


class DoorCompactRightArm(DoorRightArm):
    """Preserve the 0.40 m-waist opening sequence and release on left-hand contact."""

    def __init__(self, stage, dt, door_root, *, dc, bilateral_grasp=False, front_waist_return=False,
                 short_return_050=False, short_return_060=False):
        super().__init__(stage, dt, door_root, dc=dc, use_soft_jaw_drive=bilateral_grasp)
        self.bilateral_grasp = bilateral_grasp
        self.front_waist_return = front_waist_return
        self.short_return = short_return_050 or short_return_060
        self.short_return_060 = short_return_060
        self.phase = "reach_pregrasp"
        self.pregrasp_joints = np.array([-.489, .202, -.402, -2.241, 2.401, 1.836, -1.963])
        if short_return_050:
            # Seed-local FK/IK reproduces the 0.40 m pregrasp pose at a 0.50 m waist.
            self.pregrasp_joints = np.array([-.60784, .46507, -.42275, -2.07045, 2.37622, 1.67112, -1.91234])
        if self.short_return:
            self.short_park_rotation = Rotation.from_quat([.547591, -.345752, .420274, -.635586])
        if short_return_060:
            self.pregrasp_joints = np.array([-.75217, .82205, -.41161, -1.64993, 2.39715, 1.63208, -1.78493])
            self.approach_path = None
        # The offline high-waist solution used demonstration frame 0 as its IK seed.
        self.aim_r = (Rotation.from_euler("z", 12, degrees=True)
                      * Rotation.from_euler("y", -12, degrees=True)
                      * Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]))
        self.waist_joints = np.array([1.1019, 1.1906, 1.1179, -2.6122, .0737, 1.455, -.5969])
        # The calibrated return keeps the open hand on the right while the elbow
        # clears both the head camera's forward view and the right door jamb.
        self.return_waypoints = np.array([
            [0.8199567360972958, 0.22082865476695987, -1.3907720656685232, -2.0516760191519405, -1.5161711242765563, 2.1212235179436107, -0.9986000000856484],
            [0.6605046184945393, 0.9151996163218952, -1.295480108517786, -3.0690200166666664, -2.5031934661878408, 1.4140646741719087, -0.8647000001370375],
            [0.49705381132250814, 0.8342088552537839, 0.9579423770418762, -3.0690200166666664, -0.03500276377604705, 1.4232826297706485, -0.7308000000856484],
        ])
        self.return_spline = None
        self.release_snapshot = None
        camera_path = ROBOT + "/right_d405_camera_with_mount/d405_camera_link"
        self.camera = self.dc.get_rigid_body(camera_path)
        camera_prim = stage.GetPrimAtPath(camera_path + "/right_Camera")
        cache = UsdGeom.XformCache()
        camera_to_link = (cache.GetLocalToWorldTransform(camera_prim)
                          * cache.GetLocalToWorldTransform(camera_prim.GetParent()).GetInverse())
        self.camera_axis = np.asarray(camera_to_link.TransformDir(Gf.Vec3d(0., 0., -1.)))
        self.visual_points = []
        robot = stage.GetPrimAtPath(ROBOT)
        for prim in Usd.PrimRange(robot):
            name = str(prim.GetPath())
            if not name.startswith((ROBOT + "/right_fr3v2_link", ROBOT + "/right_Robotiq", ROBOT + "/right_d405")):
                continue
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            inverse = cache.GetLocalToWorldTransform(prim).GetInverse()
            vertices = []
            for child in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
                if not child.IsA(UsdGeom.Mesh) or "/collisions/" in str(child.GetPath()):
                    continue
                if UsdGeom.Imageable(child).ComputeVisibility() == UsdGeom.Tokens.invisible:
                    continue
                points = np.asarray(UsdGeom.Mesh(child).GetPointsAttr().Get())
                if not len(points):
                    continue
                local = np.asarray(cache.GetLocalToWorldTransform(child) * inverse)
                vertices.append(points @ local[:3, :3] + local[3, :3])
            if vertices:
                points = np.unique(np.concatenate(vertices), axis=0)
                if len(points) > 4:
                    try:
                        points = points[ConvexHull(points).vertices]
                    except QhullError:
                        pass  # A planar mesh still has exact coordinate extrema.
                self.visual_points.append((name, self.dc.get_rigid_body(name), points))

    def _guide(self, goal, orientation, grip):
        # Close the loop on the actual pad midpoint; Lula's TCP is 15 cm from the palm.
        if self.bilateral_grasp and self.phase in ("close", "turn", "push", "hold"):
            goal = goal + self.balance_m * self.axis
        tcp = self.palm_position + self.palm_rotation.apply(TCP_OFFSET)
        target = self.model.bounded_step("right", self.command, tcp, self.palm_rotation.as_matrix(),
                                         goal, orientation.as_matrix(), self.offset, min(.2, 3*self.dt))
        # Bound integrated position error when the hand is in physical contact.
        target = np.clip(target, self.joint_values-.19, self.joint_values+.19)
        self._drive(target, grip)

    def step(self, release=False):
        if self.failure:
            return
        if self.released:
            # Continue reporting actual moving door/handle angles after stowing.
            self._observe()
            self._drive(self.waist_joints, 0.)
            return
        self.phase_time += self.dt
        self.dc.wake_up_articulation(self.robot)
        self._observe()
        closed = math.radians(8. if self.bilateral_grasp else 6.5)
        if self.short_return_060 and self.phase == "reach_pregrasp":
            self._approach_high_handle()
        elif self.phase == "reach_pregrasp":
            pre = self.pregrasp_joints
            self._drive(pre, 0., speed=.85)
            if np.max(np.abs(self.joint_values - pre)) < .17 and np.max(np.abs(self.command - pre)) < .015:
                self._transition("pregrasp")
            elif self.phase_time > 11.:
                self.failure = "Right arm failed to reach elevated-spine pre-grasp"
        elif self.phase == "pregrasp":
            goal = self.bar - self._approach_offset(.095)
            self._guide(goal, self.aim_r, 0.)
            if np.linalg.norm(self.actual_grip - goal) < .007 and (self.aim_r * self.palm_rotation.inv()).magnitude() < .12:
                self._transition("align")
            elif self.phase_time > 9.:
                self.failure = "right arm could not reach the pre-grasp pose"
        elif self.phase == "align":
            # Center an open gripper on the bar before repeating the turn.
            depth = max(0., .095 - self.phase_time * .09)
            if self.short_return_060:
                t = min(1., self.phase_time/1.50)
                depth = .095*(1. - t**3*(10. - 15.*t + 6.*t*t))
            self._guide(self.bar - self._approach_offset(depth), self.aim_r, 0.)
            if depth < .001 and self.bar_error < .0045 and self.grip_angle < 3.:
                if self.bilateral_grasp:
                    self.close_goal = self.bar.copy()
                self.turn_at_close = self.turn
                self.turn_peak = 0.
                self._transition("close")
            elif self.phase_time > 8.:
                self.failure = "right gripper could not center on near-side lever"
        elif self.phase == "close":
            if self.bilateral_grasp:
                # Seat the bar between both gels before applying torque.
                self._guide(self.close_goal, self.aim_r, min(closed, math.radians(8. * self.phase_time)))
                settled = self.phase_time >= 1.15 and self.bilateral_time >= .05
            else:
                self._guide(self.bar, self.aim_r, closed)
                settled = self.phase_time >= .6
            if settled and self.grasped:
                self.turn_start_p = self.pivot.copy()
                self.turn_start_bar = self.actual_grip.copy()
                if self.bilateral_grasp:
                    self.turn_start_bar -= self.balance_m * self.axis
                self._transition("turn")
            elif self.phase_time > 3.:
                self.failure = "no physical right-hand grasp on the bar"
        elif self.phase == "turn":
            twist = Rotation.from_rotvec([-min(.55, .4 * self.phase_time), 0., 0.])
            goal = self.pivot + twist.apply(self.turn_start_bar - self.turn_start_p)
            self._guide(goal, twist * self.aim_r, closed)
            if self.turn_at_close - self.turn >= 13. and self.turn < -10. and self.phase_time > .3:
                self._start_push()
            elif self.phase_time > 4.:
                self.failure = "right hand grasped the bar but could not turn the lever"
        elif self.phase in ("push", "hold"):
            angle = min(self.push_span, .10 * self.phase_time) if self.phase == "push" else self.hold_angle
            goal, orientation = self._push_target(angle)
            if self.short_return and self.phase == "hold":
                # Let the lever spring back during the left-hand approach.
                # Clear the bar while keeping the wrist near its demonstrated orientation.
                free = min(1., self.phase_time/.32)
                goal = goal - np.array([.030*free, 0., 0.])
                _, facing = body_pose(self.dc, self.base)
                correction = facing*self.short_park_rotation*orientation.inv()
                orientation = Rotation.from_rotvec(free*correction.as_rotvec())*orientation
                closed *= 1.-free
            self._guide(goal, orientation, closed)
            if self.phase == "push":
                if self.opening >= 5. and self.opening >= self.push_start_opening + 1.:
                    self.ready = True
                    self.hold_angle = angle
                    if self.bilateral_grasp:
                        self.lever_local_grip = body_pose(self.dc, self.handle)[1].inv() * self.palm_rotation
                    self._transition("hold")
                elif self.phase_time > 5.:
                    self.failure = "right-hand forward push did not open a measurable door gap"
            elif release:
                self.release_snapshot = self.base_metrics()
                self.withdraw_from = self.actual_grip.copy()
                self.withdraw_r = self.palm_rotation
                if self.front_waist_return:
                    base, facing = body_pose(self.dc, self.base)
                    tcp = self.palm_position + self.palm_rotation.apply(TCP_OFFSET)
                    self.return_origin = facing.inv().apply(tcp - base)
                    self.return_orientation = facing.inv() * self.palm_rotation
                    self.return_target = self.return_origin.copy()
                    self.return_target[0] = .60
                    if self.short_return:
                        # Base-frame TCP in frame 444 (14.83 s) of waist_040,
                        # adjusted three centimetres left (+Y) and down (-Z).
                        self.return_target = np.array([1.020105, -.212028, .860848])
                    # Drop the preload on the lever as the jaws open.
                    self.command = self.joint_values.copy()
                    self.front_waist_path = (self._plan_short_park_path() if self.short_return
                                            else self._plan_front_waist_path())
                    self.return_yz_error = np.zeros(2)
                self._transition("release")
        elif self.front_waist_return and self.phase in ("release", "stow"):
            self._retreat_in_front_of_waist()
        elif self.phase == "release":
            self._guide(self.withdraw_from - [min(.13, max(0., self.phase_time-.22)*.20), 0, 0],
                        self.withdraw_r, 0.)
            if self.phase_time > 1.:
                self._transition("stow")
        elif self.phase == "stow":
            if self.return_spline is None:
                # Preserve the actual setpoint at disengagement. Allocate time proportional
                # to the largest joint movement, bounding speed even through a steep segment.
                knots = np.vstack((self.command, self.return_waypoints, self.waist_joints))
                knot_times = np.linspace(0., 1., len(knots))
                self.return_spline = CubicSpline(knot_times, knots, axis=0, bc_type="clamped")
                self.return_grid = np.linspace(0., 1., 129)
                samples = self.return_spline(self.return_grid)
                increments = np.max(np.abs(np.diff(samples, axis=0)), axis=1)
                self.return_times = np.r_[0., np.cumsum(increments / 1.65)] + .13 * self.return_grid
            u = np.interp(self.phase_time, self.return_times, self.return_grid)
            self._drive(self.return_spline(u), 0., speed=1.85)
            if self.phase_time >= self.return_times[-1] and np.max(np.abs(self.joint_values - self.waist_joints)) < .12:
                self.released = True
                self._transition("stowed")
            elif self.phase_time > 9.:
                self.failure = "right arm did not reach its waist-side posture"

    def _approach_offset(self, depth):
        axis = self.aim_r.apply([0., 0., 1.])
        if self.short_return_060:
            # Slide the open jaws horizontally at bar height after the descent.
            axis[2] = 0.
            axis /= np.linalg.norm(axis)
        return depth * axis

    def _plan_high_approach(self):
        # The authored start is at the elbow stop. Solve back from the bent
        # elbow near the handle, then join the first part to the actual joints.
        start = self.joint_values.copy()
        target = self.bar - self._approach_offset(.095)
        start_tcp, initial_matrix = self.model.fk("right", start)
        initial_rotation = Rotation.from_matrix(initial_matrix)
        end_tcp = target + self.aim_r.apply(TCP_OFFSET-self.offset)
        delta_rotation = (self.aim_r * initial_rotation.inv()).as_rotvec()
        lower = self.model.lower["right"] + .002
        upper = self.model.upper["right"] - .002
        q = self.pregrasp_joints.copy()
        fractions = np.linspace(0., 1., 41)
        knots = []
        for u in fractions[:0:-1]:
            hint = (1.-u)*start + u*self.pregrasp_joints
            desired = start_tcp + u*(end_tcp-start_tcp)
            orientation = Rotation.from_rotvec(u*delta_rotation)*initial_rotation

            def residual(joints):
                position, matrix = self.model.fk("right", joints)
                error = (orientation * Rotation.from_matrix(matrix).inv()).as_rotvec()
                return np.r_[55.*(position-desired), 3.*error, .09*(joints-q), .08*(joints-hint)]

            q = least_squares(residual, q, bounds=(lower, upper), max_nfev=75, ftol=2.e-6).x
            t = min(1., u/.18)
            blend = t*t*(3.-2.*t)
            knots.append((1.-blend)*hint + blend*q)
        knots.append(start)
        self.approach_path = PchipInterpolator(fractions, knots[::-1], axis=0)
        self.approach_start_tcp = start_tcp
        self.approach_start_rotation = initial_rotation
        self.approach_delta_rotation = delta_rotation
        self.approach_end_tcp = end_tcp
        self.last_approach_q = start.copy()

    def _approach_high_handle(self):
        if self.approach_path is None:
            self._plan_high_approach()
        t = min(1., self.phase_time/4.6)
        u = t**3*(10. - 15.*t + 6.*t*t)
        q = self.approach_path(u)
        advance = q-self.last_approach_q
        self.last_approach_q = q
        # Feed forward the continuous IK path and cancel the measured end-point
        # error during deceleration. Preserve the gravity preload into insertion.
        if u < .58:
            self._drive(q, 0.)
        else:
            tcp = self.palm_position + self.palm_rotation.apply(TCP_OFFSET)
            target_tcp = self.approach_start_tcp + u*(self.approach_end_tcp-self.approach_start_tcp)
            orientation = Rotation.from_rotvec(u*self.approach_delta_rotation)*self.approach_start_rotation
            target_grip = target_tcp - orientation.apply(TCP_OFFSET-self.offset)
            seed = np.clip(self.command+advance, self.model.lower["right"]+.002, self.model.upper["right"]-.002)
            target = self.model.bounded_step("right", seed, tcp, self.palm_rotation.as_matrix(), target_grip,
                                             orientation.as_matrix(), self.offset, .65*self.dt)
            self._drive(np.clip(target, self.joint_values-.19, self.joint_values+.19), 0.)
        if t == 1.:
            self._transition("pregrasp")

    def _plan_front_waist_path(self):
        # Plan in the chassis frame before the base moves through the doorway.
        # The measured arm is nearly straight at handoff. Continuing the bent
        # elbow branch avoids the near-extension singularity during withdrawal.
        kin = self.model._kinematics["right"]
        lower = self.model.lower["right"] + .008
        upper = self.model.upper["right"] - .008
        q = np.clip(self.joint_values, lower, upper)
        origin = np.asarray(kin.pose(q, "right_tcp").translation).reshape(3)
        travel = self.return_target - self.return_origin
        knots = [q.copy()]
        fractions = np.linspace(0., 1., 25)
        for fraction in fractions[1:]:
            goal = origin + fraction * travel

            def residual(candidate):
                pose = kin.pose(candidate, "right_tcp")
                tcp = np.asarray(pose.translation).reshape(3)
                attitude = Rotation.from_matrix(pose.rotation.matrix())
                orientation_error = (self.return_orientation * attitude.inv()).as_rotvec()
                elbow_y = [np.asarray(kin.pose(candidate, name).translation).reshape(3)[1]
                           for name in ("right_fr3v2_link4", "right_fr3v2_link5")]
                outside = np.minimum(np.asarray(elbow_y) + .40, 0.)
                return np.r_[35.*(tcp-goal), .65*orientation_error, .18*(candidate-q), 18.*outside]

            seed = q.copy()
            seed[3] -= .06*(1.-fraction)
            fit = least_squares(residual, np.clip(seed, lower, upper), bounds=(lower, upper),
                                max_nfev=50, ftol=2.e-5)
            q = fit.x
            knots.append(q.copy())
        return PchipInterpolator(fractions, knots, axis=0)

    def _plan_short_park_path(self):
        # The handoff is near full extension. Solve backward from the demonstrated
        # bent-elbow posture to stay on that branch when the gripper starts to retreat.
        kin = self.model._kinematics["right"]
        lower = self.model.lower["right"] + .008
        upper = self.model.upper["right"] - .008
        start = np.clip(self.joint_values, lower, upper)
        origin = np.asarray(kin.pose(start, "right_tcp").translation).reshape(3)
        travel = self.return_target - self.return_origin
        angle = (self.short_park_rotation*self.return_orientation.inv()).as_rotvec()
        # 0.50 m IK for the selected waist_040 wrist orientation and shifted TCP;
        # the selected frame's elbow position resolves the redundant joint.
        parked = np.array([.15633, 1.22365, -1.20292, -2.48590, 2.86830, .97679, -1.51465])
        if self.short_return_060:
            parked = np.array([-.140272, 1.351806, -1.085321, -2.198863, 2.868303, .957916, -1.552928])
        q = parked.copy()
        knots = [q.copy()]
        fractions = np.linspace(0., 1., 33)**2
        for fraction in fractions[-2:0:-1]:
            goal = origin + fraction*travel
            joint_hint = start + fraction*(parked-start)
            orientation_goal = Rotation.from_rotvec(fraction*angle)*self.return_orientation

            def residual(candidate):
                pose = kin.pose(candidate, "right_tcp")
                tcp = np.asarray(pose.translation).reshape(3)
                attitude = Rotation.from_matrix(pose.rotation.matrix())
                orientation_error = (orientation_goal*attitude.inv()).as_rotvec()
                elbow_y = [np.asarray(kin.pose(candidate, name).translation).reshape(3)[1]
                           for name in ("right_fr3v2_link4", "right_fr3v2_link5")]
                outside = np.minimum(np.asarray(elbow_y)+.40, 0.)
                return np.r_[45.*(tcp-goal), 2.2*orientation_error, .18*(candidate-q),
                             18.*outside, .35*(candidate-joint_hint)]

            fit = least_squares(residual, q, bounds=(lower, upper), max_nfev=70, ftol=2.e-6)
            q = fit.x
            knots.append(q.copy())
        knots.append(start)
        return PchipInterpolator(fractions, knots[::-1], axis=0)

    def _retreat_in_front_of_waist(self):
        # Driver targets stay in the chassis frame. The spine and chassis front
        # are both at X=0.40 m; the X=0.60 m fingertip leaves the palm ahead.
        duration = 2.9 if self.short_return else 4.6
        t = 0. if self.phase == "release" else min(1., self.phase_time/duration)
        blend = t**3 * (10. - 15.*t + 6.*t*t)
        self._drive(self.front_waist_path(blend), 0., speed=2.)
        base, facing = body_pose(self.dc, self.base)
        tcp = self.palm_position + self.palm_rotation.apply(TCP_OFFSET)
        measured = facing.inv().apply(tcp-base)
        self.return_yz_error = np.maximum(self.return_yz_error, abs(measured[1:]-self.return_origin[1:]))
        if self.phase == "release":
            if self.phase_time >= .20:
                self._transition("stow")
        elif self.phase_time >= duration + .25:
            goal = self.return_target
            if np.linalg.norm(goal - measured) < .045:
                self.waist_joints = self.command.copy()
                self.released = True
                self._transition("stowed")
            elif self.phase_time > duration + 3.:
                self.failure = f"Right hand did not settle at its front waist target: {np.round(measured, 3)} m"

    def _push_target(self, angle):
        if self.phase == "hold":
            # Follow the lever until the left hand takes the load. Apply at most
            # 1 cm of preload when the door starts to swing back.
            preload = np.clip(math.radians(5.5 - self.opening) * 1.1, 0., .010)
            goal = self.bar + np.array([preload, 0., -.001])
            if self.bilateral_grasp:
                handle_rotation = body_pose(self.dc, self.handle)[1]
                return goal, handle_rotation * self.lever_local_grip
        elif self.bilateral_grasp:
            leaf_delta = body_pose(self.dc, self.leaf)[1] * self.leaf_at_push.inv()
            goal = self.bar + leaf_delta.apply([min(.010, .017 * self.phase_time), 0., 0.])
            if self.turn > self.press_at_push:
                goal[2] -= np.clip((self.turn - self.press_at_push) * .0009, 0., .012)
            return goal, leaf_delta * self.push_r
        twist = Rotation.from_rotvec([0., 0., angle])
        if self.phase == "push":
            goal = self.hinge + twist.apply(self.push_start - self.hinge)
        return goal, twist * self.push_r

    def _start_push(self):
        if self.bilateral_grasp:
            self.press_at_push = self.turn
            self.leaf_at_push = body_pose(self.dc, self.leaf)[1]
        self.push_start = self.actual_grip.copy()
        self.push_r = self.palm_rotation
        self.hinge = body_pose(self.dc, self.leaf)[0]
        self.push_start_opening = self.opening
        self.push_span = math.radians(15.)
        self._transition("push")


    def base_metrics(self):
        if not hasattr(self, "palm_position"):
            return {}
        position, base_rotation = body_pose(self.dc, self.base)
        inverse = base_rotation.inv()
        minimum = np.full(3, np.inf)
        maximum = np.full(3, -np.inf)
        elbow = None
        for path, body, vertices in self.visual_points:
            origin, rotation = body_pose(self.dc, body)
            in_base = inverse.apply(origin - position)
            points = (inverse * rotation).apply(vertices) + in_base
            minimum = np.minimum(minimum, points.min(axis=0))
            maximum = np.maximum(maximum, points.max(axis=0))
            if path.endswith("/right_fr3v2_link4"):
                elbow = in_base.round(4).tolist()
        _, cam = body_pose(self.dc, self.camera)
        return dict(palm=inverse.apply(self.palm_position - position).round(4).tolist(),
                    gel=inverse.apply(self.actual_grip - position).round(4).tolist(),
                    elbow=elbow, arm_bounds=[minimum.round(4).tolist(), maximum.round(4).tolist()],
                    camera_axis=inverse.apply(cam.apply(self.camera_axis)).round(4).tolist())

    def report(self):
        data = super().report()
        data.update(compact=self.base_metrics(), handoff_geometry=self.release_snapshot)
        if hasattr(self, "return_yz_error"):
            data["retreat_max_yz_drift_m"] = self.return_yz_error.tolist()
        return data
