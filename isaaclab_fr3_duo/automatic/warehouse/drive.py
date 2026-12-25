"""Closed-loop aisle maneuver for the two steerable drive modules of the Mobile FR3 Duo."""
import math
from pxr import UsdPhysics

ROOT = "/mobile_fr3_duo_v0_2"
SOURCE_Y = -1.0
DEST_Y = -4.4
MODULES = ((.30, -.20), (-.30, .20))
RADIUS = .05


def wrap(a):
    return (a + math.pi) % math.tau - math.pi


def yaw(q):
    x, y, z, w = q
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def approach(current, demand, limit):
    return current + max(-limit, min(limit, demand-current))


def clamp(x, maximum):
    return max(-maximum,min(maximum,x))


class DriveTransfer:
    """Take one 60 Hz control step before simulation; continue calling while parked."""
    def __init__(self, stage, pose, profile="baseline", initial_base_xy=None):
        self.initial_base_xy = None if initial_base_xy is None else tuple(initial_base_xy)
        if profile not in ("baseline", "settled_turn"):
            raise ValueError(f"Unknown transfer drive profile {profile!r}")
        self.profile = profile
        self.last_world_pose = self.turn_center = None
        self.yaw_rate = self.xy_speed = self.turn_still = 0.
        self.vel_x = self.vel_y = 0.
        self.turn_previous_yaw = None
        self.turn_progress = self.turn_target = self.turn_overshoot = self.turn_drift = 0.
        self.lineup = False
        self.lineup_tick = None
        self.stage = stage
        self.pose = pose
        self.phase = 'settle'
        self.done = False
        self.timer = self.total = 0.
        self.start = self.goal = None
        self.goal_yaw = None
        self.drive = []
        for i in range(4):
            joint = stage.GetPrimAtPath(ROOT + '/joints/tmrv0_2_joint_'+str(i))
            self.drive.append(UsdPhysics.DriveAPI.Get(joint,'angular'))
        self.grasp_targets = []
        for side in ('left','right'):
            prefix = f"{ROOT}/{side}_Robotiq_2F_85/{side}_{'_' if side=='left' else ''}Robotiq_2F_85"
            master=stage.GetPrimAtPath(prefix+'/Joints/'+side+'_right_finger_joint')
            self.grasp_targets.append(UsdPhysics.DriveAPI.Get(master,'angular').GetTargetPositionAttr())
        self.grip_initial = [float(a.Get()) for a in self.grasp_targets]
        self.grip_loaded_deg = 15.0
        self.angles = [None,None]
        self.roll_rates = [0.,0.]
        self.command = [0.,0.,0.]
        self._last_write = [None]*4

    def turn_metrics(self):
        if self.turn_previous_yaw is None:
            return dict(turn_overshoot_deg=None, turn_center_max_drift_m=None)
        return dict(turn_overshoot_deg=math.degrees(self.turn_overshoot),
                    turn_center_max_drift_m=self.turn_drift)

    def _measure_turn(self, angle, xy):
        # The peak often occurs after the controller starts driving to the rack.
        # Measure yaw through parking, but lateral drift only during the pivot.
        self.turn_progress += wrap(angle - self.turn_previous_yaw)
        self.turn_previous_yaw = angle
        if self.turn_progress >= 0:
            excess = self.turn_progress - self.turn_target
        else:
            excess = -self.turn_progress - ((-self.turn_target) % math.tau)
        self.turn_overshoot = max(self.turn_overshoot, excess)
        if self.phase == 'turn':
            self.turn_drift = max(self.turn_drift, math.dist(xy, self.turn_center))

    def _transition(self, phase):
        self.phase = phase
        self.timer = 0.

    def finish_extraction(self, measured_pull, dt):
        # Complete a short pull with the wheels, arms holding their loaded end
        # posture. The bin is already outside the source shelf at this point.
        if measured_pull < .42:
            raise RuntimeError(f'Insufficient arm extraction before base trim: {measured_pull:.4f} m')
        remaining = .455 - measured_pull
        if remaining <= 0 and self.command[0] == 0.:
            return True
        # Below the loaded wheels' breakaway speed, a persistent small command
        # can leave the last centimetre stationary. Accelerate and brake smoothly.
        demand = -.05 if remaining > 0 else 0.
        self.command[0] = approach(self.command[0], demand, .12 * dt)
        self._wheels(*self.command, dt)
        return remaining <= 0 and self.command[0] == 0.

    def _wheels(self, vx, vy, wz, dt):
        for i, (side,(x,y)) in enumerate(zip(('front','rear'),MODULES)):
            aligning = self.profile=='settled_turn' and self.lineup and self.phase=='turn'
            a, b = vx-wz*y, vy+wz*x
            speed = math.hypot(a,b)
            current = wrap(yaw(self.pose(ROOT+'/argo_drive_'+side+'_steering_link')[1]) -
                           yaw(self.pose(ROOT+'/argo_drive_'+side+'_fixed_link')[1]))
            if self.angles[i] is None:
                self.angles[i] = current
            if aligning:
                # Once the turn has only a small trim left, align both modules
                # with the outbound lane. Independent rolling velocities on
                # opposite sides provide that final differential yaw trim.
                delta = wrap(-current)
                self.angles[i] += clamp(wrap(current+delta-self.angles[i]),1.35*dt)
                speed = a*max(0., math.cos(delta))**4
            elif speed > .00008:
                delta = wrap(math.atan2(b,a)-current)
                if abs(delta)>math.pi/2:
                    delta = wrap(delta+math.pi)
                    speed *= -1.
                steer_target = self.angles[i]+clamp(wrap(current+delta-self.angles[i]),1.35*dt)
                self.angles[i] = steer_target
                speed *= max(0.,math.cos(delta))**4
            else:
                speed = 0.
            self.roll_rates[i] = approach(self.roll_rates[i], speed/RADIUS, 3.5*dt)
            desired=[math.degrees(self.angles[i]), math.degrees(self.roll_rates[i])]
            attrs=[self.drive[2*i].GetTargetPositionAttr(),self.drive[2*i+1].GetTargetVelocityAttr()]
            for j,(value,attr) in enumerate(zip(desired,attrs)):
                k=2*i+j
                if self._last_write[k] is None or abs(value-self._last_write[k])>1e-5:
                    attr.Set(value); self._last_write[k]=value

    def step(self, dt=1/60.):
        if self.total < .7:
            u=min(1.,(self.total+dt)/.7)
            for attr,initial in zip(self.grasp_targets,self.grip_initial):
                attr.Set(initial+(self.grip_loaded_deg-initial)*u)
        self.total += dt
        self.timer += dt
        p,q = self.pose(ROOT+'/base_link')
        angle=yaw(q)
        if self.turn_previous_yaw is not None and not self.done:
            self._measure_turn(angle, p[:2])
        if self.profile == 'settled_turn':
            if self.last_world_pose is not None:
                lx, ly, la = self.last_world_pose
                weight = dt/(.15+dt)
                self.yaw_rate += weight*(wrap(angle-la)/dt-self.yaw_rate)
                self.xy_speed += weight*(math.hypot(p[0]-lx,p[1]-ly)/dt-self.xy_speed)
                self.vel_x += weight*((p[0]-lx)/dt-self.vel_x)
                self.vel_y += weight*((p[1]-ly)/dt-self.vel_y)
            self.last_world_pose = p[0], p[1], angle
        if self.start is None:
            self.start=(p[0],p[1],angle)
            ref_x, ref_y = self.initial_base_xy if self.profile=='settled_turn' and self.initial_base_xy is not None else (-4., p[1])
            gy = DEST_Y + (SOURCE_Y-ref_y)
            heading = -math.pi/2 if self.goal_yaw is None else wrap(self.goal_yaw)
            if self.goal_yaw is not None:
                # Park with the robot centreline aimed at the opposite rack centre.
                ref_x = -4. - (DEST_Y - gy) * math.cos(heading) / math.sin(heading)
            self.goal=(ref_x, gy, heading)
        x0,y0,a0 = self.start
        gx,gy,ga = self.goal
        # Pull the exposed bin corner clear of the source shelf's swept arc.
        if self.phase=='settle':
            xy=(x0,y0); heading=a0
            if self.timer>.75:self._transition('back_clear')
        elif self.phase=='back_clear':
            xy=(x0,y0-.085);heading=a0
            if math.dist(p[:2],xy)<.003 and self.timer>1.1:
                self.turn_center=tuple(p[:2])
                self.turn_previous_yaw = angle
                self.turn_target = (ga-angle) % math.tau
                self._transition('turn')
        elif self.phase=='turn':
            xy=(x0,y0-.085);heading=ga
            if self.profile == 'settled_turn':
                xy = self.turn_center
                aligned = abs(wrap(heading-angle)) < math.radians(.20)
                if self.lineup and self.timer - self.lineup_tick < 1.25:
                    aligned = False
                stationary = self.xy_speed < .009 and abs(self.yaw_rate) < .009
                self.turn_still = self.turn_still + dt if aligned and stationary else 0.
                if self.turn_still >= .65:
                    self._transition('approach')
            elif abs(wrap(heading-angle))<math.radians(.16) and self.timer>4.:
                self._transition('approach')
        else:
            xy=(gx,gy);heading=ga
            if self.phase=='approach' and math.dist(p[:2],xy)<.003 and abs(wrap(heading-angle))<math.radians(.16):
                self._transition('settle_at_rack')
            if self.phase=='settle_at_rack' and self.timer>.75:
                self._transition('parked')
                self.done=True
        dx,dy=xy[0]-p[0],xy[1]-p[1]
        speed_limit=.115 if self.phase=='approach' else .08
        scale=min(1.,speed_limit/max(1.e-12,math.hypot(dx,dy)*1.6))
        wx,wy=dx*1.6*scale,dy*1.6*scale
        if self.profile == 'baseline' and self.phase=='turn' and abs(wrap(heading-angle))>math.radians(2):
            # Steer both modules tangent to one circle and avoid moving the
            # steering axes under load to chase millimetres of tire slip.
            wx,wy=0.,0.
        err=wrap(heading-angle)
        # Select a consistent turn direction at the 180° branch cut.
        if self.phase=='turn' and self.timer<2 and abs(err)>math.radians(160):
            err=abs(err)
        c,s=math.cos(angle),math.sin(angle)
        desired=(c*wx+s*wy,-s*wx+c*wy,clamp(1.7*err,.34))
        if self.goal_yaw is not None and self.phase == 'back_clear':
            # A loaded wheel can stall 4–6 mm short of the 3 mm position gate
            # when the proportional velocity falls below rolling breakaway.
            speed = math.hypot(wx, wy)
            if 0. < speed < .018:
                desired = (desired[0]*.018/speed, desired[1]*.018/speed, desired[2])
        if self.profile == 'settled_turn' and self.phase == 'approach':
            desired = (desired[0],desired[1],clamp(2.1*err-.6*self.yaw_rate,.20))
            along = math.hypot(wx,wy)
            if 0. < along < .012:
                desired = (desired[0]*.012/along, desired[1]*.012/along, desired[2])
        if self.profile == 'settled_turn' and self.phase=='turn':
            # Brake while the wheels are still tangent to the turn; remove the
            # measured residual rotation before handing off to the approach.
            if self.lineup_tick is None and abs(err)<math.radians(.8) and self.timer>2.:
                self.lineup = True
                self.lineup_tick = self.timer
            if self.lineup and self.timer-self.lineup_tick>2.8 and abs(err)>math.radians(.19):
                self.lineup = False
            omega = clamp(.9*err - .30*self.yaw_rate, .32)
            if abs(err)<math.radians(.17):
                omega = 0.
            bx, by = c*dx+s*dy, -s*dx+c*dy
            # Both powered wheels are on the same chassis diagonal. Their shared
            # tangent can reject differential slip without swivelling either wheel.
            tx, ty = .20/math.hypot(.2,.3), .30/math.hypot(.2,.3)
            ux, uy = c*self.vel_x+s*self.vel_y, -s*self.vel_x+c*self.vel_y
            along = clamp(5.*(bx*tx+by*ty)-.6*(ux*tx+uy*ty), .075)
            cross = clamp(1.5*(-bx*ty+by*tx)-.3*(-ux*ty+uy*tx), .03)
            weight = min(1.,max(0.,(math.hypot(dx,dy)-.0015)/.003))
            desired = (weight*(along*tx-cross*ty), weight*(along*ty+cross*tx), omega)
            if self.lineup:
                desired = (0.,0.,0. if abs(err)<math.radians(.12) else clamp(3.0*err-.55*self.yaw_rate,.07))
        if self.phase=='parked' and math.hypot(dx,dy)<.0035 and abs(err)<.0027:
            desired=(0.,0.,0.)
        acceleration = .045 if self.profile=='settled_turn' and self.phase=='approach' and self.timer<2.5 else .16
        for j,(value,accel) in enumerate(zip(desired,(acceleration,acceleration,.23))):
            self.command[j]=approach(self.command[j],value,accel*dt)
        self._wheels(*self.command,dt)
        return self.done
