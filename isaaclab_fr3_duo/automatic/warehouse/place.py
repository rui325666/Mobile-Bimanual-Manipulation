"""Drive a bimanual box placement from the measured, parked pose at a fixed spine height."""
from pathlib import Path
import math
import numpy as np
from pxr import UsdGeom

ROOT = '/mobile_fr3_duo_v0_2'
BOX = '/World/LogisticBox_01'
SHELF = '/World/HeavyDutySteelShelving_Right'
SIDES = ('left', 'right')
DECK_ABOVE_RACK_ORIGIN = .821096474019 - .011025551394


def gripper(side):
    name = 'left__Robotiq_2F_85' if side == 'left' else 'right_Robotiq_2F_85'
    return f'{ROOT}/{side}_Robotiq_2F_85/{name}'


def transform(pos, quat):
    x,y,z,w = np.asarray(quat) / np.linalg.norm(quat)
    out = np.eye(4)
    out[:3,:3] = [[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                  [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                  [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]
    out[:3,3] = pos
    return out


def skew(v):
    x,y,z = v
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


def logrot(m):
    v = np.array([m[2,1]-m[1,2], m[0,2]-m[2,0], m[1,0]-m[0,1]]) * .5
    s = np.linalg.norm(v)
    return v if s < 1e-10 else v * (np.arctan2(s, (np.trace(m)-1.)/2)/s)


def exp(v):
    angle = np.linalg.norm(v)
    if angle < 1e-10:
        return np.eye(3) + skew(v)
    k = skew(v/angle)
    return np.eye(3) + math.sin(angle)*k + (1.-math.cos(angle))*(k@k)


class Arm:
    def __init__(self, data, side, *, waist_height_m=.4):
        model = data[side+'_model']
        # The two arm mounts translate along floor-base Z with the spine.
        # Both screw centers and the tool reference are in that base frame.
        self.origin, self.axes = model[:,:3].copy(), model[:,3:6]
        lift = float(waist_height_m) - .4
        self.origin[:, 2] += lift
        self.zero, self.lo, self.hi = model[:,6], model[:,7]+.001, model[:,8]-.001
        self.tool = data[side+'_tool'].copy()
        self.tool[2, 3] += lift
        self.posture = data[side+'_posture']
        self.distance = data['distance']
        self.ks = np.array([skew(v) for v in self.axes])
        self.kk = self.ks@self.ks

    def fk(self, q):
        d = q - self.zero
        rot = np.eye(3)+np.sin(d)[:,None,None]*self.ks+(1.-np.cos(d))[:,None,None]*self.kk
        r = np.eye(3)
        t = np.zeros(3)
        c = np.zeros((7,3))
        a = np.zeros((7,3))
        for i in range(7):
            c[i] = r@self.origin[i]+t
            a[i] = r@self.axes[i]
            old = r
            r = r@rot[i]
            t = t+(old-r)@self.origin[i]
        p = r@self.tool[:3,3]+t
        return p, r@self.tool[:3,:3], np.vstack([np.cross(a,p-c).T,a.T])

    def solve(self, q, p, r, forward, branch=None):
        ref = branch
        if ref is None:
            ref = np.array([np.interp(forward, self.distance, self.posture[:, i]) for i in range(7)])
        for _ in range(35):
            xyz,rot,jac = self.fk(q)
            err = np.r_[p-xyz, logrot(r@rot.T)]
            free = np.ones(7, bool)
            dq = np.zeros(7)
            for _ in range(3):
                j = jac[:,free]
                inv = np.linalg.solve(j@j.T+.0000002*np.eye(6),j).T
                dq[:] = 0.
                dq[free] = inv@err + (np.eye(j.shape[1])-inv@j)@(.18*(ref[free]-q[free]))
                tied = ((q<=self.lo+1e-5)&(dq<0))|((q>=self.hi-1e-5)&(dq>0))
                if not np.any(tied&free):break
                free &= ~tied
            if np.max(np.abs(err))<.00012 and np.linalg.norm(dq)<.004:
                return q
            q = np.clip(q+np.clip(dq,-.055,.055),self.lo,self.hi)
        xyz,rot,_ = self.fk(q)
        if np.linalg.norm(xyz-p)>.001 or np.linalg.norm(logrot(r@rot.T))>.004:
            raise ValueError(f'Placement target outside arm workspace, residual {np.linalg.norm(xyz-p):.5f} m')
        return q


def smooth(ratio):
    x=np.clip(ratio,0.,1.)
    return x*x*(3.-2.*x)


class PlaceTransfer:
    """pose(path) returns live world (position in metres, quaternion xyzw). step before simulation."""
    def __init__(self, stage, pose):
        from .mirror import MirrorPosture
        self.mirror = MirrorPosture('left')
        self.pose=pose
        self.stage=stage
        self.phase='align_box'
        self.elapsed=0.
        self.done=False
        with np.load(Path(__file__).with_name('arm_model.npz')) as data:
            self.arms = {s: Arm(data, s) for s in SIDES}
        self.targets={s:[stage.GetPrimAtPath(f'{ROOT}/joints/{s}_fr3v2_joint{i}').GetAttribute('drive:angular:physics:targetPosition')
                         for i in range(1,8)] for s in SIDES}
        self.grip={s:stage.GetPrimAtPath(f'{gripper(s)}/Joints/{s}_right_finger_joint').GetAttribute('drive:angular:physics:targetPosition') for s in SIDES}
        self.preload={s:float(self.grip[s].Get()) for s in SIDES}
        self.base=transform(*pose(ROOT+'/base_link'))
        self.inverse_base=np.linalg.inv(self.base)
        self.start_box=transform(*pose(BOX))
        cache=UsdGeom.XformCache()
        shelf=np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(SHELF))).T
        self.deck=float(shelf[2,3]+DECK_ABOVE_RACK_ORIGIN)
        self.start_tools={s:transform(*pose(gripper(s)+'/base_link')) for s in SIDES}
        self.start_angles = {s: self.arms[s].zero.copy() for s in SIDES}
        self.start_drive={s:np.deg2rad([a.Get() for a in self.targets[s]]) for s in SIDES}
        self.support_center=shelf[:3,3].copy()
        # Centre the box laterally, 5 cm toward the aisle from the deck centre.
        aisle=self.base[:3,3]-self.support_center
        aisle[2]=0.
        self.outward=aisle/np.linalg.norm(aisle)
        self.destination=self.support_center+self.outward*.050
        self.destination[2]=self.deck
        yaw=math.atan2(self.start_box[1,0],self.start_box[0,0])
        self.level_rotation=exp([0.,0.,yaw])
        self.level_vector=logrot(self.level_rotation@self.start_box[:3,:3].T)
        self.stow_z=max(self.deck+.035, self.start_box[2,3])
        # Progress tables use metres in the original successful extraction direction.
        self.spans=[('align_box',2.0,0.,1.),('insert',16.,0.,1.),('lower',2.7,0.,1.),
                    ('seat',.8,0.,1.),('open',1.,0.,1.),('clear_rim',2.5,0.,1.),
                    ('withdraw',12.,0.,1.),('rest',1.,0.,1.)]
        self.durations=np.cumsum([x[1] for x in self.spans])
        self.total=self.durations[-1]
        self._plan()
        self.seated=False

    def field(self,t):
        i=min(int(np.searchsorted(self.durations,t,side='right')),len(self.spans)-1)
        name,d,_,_=self.spans[i]
        u=smooth((t-(self.durations[i]-d))/d)
        return i,name,u

    def goal(self,t):
        i,name,u=self.field(t)
        start=self.start_box[:3,3]
        p=start.copy()
        full=self.destination[:2]-start[:2]
        forward=np.linalg.norm(full)
        initial_fraction = .11
        f=initial_fraction*u if i==0 else initial_fraction+(1.-initial_fraction)*u if i==1 else 1.
        p[:2]+=f*full
        p[2]=(1.-u)*start[2]+u*self.stow_z if i==0 else self.stow_z
        if i==1:p[2]+=0.02*smooth((u-0.58)/(1.-0.58))
        if i>=2:p[2]=self.stow_z+0.02+((u if i==2 else 1.)*(self.deck-.0015-self.stow_z-0.02))
        if i>=5:p[2]+=.065*(u if i==5 else 1.)
        if i>=6:
            retreat=.40*(u if i==6 else 1.)
            p+=self.outward*retreat
            forward-=retreat
        else:forward*=f
        rotation_progress = u if i==0 else 1.
        rot=exp(self.level_vector*rotation_progress)@self.start_box[:3,:3]
        tf=np.eye(4);tf[:3,:3]=rot;tf[:3,3]=p
        return tf,forward

    def _plan(self):
        ts=np.unique(np.r_[np.arange(0,self.total,.14),self.durations,self.total])
        self.times=ts
        self.q={}
        for side,arm in self.arms.items():
            if self.mirror and side != self.mirror.reference:
                continue
            q=self.start_angles[side].copy()
            p0,r0,_=arm.fk(q)
            nominal=np.eye(4);nominal[:3,:3]=r0;nominal[:3,3]=p0
            proxy=self.base@nominal
            local=np.linalg.inv(self.start_box)@proxy
            path=[]
            for t in ts:
                tf,forward=self.goal(t)
                tool=self.inverse_base@tf@local
                try: q=arm.solve(q,tool[:3,3],tool[:3,:3],forward)
                except ValueError as exc: raise ValueError((side,t,self.field(t),forward,np.rad2deg(q),exc)) from exc
                _, phase, progress = self.field(t)
                # Keep the tipped box clear of the deck until the lowering phase.
                lift_fraction = 0.
                if phase == 'insert':
                    lift_fraction = smooth((progress - .20) / .32)
                elif phase == 'lower':
                    lift_fraction = 1. - progress
                waypoint = q
                if lift_fraction:
                    world_offset = np.array([0., 0., .030 * lift_fraction])
                    elevated = tool[:3, 3] + self.inverse_base[:3, :3] @ world_offset
                    waypoint = arm.solve(q.copy(), elevated, tool[:3, :3], forward, branch=q)
                path.append(waypoint.copy())
            path=np.array(path)
            self.q[side]=path+(self.start_drive[side]-self.start_angles[side])

    def _arm_values(self,side,t):
        if self.mirror and side == self.mirror.follower:
            return self._arm_values(self.mirror.reference,t) * self.mirror.joint_signs
        return np.array([np.interp(t,self.times,self.q[side][:,j]) for j in range(7)])

    def _start_release(self,box):
        """Stop descent when the box has levelled on the deck, then plan the escape from that pose."""
        held={side:self._arm_values(side,self.elapsed) for side in SIDES}
        self.elapsed=self.durations[2]
        self.seated=True
        ts=np.unique(np.r_[self.elapsed,np.arange(self.elapsed,self.total,.12),self.durations[3:],self.total])
        base=transform(*self.pose(ROOT+'/base_link'))
        box_axis=box[:3,0].copy();box_axis[2]=0.;box_axis/=np.linalg.norm(box_axis)
        forward=np.linalg.norm(self.destination[:2]-self.start_box[:2,3])
        paths={}
        # Under the larger symmetric contact loads, first unload both inner
        # pads, then get the external finger housings clear of the bin rim.
        release_inward, release_down, lift = .059, .028, .180
        for side,arm in self.arms.items():
            if self.mirror and side != self.mirror.reference:
                continue
            bias=self.start_drive[side]-self.start_angles[side]
            q=held[side]-bias
            p0,r0,_=arm.fk(q)
            tool=transform(*self.pose(gripper(side)+'/base_link'))
            inward=-np.sign((tool[:3,3]-box[:3,3])@box_axis)*box_axis
            path=[]
            for t in ts:
                i,_,u=self.field(t)
                opened=u if i==4 else float(i>4)
                if self.mirror and i == 4:
                    opened = smooth(min(1., u/.85))
                lifted=u if i==5 else float(i>5)
                retracted=u if i==6 else float(i>6)
                offset=release_inward*opened*inward+.400*retracted*self.outward+np.array([0.,0.,lift*lifted-release_down*opened])
                if i>3:
                    q=arm.solve(q,p0+base[:3,:3].T@offset,r0,forward-.4*retracted)
                path.append(q.copy()+bias)
            paths[side]=np.array(path)
        self.times=ts;self.q=paths

    def step(self,dt=1/60):
        if self.done:return True
        _,self.phase,u=self.field(self.elapsed)
        if not self.seated and self.phase in ('lower','seat','open'):
            b=transform(*self.pose(BOX))
            inside=np.linalg.norm(b[:2,3]-self.destination[:2])<.055
            supported=abs(b[2,3]-self.deck)<.0008 and np.linalg.norm(b[:2,2])<.009
            if inside and supported:
                self._start_release(b)
                _,self.phase,u=self.field(self.elapsed)
            elif self.phase=='open':
                raise RuntimeError(f'Box not level on deck: {b[:3,3]} vs {self.destination}')
        for side in SIDES:
            values=self._arm_values(side,self.elapsed)
            for a,value in zip(self.targets[side],np.rad2deg(values)):a.Set(float(value))
            if self.phase=='open':
                self.grip[side].Set(float(self.preload[side]*(1-u)))
            elif self.phase in ('clear_rim','withdraw','rest'):
                self.grip[side].Set(0.)
        self.elapsed+=dt
        if self.elapsed>self.total:
            self.phase='done';self.done=True
        return self.done
