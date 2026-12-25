"""Acquire the source bin with joint position drives before moving the base.

The front approach uses the recorded independent-arm motion17_v3 trajectory.
Insertion through the bin rim uses the calibrated reverse approach from the
successful shelf placement, with a deeper grasp for the exact-compound bin.
The mirror variant uses one FR3 branch and its sagittal reflection. Waypoints
are joint references only. The bin remains a dynamic rigid body at every step.
"""
from pathlib import Path

import numpy as np

from .mirror import MirrorPosture
from .place import ROOT, BOX, SIDES, gripper, smooth


class SourcePick:
    def __init__(self, stage, pose):
        self.grasp_deg = 15.
        self.pose = pose
        self.mirror = MirrorPosture("left")
        self.targets = {s:[stage.GetPrimAtPath(f'{ROOT}/joints/{s}_fr3v2_joint{i}').GetAttribute(
                           'drive:angular:physics:targetPosition') for i in range(1, 8)] for s in SIDES}
        self.grippers = [stage.GetPrimAtPath(f'{gripper(s)}/Joints/{s}_right_finger_joint').GetAttribute(
            'drive:angular:physics:targetPosition') for s in SIDES]
        self.source = np.asarray(pose(BOX)[0])
        self.path = []
        self.ends = []
        self.samples = {}
        with np.load(Path(__file__).with_name('source_pick_mirror_path.npz')) as data:
            current = np.radians([[a.Get() for a in self.targets[s]] for s in SIDES])
            def append(name, values, duration):
                self.path.append(name)
                self.ends.append((self.ends[-1] if self.ends else 0.) + duration)
                self.samples[name] = np.asarray(values)
            front = data['pick_move_front']
            append('pick_settle', [current, front[0]], 1.5)
            append('pick_move_front',front,11.)
            append('pick_pregrasp',[front[-1],data['pick_approach'][0]],3.)
            for phase, duration in (('pick_approach',6.),('pick_seat',2.5),('pick_close',1.6),
                                    ('pick_lift',3.),('pick_extract',12.)):
                append(phase,data[phase],duration)
            append('pick_hold',[data['pick_extract'][-1]],1.1)
        self.elapsed = 0.
        self.phase = self.path[0]
        self.done = False
        self.lift_z = self.source[2]
        self.extracted_m = 0.
        self.finish_extraction = None

    def step(self, dt):
        if self.done:
            return True
        i = min(int(np.searchsorted(self.ends,self.elapsed,side='right')),len(self.path)-1)
        self.phase = self.path[i]
        begin = self.ends[i-1] if i else 0.
        u = float(np.clip((self.elapsed-begin)/(self.ends[i]-begin),0.,1.))
        samples = self.samples[self.phase]
        # A smooth start and finish avoids torque impulses on the shelf rim.
        if self.phase in ('pick_settle','pick_pregrasp','pick_close'):
            u = float(smooth(u))
        cursor = u * (len(samples)-1)
        j = min(int(cursor),len(samples)-1)
        q = samples[j] + (cursor-j)*(samples[min(j+1,len(samples)-1)]-samples[j])
        pair = dict(zip(SIDES,q,strict=True))
        if self.mirror:
            pair = self.mirror.targets(pair)
        for side, angles in pair.items():
            for attr, angle in zip(self.targets[side], np.degrees(angles), strict=True):
                attr.Set(float(angle))
        grip = self.grasp_deg*u if self.phase=='pick_close' else (self.grasp_deg if i>=self.path.index('pick_lift') else 0.)
        for attr in self.grippers:
            attr.Set(grip)
        box = self.pose(BOX)[0]
        if self.phase in ('pick_lift','pick_extract'):
            self.lift_z = max(self.lift_z,box[2])
        if self.phase == 'pick_extract':
            self.extracted_m = self.source[1] - box[1]
            if self.finish_extraction and self.elapsed + dt >= self.ends[i]:
                if not self.finish_extraction(self.extracted_m, dt):
                    return False
        self.elapsed += dt
        if self.elapsed >= self.ends[-1]:
            if self.source[1]-box[1] < .42 or self.lift_z-self.source[2] < .013 or box[2] < .815:
                raise RuntimeError(f'Failed physical pickup: source={self.source}, bin={box}, peak_z={self.lift_z:.4f}')
            self.done = True
        return self.done
