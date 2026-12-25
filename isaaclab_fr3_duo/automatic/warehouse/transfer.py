"""Original 40 cm left-reference shelf transfer, running one 60 Hz command per step."""
import math
from pxr import Gf, UsdGeom, UsdPhysics

from .contacts import PickupContacts
from .drive import DriveTransfer
from .place import BOX, ROOT, SHELF, SIDES, DECK_ABOVE_RACK_ORIGIN, PlaceTransfer, gripper
from .retarget import retarget_pickup
from .source_pick import SourcePick

SOURCE = '/World/HeavyDutySteelShelving_Left'


def rotation(xyzw):
    return Gf.Quatd(xyzw[3], Gf.Vec3d(*xyzw[:3]))


def get_pose_reader():
    from omni.physx import get_physx_interface
    physics = get_physx_interface()
    def pose(path):
        result = physics.get_rigidbody_transformation(str(path))
        if not result['ret_val']:
            raise RuntimeError(f'Cannot read the live rigid body {path}')
        return tuple(result['position']), tuple(result['rotation'])
    return pose


class ShelfTransfer:
    def __init__(self, stage, dt, spawn):
        self.spawn = spawn
        self.stage = stage
        self.dt = dt
        self.pose = get_pose_reader()
        self.waist_height_m = .4
        self.carry_grip_deg = 15.
        self.drive = DriveTransfer(stage, self.pose)
        self.drive.grip_loaded_deg = self.carry_grip_deg
        self.pick_complete = False
        self.place = None
        self.terminal = self.success = False
        self.failure = None
        self.phase = 'start'
        self.elapsed = self.settle_time = 0.
        self.rest_position = None
        self.release_xy = None
        self.release_corner_error = self.release_xy_shift = 0.
        self.waist_range = [math.inf, -math.inf]
        self.spine = UsdPhysics.Joint(stage.GetPrimAtPath(ROOT + '/joints/franka_spine_vertical_joint'))
        self.spine_par = self.spine.GetBody0Rel().GetTargets()[0]
        self.spine_child = self.spine.GetBody1Rel().GetTargets()[0]
        self.parent_offset = Gf.Vec3d(self.spine.GetLocalPos0Attr().Get())
        self.child_offset = Gf.Vec3d(self.spine.GetLocalPos1Attr().Get())
        self.parent_axis_rotation = Gf.Quatd(self.spine.GetLocalRot0Attr().Get())
        self.spine_target = stage.GetPrimAtPath(self.spine.GetPath()).GetAttribute('drive:linear:physics:targetPosition')
        authored_height = self.spine_target.Get()
        if abs(authored_height - self.waist_height_m) > .0001:
            raise ValueError(f'The scene waist target is {authored_height:.3f} m, expected {self.waist_height_m:.3f} m.')
        xforms = UsdGeom.XformCache()
        self.to_shelf = xforms.GetLocalToWorldTransform(stage.GetPrimAtPath(SHELF)).GetInverse()
        self.source_y = xforms.GetLocalToWorldTransform(stage.GetPrimAtPath(SOURCE)).ExtractTranslation()[1]
        self.target_y = self.to_shelf.GetInverse().ExtractTranslation()[1]
        base, _ = self.pose(ROOT+'/base_link')
        box, _ = self.pose(BOX)
        self.initial_base_xy = tuple(base[:2])
        self.start_distance = abs(base[1]-self.source_y)
        expected_base_x = -4.0 + self.spawn.get("base", {}).get("lateral_cm", 0.0) / 100
        if not (.82 < box[2] < .88 and abs(base[0] - expected_base_x) <= .05
                and abs(self.target_y + 4.4) <= .03):
            raise ValueError('The transfer requires the opposed shelves and the blue bin at the second deck.')
        box_depth_offset = self.spawn["box"]["depth_cm"] / 100
        if abs(box[1] - self.source_y - box_depth_offset) > .09 or abs(box[2] - .821096474) > .004:
            raise ValueError('The blue bin must rest on the second level of the source shelf.')
        self.pick = SourcePick(stage, self.pose)
        self.retarget = retarget_pickup(self.pick, self.waist_height_m)
        self.pick.finish_extraction = self.drive.finish_extraction
        self.pickup_contacts = PickupContacts(SOURCE)

    def waist(self):
        parent, qp = self.pose(self.spine_par)
        child, qc = self.pose(self.spine_child)
        q = rotation(qp)
        delta = Gf.Vec3d(*child) + rotation(qc).Transform(self.child_offset) - Gf.Vec3d(*parent) - q.Transform(self.parent_offset)
        return (q*self.parent_axis_rotation).GetInverse().Transform(delta)[2]

    def shelf_corners(self, center, q):
        return [self.to_shelf.Transform(center + q.Transform(Gf.Vec3d(x,y,0)))
                for x in (-.30,.30) for y in (-.20,.20)]

    def check_release(self):
        box, qb = self.pose(BOX)
        if self.release_xy is None:
            self.release_xy = box[:2]
        corners = self.shelf_corners(Gf.Vec3d(*box), rotation(qb))
        error = max(abs(p[2] - DECK_ABOVE_RACK_ORIGIN) for p in corners)
        self.release_corner_error = max(self.release_corner_error, error)
        self.release_xy_shift = max(self.release_xy_shift, math.dist(box[:2], self.release_xy))
        if self.release_corner_error > .008 or self.release_xy_shift > .015:
            raise RuntimeError(f'Box moved during release: deck error {self.release_corner_error:.4f} m, '
                               f'planar shift {self.release_xy_shift:.4f} m.')

    def validate_placement(self):
        box, qb = self.pose(BOX)
        q = rotation(qb)
        center = Gf.Vec3d(*box)
        corners = self.shelf_corners(center, q)
        if any(abs(v[0])>.90 or abs(v[1])>.304 or abs(v[2]-DECK_ABOVE_RACK_ORIGIN)>.007 for v in corners):
            raise RuntimeError('The footprint of the settled box is outside the second shelf.')
        for side in SIDES:
            for finger in SIDES:
                path = f'{gripper(side)}/gelsight_mini_gelpad_{side}_{finger}finger'
                finger_pos, _ = self.pose(path)
                local = q.GetInverse().Transform(Gf.Vec3d(*finger_pos)-center)
                distance = math.sqrt(max(abs(local[0])-.30,0)**2 + max(abs(local[1])-.20,0)**2 +
                                     max(-local[2],local[2]-.175,0)**2)
                if distance < .08:
                    raise RuntimeError('A fingertip has not cleared the placed box.')
        if self.rest_position is None:
            self.rest_position = box
        if math.dist(box,self.rest_position)>.003:
            raise RuntimeError('Box moved after the hands withdrew.')
        self.settle_time += self.dt
        if self.settle_time >= 1.0:
            self.success = self.terminal = True
            self.stop_base()

    def stop_base(self):
        self.drive.command[:] = [0., 0., 0.]
        for index in (1,3):
            motor = self.stage.GetPrimAtPath(f'{ROOT}/joints/tmrv0_2_joint_{index}')
            UsdPhysics.DriveAPI.Get(motor,'angular').GetTargetVelocityAttr().Set(0.)

    def step(self):
        if self.terminal:
            return
        self.elapsed += self.dt
        try:
            waist=self.waist()
            self.waist_range=[min(self.waist_range[0],waist),max(self.waist_range[1],waist)]
            if abs(waist-self.waist_height_m)>.005 or self.pose(BOX)[0][2]<.74:
                raise RuntimeError('Waist or box left the working height range.')
            if self.elapsed > 200.:
                raise RuntimeError('Transfer timed out in '+self.phase)
            if not self.pick_complete:
                self.pick_complete = self.pick.step(self.dt)
                phase = self.pick.phase
                if phase == 'pick_extract' and self.phase != phase:
                    contacts = self.pickup_contacts.report()
                    if not (contacts['pick_close']['both_hands_same_step'] and
                            contacts['pick_lift']['all_four_pads_same_step']):
                        raise RuntimeError('Pickup lacked a bilateral close or four-pad support before extraction.')
                if self.pick_complete:
                    if any(self.pickup_contacts.report()['pick_extract'].values()):
                        raise RuntimeError('Bin or gripper contacted the source shelf during extraction.')
                    self.drive = DriveTransfer(self.stage, self.pose, profile="settled_turn",
                                               initial_base_xy=self.initial_base_xy)
                    self.drive.grip_loaded_deg = self.carry_grip_deg
                    self.drive.goal_yaw = self.retarget["initial_base_yaw_rad"] + math.pi
            elif self.drive.step(self.dt):
                if self.place is None:
                    self.place = PlaceTransfer(self.stage, self.pose)
                complete = self.place.step(self.dt)
                phase = self.place.phase
                if complete:
                    phase='verify_support'
                    self.validate_placement()
            else:
                phase = self.drive.phase
            if phase == 'open' or self.release_xy is not None:
                self.check_release()
            if self.success:
                phase='done'
            if phase!=self.phase:
                print(f'[SHELF TRANSFER] {self.elapsed:.2f}s {phase}',flush=True)
            self.phase=phase
            self.pickup_contacts.begin_step(phase)
        except Exception as exc:
            self.fail(str(exc))

    def fail(self, message):
        self.pickup_contacts.begin_step(None)
        self.failure = message
        self.success = False
        self.terminal = True
        self.stop_base()
        print(f'[SHELF TRANSFER] {self.phase} stopped: {message}', flush=True)

    def report(self):
        p, _ = self.pose(BOX)
        base, _ = self.pose(ROOT+'/base_link')
        return dict(warehouse_spawn=self.spawn, pickup_retarget=self.retarget,
                    measured_extraction_m=float(self.pick.extracted_m),
                    peak_lift_m=float(self.pick.lift_z-self.pick.source[2]),
                    pickup_contacts=self.pickup_contacts.report(),
                    **self.drive.turn_metrics(), success=self.success,failure=self.failure,phase=self.phase,elapsed_sim_s=self.elapsed,
                    pick_from_shelf=True,reference_side="left",source_pick_complete=self.pick_complete,
                    waist_target_m=self.waist_height_m,
                    waist_min_max_m=self.waist_range if self.elapsed else None,box_origin_world_m=p,
                    max_box_bottom_error_after_open_m=self.release_corner_error,
                    max_box_planar_shift_after_open_m=self.release_xy_shift,
                    initial_distance_to_rack_center_m=self.start_distance,
                    final_distance_to_rack_center_m=abs(self.target_y-base[1]))

    def close(self):
        self.pickup_contacts.close()
        self.stop_base()
