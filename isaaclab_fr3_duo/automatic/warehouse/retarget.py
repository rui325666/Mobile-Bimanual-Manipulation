"""Adapt the demonstrated wrists together to the measured planar source-bin pose."""
import math
from pathlib import Path

import numpy as np

from .drive import wrap, yaw
from .place import Arm, BOX, ROOT, SIDES, smooth


# Measured in the base_link frame at the beginning of the calibrated source takes.
# The box prim origin is on its bottom face. All five presets share this XY and yaw.
REFERENCE_BOX_XY = np.array([1.40955, -.002])
REFERENCE_BOX_YAW = math.radians(-90.1357)


def planar_rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def retarget_pickup(pick, waist):
    base, base_quat = pick.pose(ROOT + '/base_link')
    box, box_quat = pick.pose(BOX)
    heading = yaw(base_quat)
    box_xy = planar_rotation(-heading) @ (np.asarray(box[:2]) - base[:2])
    delta_xy = box_xy - REFERENCE_BOX_XY
    delta_yaw = wrap(yaw(box_quat) - heading - REFERENCE_BOX_YAW)
    with np.load(Path(__file__).with_name('arm_model.npz')) as model:
        arms = {side: Arm(model, side, waist_height_m=waist) for side in SIDES}

    # The demonstrated pair is mirrored first. The asymmetric correction required
    # by an off-centre box must then be solved separately for each physical wrist.
    for phase in pick.path:
        samples = pick.samples[phase]
        if pick.mirror:
            samples = np.stack([samples[:, SIDES.index(pick.mirror.reference)] *
                                (1 if side == pick.mirror.reference else pick.mirror.joint_signs)
                                for side in SIDES], axis=1)
        adapted = samples.copy()
        if phase not in ('pick_settle', 'pick_move_front', 'pick_pregrasp', 'pick_hold'):
            previous_delta = np.zeros((2, 7))
            for index, pair in enumerate(samples):
                u = index / max(1, len(samples) - 1)
                # Once the box clears the shelf, return smoothly to the symmetric
                # carry posture, preserving the rigid transform between both wrists.
                weight = 1. - smooth((u - .35) / .50) if phase == 'pick_extract' else 1.
                if weight <= 0:
                    continue
                rotation = np.eye(3)
                rotation[:2, :2] = planar_rotation(weight * delta_yaw)
                for arm_index, (side, q) in enumerate(zip(SIDES, pair)):
                    arm = arms[side]
                    pos, ori, _ = arm.fk(q)
                    target = pos.copy()
                    target[:2] = (REFERENCE_BOX_XY + weight * delta_xy +
                                  rotation[:2, :2] @ (pos[:2] - REFERENCE_BOX_XY))
                    try:
                        adapted[index, arm_index] = arm.solve(
                            q + previous_delta[arm_index], target, rotation @ ori, 0., branch=q)
                    except ValueError as exc:
                        raise ValueError(f'Randomized pickup unreachable at {phase}[{index}] {side}: {exc}') from exc
                    previous_delta[arm_index] = adapted[index, arm_index] - q
        pick.samples[phase] = adapted
    pick.samples['pick_pregrasp'] = np.stack([pick.samples['pick_move_front'][-1], pick.samples['pick_approach'][0]])
    pick.samples['pick_hold'] = pick.samples['pick_extract'][-1:]
    pick.mirror = None
    return dict(box_in_base_xy_m=box_xy.tolist(), correction_xy_m=delta_xy.tolist(),
                correction_yaw_deg=math.degrees(delta_yaw), initial_base_yaw_rad=heading)
