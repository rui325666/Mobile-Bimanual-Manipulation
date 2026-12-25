"""Mobile FR3 Duo on a composed stage. Isaac Lab uses radians and metres."""

import math

from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

from ..view_stage import ROOT

SIDES = ("left", "right")
ARMS = [f"{side}_fr3v2_joint{i}" for side in SIDES for i in range(1, 8)]
GRIPPERS = [f"{side}_right_finger_joint" for side in SIDES]
LIFT = "franka_spine_vertical_joint"
# The bare robot authors zero for J4 and J6, which violates their FR3 limits.
# Use the closed dishwasher's ready pose if an arm has no authored configuration.
READY = (0.0, -0.4, 0.0, -1.55, 0.0, 1.35, 0.0)

ROBOT_CFG = ArticulationCfg(
    prim_path=ROOT,
    articulation_root_prim_path="/base_link",
    spawn=None,
    init_state=ArticulationCfg.InitialStateCfg(joint_pos=dict(zip(ARMS, READY * 2))),
    # None inherits the USD gains, including passive joints with zero stiffness.
    actuators={"usd": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=None, damping=None)},
)


def configure_pose(stage, cfg):
    """Preserve the scene's lift, fingers and authored arm poses before sim.reset()."""
    from pxr import Usd

    positions = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROOT)):
        name = prim.GetName()
        if name not in ARMS + GRIPPERS + [LIFT]:
            continue
        axis = "linear" if name == LIFT else "angular"
        value = prim.GetAttribute(f"state:{axis}:physics:position").Get()
        if value is None:
            raise ValueError(f"Missing initial position for {name}")
        positions[name] = value if name == LIFT else math.radians(value)
    if set(positions) != set(ARMS + GRIPPERS + [LIFT]):
        raise ValueError("Incomplete arm, gripper or lift configuration")
    for start in (0, 7):
        arm = ARMS[start:start + 7]
        if all(positions[name] == 0 for name in arm):
            for name, q in zip(arm, READY):
                positions[name] = q
                joint = stage.GetPrimAtPath(f"{ROOT}/joints/{name}")
                joint.GetAttribute("state:angular:physics:position").Set(math.degrees(q))
                joint.GetAttribute("drive:angular:physics:targetPosition").Set(math.degrees(q))
    cfg.robot.init_state.joint_pos = positions


def initialize_targets(robot):
    """Start with the live passive state and override only the commanded joints."""
    if robot.num_joints != 36 or robot.num_instances != 1:
        raise RuntimeError(f"Expected one 36-DOF robot, got {robot.num_instances} x {robot.num_joints}")
    ids = robot.find_joints(ARMS + GRIPPERS + [LIFT], preserve_order=True)[0]
    target = robot.data.joint_pos.clone()
    target[:, ids] = robot.data.default_joint_pos[:, ids]
    robot.set_joint_position_target(target)
