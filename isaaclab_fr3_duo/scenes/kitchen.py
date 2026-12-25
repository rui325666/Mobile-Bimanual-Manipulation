"""Bind the dishwasher mechanism and the independent plate."""
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass

from .robot import ROBOT_CFG

MACHINE = "/World/Kitchen/Dishwasher054_01"


@configclass
class KitchenSceneCfg(InteractiveSceneCfg):
    robot = ROBOT_CFG.copy()
    door = AssetBaseCfg(prim_path=MACHINE + "/Dishwasher054_Door001", spawn=None)
    rack = AssetBaseCfg(prim_path=MACHINE + "/Dishwasher054_Container001", spawn=None)
    plate = RigidObjectCfg(prim_path="/World/TaskAssets/Plate01/Kitchen_Disk001_01", spawn=None)
