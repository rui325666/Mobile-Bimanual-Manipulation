"""Bind a movable bin between two static shelves."""
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass

from .robot import ROBOT_CFG


@configclass
class WarehouseSceneCfg(InteractiveSceneCfg):
    robot = ROBOT_CFG.copy()
    left_shelf = AssetBaseCfg(prim_path="/World/HeavyDutySteelShelving_Left", spawn=None)
    right_shelf = AssetBaseCfg(prim_path="/World/HeavyDutySteelShelving_Right", spawn=None)
    box = RigidObjectCfg(prim_path="/World/LogisticBox_01", spawn=None)
