"""Bind the door leaf and handle already joined to the door frame."""
from isaaclab.assets import AssetBaseCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass

from .robot import ROBOT_CFG

GATE = "/World/model_door001_vali_gate_welded"


@configclass
class DoorSceneCfg(InteractiveSceneCfg):
    robot = ROBOT_CFG.copy()
    leaf = AssetBaseCfg(prim_path=GATE + "/E_leaf_2", spawn=None)
    handle = AssetBaseCfg(prim_path=GATE + "/E_handle_4", spawn=None)
