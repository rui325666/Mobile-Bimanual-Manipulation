"""Sample live state, targets, wrist reactions, pad contacts and optional RGB."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .controllers.rmpflow import TCP_OFFSET_M, tcp_poses
from .episode import SIDES, PADS
from .scenes.robot import ARMS, GRIPPERS, LIFT, ROOT

RGB = {
    "head": "zedmini/zed_mini_camera_link/zed_mini_left_camera_frame/head_Camera",
    "left": "left_d405_camera_with_mount/d405_camera_link/left_Camera",
    "right": "right_d405_camera_with_mount/d405_camera_link/right_Camera",
}


def add_rgb(cfg, kitchen):
    from isaaclab.sensors import CameraCfg
    for key, path in RGB.items():
        if kitchen and key == "head":
            path += "_square"
        sensor = CameraCfg(prim_path=f"{ROOT}/{path}", spawn=None, width=256, height=256,
                           data_types=["rgb"], update_period=0.)
        setattr(cfg, "rgb_" + key, sensor)


def read_rgb(scene):
    frames = {}
    for key in RGB:
        camera = scene["rgb_" + key]
        camera.update(0., force_recompute=True)
        rgb = camera.data.output["rgb"][0, ..., :3].cpu().numpy().copy()
        if rgb.shape != (256, 256, 3) or rgb.dtype != np.uint8:
            raise RuntimeError(f"Unexpected RGB camera format for {key}")
        frames["rgb/" + key] = rgb
    return frames


def add_contacts(cfg, stage, *, prepared=False):
    from isaaclab.sensors import ContactSensorCfg
    from isaaclab.sim import activate_contact_sensors
    from .tactile.gelsight import _paths
    for key in PADS:
        path = _paths(key)[1]
        # Automatic tasks already prepared all pad reports. Calling the Lab
        # helper on them would also change the rigid bodies' sleep thresholds.
        if not prepared:
            activate_contact_sensors(path, stage=stage)
        setattr(cfg, "force_" + key, ContactSensorCfg(prim_path=path, update_period=0.))


def _frames(stage, side):
    """Read parent->joint->child frames once for joint-command forward kinematics."""
    frames = []
    for i in range(1, 9):
        joint = stage.GetPrimAtPath(f"{ROOT}/joints/{side}_fr3v2_joint{i}")
        if i < 8 and joint.GetAttribute("physics:axis").Get() != "Z":
            raise ValueError("Expected a Z-axis FR3 revolute joint")
        pair = []
        for j in (0, 1):
            pos = joint.GetAttribute(f"physics:localPos{j}").Get()
            q = joint.GetAttribute(f"physics:localRot{j}").Get()
            pair.append((np.array(pos), Rotation.from_quat([*q.GetImaginary(), q.GetReal()])))
        frames.append(pair)
    return frames


def forward_kinematics(mount, frames, q):
    pos = mount[:3].astype(float)
    rot = Rotation.from_quat(mount[[4, 5, 6, 3]])
    for ((p0, r0), (p1, r1)), angle in zip(frames, [*q, 0.]):  # fixed joint 8
        pos += rot.apply(p0)
        rot = rot * r0 * Rotation.from_rotvec([0, 0, angle]) * r1.inv()
        pos -= rot.apply(p1)
    return np.r_[pos + rot.apply([0, 0, TCP_OFFSET_M]), rot.as_quat()]


def planar(robot):
    root = robot.data.root_link_pose_w[0].cpu().numpy()
    yaw = Rotation.from_quat(root[[4, 5, 6, 3]]).as_euler("xyz")[2]
    return np.array([*root[:2], yaw])


class Sampler:
    def __init__(self, scene):
        self.scene = scene
        r = scene["robot"]
        self.ids = [r.joint_names.index(name) for name in ARMS + [LIFT] + GRIPPERS]
        self.wrists = [r.body_names.index(f"{s}_fr3v2_link7") for s in SIDES]
        self.mounts = [r.body_names.index(f"{s}_fr3v2_link0") for s in SIDES]
        self.initial = planar(r)
        self.frames = [_frames(scene.stage, side) for side in SIDES]

    def save(self, episode, step, images, controller=None, twist=(0., 0., 0.)):
        robot = self.scene["robot"]
        data = robot.data
        q = data.joint_pos[0, self.ids].cpu().numpy()
        base = planar(robot) - self.initial
        base[2] = math.remainder(base[2], math.tau)
        velocity = [*data.root_link_lin_vel_b[0, :2].tolist(), float(data.root_link_ang_vel_b[0, 2])]
        wrists = data.body_incoming_joint_wrench_b[0, self.wrists].cpu().numpy()
        loads = [float(self.scene["force_" + pad].data.net_forces_w.norm()) for pad in PADS]
        state = np.r_[q[:15], tcp_poses(robot).ravel(), q[15:], base, velocity, wrists.ravel(), loads]

        if episode.meta["control"] == "auto":
            # These controllers write USD/DC drives directly, outside the Lab cache.
            view = robot.root_physx_view
            target = view.get_dof_position_targets()[0].cpu().numpy()
            speeds = view.get_dof_velocity_targets()[0].cpu().numpy()
        else:
            target = data.joint_pos_target[0].cpu().numpy()
            speeds = data.joint_vel_target[0].cpu().numpy()
        if controller is None:
            mounts = data.body_link_pose_w[0, self.mounts].cpu().numpy()
            arms = target[self.ids[:14]].reshape(2, 7)
            tcp = np.stack([forward_kinematics(*fields) for fields in zip(mounts, self.frames, arms)])
        else:
            tcp = controller.targets
        action = np.r_[tcp.ravel(), target[self.ids[15:]], twist, target[self.ids[14]]]
        episode.append(step, state, action, target, speeds, images)
