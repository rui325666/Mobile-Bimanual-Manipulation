"""Single-environment Isaac Lab tutorial loop for three composed USD stages."""
import math
from contextlib import ExitStack

import numpy as np
import omni.usd
import torch
from isaaclab.scene import InteractiveScene
from isaaclab.sim import SimulationCfg, SimulationContext
from isaacsim.core.simulation_manager import SimulationManager

from .demos import door, kitchen, warehouse
from .scenes.door import DoorSceneCfg
from .scenes.kitchen import KitchenSceneCfg
from .scenes.robot import configure_pose, initialize_targets
from .scenes.warehouse import WarehouseSceneCfg
from .view_stage import VIEWS, prepare_stage

TASKS = {
    "door": (DoorSceneCfg, door.targets, ("leaf", "handle")),
    "warehouse": (WarehouseSceneCfg, warehouse.targets, ("left_shelf", "right_shelf", "box")),
    "kitchen": (KitchenSceneCfg, kitchen.targets, ("door", "rack", "plate")),
}


def build(args):
    context = omni.usd.get_context()
    if not context.open_stage(str(args.usd)):
        raise RuntimeError(f"Cannot open {args.usd}")
    stage = context.get_stage()
    prepare_stage(stage, args.scene)  # Session layer only. Do not run old ROS graphs.
    automatic = prepared = None
    if args.control == "auto":
        from .automatic import load_task
        from .automatic.pads import restore_pad_order, restore_pad_precision
        restore_pad_order(stage)
        restore_pad_precision(stage)
        automatic = load_task(args.task)
        prepared = automatic.prepare(stage)
    physics = "/World/PhysicsScene" if args.task == "warehouse" else "/physicsScene"
    kitchen_cycle = bool(automatic and args.task == "kitchen")
    config = SimulationCfg(dt=1/60, device="cpu", use_fabric=False, physics_prim_path=physics,
                           enable_scene_query_support=kitchen_cycle)
    if kitchen_cycle:
        automatic.configure_render(config.render)
    sim = SimulationContext(config)
    if automatic:
        import carb.settings
        carb.settings.get_settings().set_bool("/physics/disableContactProcessing", False)
    SimulationManager.enable_fabric(False)
    if kitchen_cycle and args.headless:
        automatic.prepare_viewport()
    if not args.headless:
        sim.set_camera_view(*VIEWS[args.scene])

    SceneCfg = TASKS[args.task][0]
    cfg = SceneCfg(num_envs=1, env_spacing=3.0, replicate_physics=False)
    if not automatic:
        configure_pose(stage, cfg)
    if args.tactile:
        from .tactile.gelsight import add_gelsight
        add_gelsight(cfg, probe=args.probe)
    if args.record:
        from .recording import add_contacts
        add_contacts(cfg, stage, prepared=bool(automatic))
    if args.rgb:
        from .recording import add_rgb
        add_rgb(cfg, kitchen=args.task == "kitchen")
    scene = InteractiveScene(cfg)
    sim.reset()
    scene.reset()
    # The historical controllers own the starting pose and all subsequent drives.
    if not automatic:
        initialize_targets(scene["robot"])
    return sim, scene, automatic, prepared


def observe(scene, names):
    """World pose x,y,z,qw,qx,qy,qz. A hinge can rotate without translating."""
    result = {}
    for key in names:
        if key in scene.rigid_objects:
            pose = scene[key].data.root_pose_w[0].cpu().numpy()
        else:
            pos, quat = scene[key].get_world_poses()
            pose = np.concatenate((np.asarray(pos[0]), np.asarray(quat[0])))
        if not np.isfinite(pose).all():
            raise RuntimeError(f"Non-finite {key} state")
        result[key] = pose.astype(float).round(6).tolist()
    return result


class JointDemo:
    """One out-and-back motion per two seconds, with measured travel in the report."""

    def __init__(self, robot, targets):
        self.robot = robot
        self.names = list(targets(1.0))
        self.ids = robot.find_joints(self.names, preserve_order=True)[0]
        self.start = robot.data.default_joint_pos[:, self.ids].clone()
        self.targets = targets
        self.peak = torch.zeros_like(self.start)

    def step(self, seconds):
        phase = (1 - math.cos(math.pi * seconds)) / 2
        delta = self.start.new_tensor(list(self.targets(phase).values()))
        self.robot.set_joint_position_target(self.start + delta, joint_ids=self.ids)

    def measure(self):
        travel = (self.robot.data.joint_pos[:, self.ids] - self.start).abs()
        self.peak = torch.maximum(self.peak, travel)

    def summary(self):
        return dict(zip(self.names, self.peak[0].tolist()))


def run(app, args):
    sim, scene, automatic, prepared = build(args)
    robot = scene["robot"]
    dt = sim.get_physics_dt()
    _, targets, objects = TASKS[args.task]
    initial = observe(scene, objects)
    demo = None if automatic else JointDemo(robot, targets)
    count = 0
    stats = {}
    controller = mobile = None
    if args.rgb:
        from .recording import read_rgb
    if args.tactile:
        from .tactile.gelsight import read_gelsight, indentation_mm, verify_probe
        stats["peak_mm"] = {}
    if args.control in ("rmpflow", "vr"):
        from .controllers.rmpflow import DualArmRmpFlow
        controller = DualArmRmpFlow(robot, dt)
    with ExitStack() as resources:
        task = None
        if automatic:
            task = automatic.Task(scene, prepared, dt)
            resources.callback(task.close)
        if args.control == "vr":
            from .teleop.receiver import VRReceiver
            from .controllers.mobile import MobileControl
            receiver = VRReceiver(args.vr_port)
            resources.callback(receiver.close)
            mobile = MobileControl(robot, dt)
            print(f"Waiting for VR commands on loopback UDP port {args.vr_port}", flush=True)
        if args.record:
            from .episode import Episode
            from .recording import Sampler
            sampler = Sampler(scene)
            episode = resources.enter_context(Episode(args.record, args.scene, args.control, robot.joint_names,
                                                       args.rgb, args.tactile))
            episode.file.attrs["initial_base_xy_yaw"] = sampler.initial
        start = sim.current_time_step_index
        while app.is_running() and not sim.is_stopped() and (not args.steps or count < args.steps):
            if task:
                task.step(count)
                # Door and warehouse finish before integration at a recording
                # boundary. Kitchen checks support after integration instead.
                if task.done and (count % 2 == 0 or not task.report()["success"]):
                    break
            elif args.control == "demo":
                demo.step((count + 1) * dt)
            elif args.control == "rmpflow":
                controller.step(count + 1)
            elif args.control == "vr":
                command = receiver.poll()
                if command is None:
                    controller.hold()
                else:
                    controller.step(count + 1, command)
                mobile.step(command)
            if not task:
                # A second writer would overwrite the automatic PhysX targets.
                scene.write_data_to_sim()
            sim.step(render=not args.headless or args.rgb or args.tactile)
            if sim.is_stopped():
                break
            if sim.current_time_step_index != start + count + 1:
                raise RuntimeError("Physics step did not advance exactly once")
            scene.update(dt)
            if task:
                task.after_step(count)
            else:
                demo.measure()
            count += 1
            sample = count % 2 == 0
            images = {}
            if args.rgb and (sample or count == 1):
                if args.tactile:
                    sim.render()  # flush visibility changes from the previous optical pass
                images = read_rgb(scene)
                stats["rgb_frames"] = stats.get("rgb_frames", 0) + 1
            if args.tactile and (sample or args.probe or count == 1):
                pads = read_gelsight(scene, dt)
                for key, value in indentation_mm(scene).items():
                    stats["peak_mm"][key] = max(value, stats["peak_mm"].get(key, 0.))
                stats["tactile_frames"] = stats.get("tactile_frames", 0) + 1
                images.update({"tactile/" + k: v for k, v in pads.items()})
            if args.record and sample:
                twist = task.base_command if task else (mobile.twist if mobile else (0., 0., 0.))
                sampler.save(episode, count, images, controller, twist)
            for state in (robot.data.joint_pos, robot.data.joint_vel, robot.data.root_state_w):
                if not torch.isfinite(state).all():
                    raise RuntimeError(f"Non-finite robot state at step {count}")
            if task and task.done:
                break
        if task:
            result = task.report()
            if not (task.done and result["success"] and all(result["checks"].values())):
                result["success"] = False
                result["failure"] = result.get("failure") or "Incomplete automatic experiment"
            stats["automatic"] = result
            if args.record:
                episode.file.attrs["task_success"] = result["success"]
        elif count < (args.steps or 1):
            raise RuntimeError(f"Stopped after {count} physics steps")

        if args.record:
            stats["recorded_frames"] = episode.frames
        if args.control == "vr":
            stats["vr"] = receiver.summary()
        if args.probe:
            stats["probe"] = verify_probe(scene)
        if args.control in ("rmpflow", "vr"):
            stats["rmpflow"] = controller.summary()

    return dict(**stats, scene=args.scene, control=args.control, steps=count, dt=dt, dofs=robot.num_joints,
                objects_start=initial, objects_end=observe(scene, objects), peak_displacement=demo.summary() if demo else {})
