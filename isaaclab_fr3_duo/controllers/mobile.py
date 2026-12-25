"""VR gripper, lift and steering targets. The two FR3 arms belong to RMPflow."""
import math

from ..scenes.robot import GRIPPERS, LIFT, SIDES

MODULE_XY = ((0.30, -0.20), (-0.30, 0.20))
RADIUS = 0.05


def wheel_target(vx, vy, current):
    """Choose the shorter steering turn, reversing the roller when appropriate."""
    delta = math.remainder(math.atan2(vy, vx) - current, math.tau)
    speed = math.hypot(vx, vy)
    if abs(delta) > math.pi / 2:
        delta -= math.copysign(math.pi, delta)
        speed = -speed
    return current + delta, speed * max(0, math.cos(delta)) / RADIUS


class MobileControl:
    def __init__(self, robot, dt):
        self.robot, self.dt = robot, dt
        self.ids = robot.find_joints(GRIPPERS + [LIFT], preserve_order=True)[0]
        self.steer = [robot.joint_names.index(f"tmrv0_2_joint_{i}") for i in (0, 2)]
        self.rollers = [robot.joint_names.index(f"tmrv0_2_joint_{i}") for i in (1, 3)]
        self.lift = float(robot.data.joint_pos[0, self.ids[2]])
        self.twist = (0., 0., 0.)

    def step(self, command):
        robot = self.robot
        if command is not None:
            self.lift = min(0.85, max(0., self.lift + self.dt * command["lift"]))
            angles = [math.radians(22) * command[side]["grip"] for side in SIDES]
            target = robot.data.joint_pos.new_tensor([angles + [self.lift]])
            robot.set_joint_position_target(target, joint_ids=self.ids)

        # A lost packet stream must never keep driving the wheels.
        self.twist = command["base"] if command else (0., 0., 0.)
        vx, vy, wz = self.twist
        rates = []
        for i, (x, y) in zip(self.steer, MODULE_XY):
            a, b = vx - y * wz, vy + x * wz
            speed = 0.
            if math.hypot(a, b) > 0.005:
                angle, speed = wheel_target(a, b, float(robot.data.joint_pos[0, i]))
                robot.set_joint_position_target(robot.data.joint_pos.new_tensor([[angle]]), joint_ids=[i])
            rates.append(speed)
        robot.set_joint_velocity_target(robot.data.joint_pos.new_tensor([rates]), joint_ids=self.rollers)
