"""Optional ROS 2 input adapter. Subscribe to legacy topics without publishing commands."""

import math
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .receiver import BASE_LIMITS, LIFT_LIMIT, TIMEOUT, valid
from .tracking import Hand


class RosTargets:
    def __init__(self, yaw_deg):
        axes = Rotation.from_euler("z", yaw_deg, degrees=True)
        self.hands = {side: Hand(axes) for side in ("left", "right")}
        self.base = [0.0] * 3
        self.lift = 0.0
        self.height = None
        self.latest = self.base_time = self.lift_time = -math.inf

    def pose(self, side, msg, now):
        p, q = msg.pose.position, msg.pose.orientation
        xyz, quat = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
        if not all(map(math.isfinite, xyz)) or not 0.98 <= math.hypot(*quat) <= 1.02:
            return
        # The original endpoint publishes the current TCP on first engagement.
        self.hands[side].track(xyz, Rotation.from_quat(quat))
        self.latest = now

    def velocity(self, msg, now):
        velocity = [msg.linear.x, msg.linear.y, msg.angular.z]
        if all(map(math.isfinite, velocity)):
            self.base = np.clip(velocity, np.negative(BASE_LIMITS), BASE_LIMITS).tolist()
            self.base_time = self.latest = now

    def joints(self, msg, now):
        for name, pos in zip(msg.name, msg.position):
            if not math.isfinite(pos):
                continue
            if name == "franka_spine_vertical_joint" and 0 <= pos <= 0.85:
                # The old sender streams absolute heights. Never interpret metres as m/s.
                dt = now - self.lift_time
                speed = (pos - self.height) / dt if 0 < dt < TIMEOUT else 0.0
                self.lift = min(LIFT_LIMIT, max(-LIFT_LIMIT, speed))
                self.height, self.lift_time = pos, now
            elif name in ("left_right_finger_joint", "right_right_finger_joint"):
                self.hands[name.split("_")[0]].grip = min(1.0, max(0.0, pos / math.radians(22)))
            else:
                continue
            self.latest = now

    def sample(self, now):
        if now - self.latest >= TIMEOUT:
            return None
        command = {name: hand.command() for name, hand in self.hands.items()}
        # Pose traffic must not keep a disconnected joystick or lift moving.
        command["base"] = self.base if now - self.base_time < TIMEOUT else [0.0] * 3
        command["lift"] = self.lift if now - self.lift_time < 0.08 else 0.0
        return command if valid(command) else None


def stream(send, end, yaw_deg):
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from sensor_msgs.msg import JointState

    rclpy.init(args=[])
    node = rclpy.create_node("fr3_duo_vr_input", enable_rosout=False, start_parameter_services=False)
    inputs = RosTargets(yaw_deg)
    try:
        for side in inputs.hands:
            node.create_subscription(PoseStamped, f"/vr/{side}_target",
                                     lambda msg, arm=side: inputs.pose(arm, msg, time.monotonic()), 1)
        node.create_subscription(Twist, "/cmd_vel", lambda msg: inputs.velocity(msg, time.monotonic()), 1)
        node.create_subscription(JointState, "/joint_command", lambda msg: inputs.joints(msg, time.monotonic()), 8)
        active = False
        next_send = 0.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            if now < next_send:
                continue
            command = inputs.sample(now)
            if active or command is not None:
                send(command)
            active = command is not None
            next_send = now + 1 / 60
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
