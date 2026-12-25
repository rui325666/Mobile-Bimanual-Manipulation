"""Offline VR input tests. No Isaac Sim, ROS graph, headset or robot required."""

import json
import math
from pathlib import Path
import socket
import sys
import time
from types import SimpleNamespace as Msg
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from isaaclab_fr3_duo.teleop import receiver as vr
from isaaclab_fr3_duo.teleop.sender import synthetic

try:
    from isaaclab_fr3_duo.teleop.quest import QuestController, parse_frame
    from isaaclab_fr3_duo.teleop.ros2 import RosTargets
except ModuleNotFoundError as exc:
    if exc.name not in ("numpy", "scipy"):
        raise
    QuestController = None


class ProtocolTests(unittest.TestCase):
    def test_synthetic_mobile(self):
        self.assertEqual(synthetic(0.5)["base"], [0, 0, 0])
        for t, sign in [(0.5, 1), (1.5, -1)]:
            cmd = synthetic(t, mobile=True)
            self.assertTrue(vr.valid(cmd))
            self.assertEqual(cmd["base"], [0.03 * sign, 0, 0])
            self.assertEqual(cmd["lift"], 0.01 * sign)

    def test_limits(self):
        for value in (float("nan"), 1.1, True, "1"):
            cmd = synthetic(0)
            cmd["left"]["grip"] = value
            with self.assertRaises(ValueError):
                vr.packet(cmd)
        for key, value in (("base", [0, 0]), ("base", [0, 1, 0]), ("lift", -0.2)):
            self.assertFalse(vr.valid(synthetic(0) | {key: value}))

    def test_udp_timeout_and_stop(self):
        try:
            reader = vr.VRReceiver(port=0)
        except PermissionError:
            self.skipTest("UDP loopback disabled")
        self.addCleanup(reader.close)
        addr = (vr.LOOPBACK, reader.port)
        self.assertIsNone(reader.poll())
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(b"invalid", addr)
            sender.sendto(b"!" * (vr.MAX_PACKET + 1), addr)
            stale = json.loads(vr.packet(synthetic(0)))
            stale["t"] -= 1_000_000_000
            sender.sendto(json.dumps(stale).encode(), addr)
            self.assertIsNone(reader.poll())
            older, newer = vr.packet(synthetic(0.5)), vr.packet(synthetic(1))
            sender.sendto(newer, addr)
            sender.sendto(older, addr)
            self.assertEqual(reader.poll(), synthetic(1))
            self.assertEqual(reader.poll(), synthetic(1))
            with patch.object(vr.time, "monotonic_ns", return_value=time.monotonic_ns() + 251_000_000):
                self.assertIsNone(reader.poll())
                self.assertEqual(reader.summary()["timeouts"], 1)
            sender.sendto(vr.packet(synthetic(0.25)), addr)
            self.assertEqual(reader.poll(), synthetic(0.25))
            sender.sendto(vr.packet(None), addr)
            self.assertIsNone(reader.poll())
        self.assertEqual(reader.summary(), {"port": reader.port, "active": False, "received": 7,
                                          "accepted": 2, "stops": 1, "timeouts": 1, "rejected": 4})
        reader.close()
        self.assertIsNone(reader.poll())


def payload(z=0, pressed="LG", axes="1 0 0", second="0 1 0"):
    left = f"l:{axes} 0 {second} 0 0 0 1 {z} 0 0 0 1"
    right = "r:1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"
    return f"{left}|{right}&L,R,{pressed},leftJS 0 1,rightJS 1 -0.5,leftTrig 0,rightTrig 1"


@unittest.skipIf(QuestController is None, "Real tracking adapters require NumPy and SciPy")
class InputTests(unittest.TestCase):
    def test_quest_clutch_and_timeout(self):
        q = QuestController(0)
        start = q.update(payload(), 0)
        self.assertEqual(start["left"]["delta_m"], [0, 0, 0])
        active = q.update(payload(-0.2), 0.1)
        self.assertTrue(vr.valid(active))
        self.assertEqual(active["left"]["delta_m"], [0.2, 0, 0])
        self.assertEqual(active["right"]["grip"], 1)
        self.assertGreater(active["base"][0], 0)
        self.assertGreater(active["base"][2], 0)
        paused = q.update(payload(0.6, "RJ"), 0.2)
        self.assertEqual(paused["base"][2], 0)
        self.assertEqual(paused["lift"], -0.05)
        self.assertEqual(paused["left"], active["left"])
        self.assertEqual(q.update(payload(0.4), 0.3)["left"], active["left"])
        self.assertAlmostEqual(q.update(payload(0.3), 0.4)["left"]["delta_m"][0], 0.3)
        resumed = q.update(payload(-0.8), 1.0)
        self.assertEqual(resumed["base"], [0, 0, 0])
        self.assertAlmostEqual(resumed["left"]["delta_m"][0], 0.3)

    def test_rotation_yaw_and_bad_input(self):
        q = QuestController(90)
        q.update(payload(), 0)
        sample = q.update(payload(-0.1, axes="0 -1 0", second="1 0 0"), 0.1)
        self.assertAlmostEqual(sample["left"]["delta_m"][1], 0.1)
        self.assertAlmostEqual(sample["left"]["rotvec"][1], -math.pi/2)
        for frame in (payload("nan"), payload(axes="1 0 0", second="1 0 0"),
                      payload().replace("L,R,", "R,"), payload().replace("leftTrig 0", "leftTrig nan")):
            with self.assertRaises(ValueError):
                parse_frame(frame)

    def test_ros_legacy_topics_and_independent_expiry(self):
        r = RosTargets(0)
        def pose(x):
            return Msg(pose=Msg(position=Msg(x=x, y=0, z=0), orientation=Msg(x=0, y=0, z=0, w=1)))
        self.assertIsNone(r.sample(0))
        r.pose("left", pose(0.51), 0)
        r.velocity(Msg(linear=Msg(x=0.4, y=0), angular=Msg(z=0)), 0.01)
        r.joints(Msg(name=["franka_spine_vertical_joint"], position=[0.2]), 0.1)
        r.joints(Msg(name=["franka_spine_vertical_joint", "right_right_finger_joint"],
                     position=[0.205, math.radians(11)]), 0.2)
        self.assertAlmostEqual(r.sample(0.21)["lift"], 0.05)
        self.assertAlmostEqual(r.sample(0.21)["right"]["grip"], 0.5)
        self.assertAlmostEqual(r.sample(0.21)["base"][0], 0.4)
        r.pose("left", pose(0.56), 0.32)
        self.assertAlmostEqual(r.sample(0.32)["left"]["delta_m"][0], 0.05)
        self.assertEqual(r.sample(0.32)["base"], [0, 0, 0])
        self.assertEqual(r.sample(0.32)["lift"], 0)
        self.assertIsNone(r.sample(0.6))


if __name__ == "__main__":
    unittest.main()
