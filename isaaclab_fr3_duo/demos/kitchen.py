"""Move the left (dishwasher-side) wrist and gripper, then return."""
import math


def targets(phase):
    return {"left_fr3v2_joint7": 0.20 * phase,
            "left_right_finger_joint": math.radians(10) * phase}


if __name__ == "__main__":
    from ..launch import main
    main("kitchen")
