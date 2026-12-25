"""Rotate the right wrist and close the right gripper, then return."""
import math


def targets(phase):
    return {"right_fr3v2_joint7": -0.24 * phase,
            "right_right_finger_joint": math.radians(15) * phase}


if __name__ == "__main__":
    from ..launch import main
    main("door")
