"""Close both grippers and raise the lift by 4 cm, then return."""
import math


def targets(phase):
    return {"left_right_finger_joint": math.radians(12) * phase,
            "right_right_finger_joint": math.radians(12) * phase,
            "franka_spine_vertical_joint": 0.04 * phase}


if __name__ == "__main__":
    from ..launch import main
    main("warehouse")
