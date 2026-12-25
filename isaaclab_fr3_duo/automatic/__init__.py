"""Closed-loop task controllers for the three InteractiveSceneCfg classes."""
from importlib import import_module

# Physical step limits, separate from the controllers' own timeouts.
STEP_LIMIT = {"door": 10802, "warehouse": 12002, "kitchen": 9000}


def load_task(name):
    if name not in STEP_LIMIT:
        raise ValueError(name)
    return import_module(f".{name}.task", __name__)
