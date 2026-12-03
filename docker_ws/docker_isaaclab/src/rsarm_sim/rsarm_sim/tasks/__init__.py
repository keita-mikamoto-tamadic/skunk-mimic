"""Gym tasks of rsarm_sim. Importing this package registers them.

The tasks and how to register them with Isaac Lab's RL CLI: rsarm_sim.md「タスク」.
"""

from . import il_push, push  # noqa: F401  (registers the tasks)


def register() -> None:
    """--external_callback target: the tasks are registered by importing this package."""
