"""Dance a Poppy humanoid from the notebook, with or without CoppeliaSim."""

from poppy_dance.motion import (
    AMP_DEG,
    DURATION_S,
    FREQ_HZ,
    MOTORS,
    connect,
    goal_degrees,
    run_dance,
    tracking_error,
)
from poppy_dance.skeleton import joint_positions, render_gif, render_still

__all__ = [
    "AMP_DEG",
    "DURATION_S",
    "FREQ_HZ",
    "MOTORS",
    "connect",
    "goal_degrees",
    "joint_positions",
    "render_gif",
    "render_still",
    "run_dance",
    "tracking_error",
]
