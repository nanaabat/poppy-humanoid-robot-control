"""The sine-wave dance from ``pypot_humanoid_robot_control.ipynb``.

The original notebook commanded four joints with one expression::

    amp * sin(2 * 3.14 * freq * t)

with ``amp = 30`` degrees and ``freq = 0.5`` Hz, for 10 seconds. It sampled
the clock once per pass and slept 40 ms after each joint write, so the four
joints stay in phase. This module uses ``math.pi`` in place of ``3.14``.
"""

from __future__ import annotations

import math
import time
from typing import Any

MOTORS = ("head_z", "l_hip_z", "l_shoulder_y", "r_shoulder_y")

AMP_DEG = 30.0
FREQ_HZ = 0.5
DURATION_S = 10.0
PAUSE_S = 0.04


def goal_degrees(t: float, amp: float = AMP_DEG, freq: float = FREQ_HZ) -> float:
    """Joint target, in degrees, shared by every motor in :data:`MOTORS`."""
    return amp * math.sin(2.0 * math.pi * freq * t)


def connect(simulator: str = "dummy") -> Any:
    """Open a Poppy Humanoid.

    ``dummy`` is pypot's in-process controller (no CoppeliaSim). ``vrep`` is
    the legacy remote API name pypot still uses for CoppeliaSim on port 19997.
    """
    from pypot.creatures import PoppyHumanoid

    return PoppyHumanoid(simulator=simulator)


def run_dance(
    robot: Any,
    seconds: float = DURATION_S,
    amp: float = AMP_DEG,
    freq: float = FREQ_HZ,
    pause: float = PAUSE_S,
) -> list[dict[str, Any]]:
    """Play the notebook dance on an already connected robot.

    Returns one sample per pass: the time since the start, the commanded
    angle, and each motor's ``present_position`` after the four writes.
    """
    missing = [name for name in MOTORS if not hasattr(robot, name)]
    if missing:
        raise AttributeError(f"robot has no dance motor(s): {', '.join(missing)}")

    samples: list[dict[str, Any]] = []
    started = time.time()
    while True:
        t = time.time() - started
        if t > seconds:
            break
        target = goal_degrees(t, amp=amp, freq=freq)
        for name in MOTORS:
            getattr(robot, name).goal_position = target
            if pause:
                time.sleep(pause)
        samples.append(
            {
                "t": t,
                "target": target,
                "present": {
                    name: float(getattr(robot, name).present_position) for name in MOTORS
                },
            }
        )
    return samples


def tracking_error(samples: list[dict[str, Any]]) -> dict[str, float]:
    """Median absolute error, in degrees, between command and present position."""
    if not samples:
        return {name: float("nan") for name in MOTORS}
    errors: dict[str, float] = {}
    for name in MOTORS:
        deltas = sorted(abs(sample["present"][name] - sample["target"]) for sample in samples)
        mid = len(deltas) // 2
        if len(deltas) % 2:
            errors[name] = deltas[mid]
        else:
            errors[name] = 0.5 * (deltas[mid - 1] + deltas[mid])
    return errors
