"""Play the notebook dance on a dummy Poppy, and write a GIF of it.

Examples::

    python -m poppy_dance
    python -m poppy_dance --simulator vrep --seconds 10
    python -m poppy_dance --gif-only --gif media/poppy-dance.gif
"""

from __future__ import annotations

import argparse
import sys

from poppy_dance.motion import AMP_DEG, DURATION_S, FREQ_HZ, MOTORS, connect, run_dance, tracking_error
from poppy_dance.skeleton import render_gif


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Play the Poppy humanoid notebook dance.")
    parser.add_argument(
        "--simulator",
        choices=("dummy", "vrep"),
        default="dummy",
        help="pypot backend. 'vrep' is CoppeliaSim on port 19997 (default: dummy).",
    )
    parser.add_argument("--seconds", type=float, default=DURATION_S, help="How long to command the robot.")
    parser.add_argument("--amp", type=float, default=AMP_DEG, help="Sine amplitude in degrees.")
    parser.add_argument("--freq", type=float, default=FREQ_HZ, help="Sine frequency in Hz.")
    parser.add_argument(
        "--gif",
        default="media/poppy-dance.gif",
        help="Where to write the skeleton GIF. Pass an empty string to skip it.",
    )
    parser.add_argument(
        "--gif-only",
        action="store_true",
        help="Draw the GIF from the commanded angles and do not open a robot.",
    )
    parser.add_argument("--gif-seconds", type=float, default=4.0, help="Length of the GIF loop.")
    parser.add_argument("--fps", type=int, default=12, help="GIF frame rate.")
    args = parser.parse_args(argv)

    if not args.gif_only:
        print(f"connecting simulator={args.simulator}", flush=True)
        robot = connect(args.simulator)
        try:
            print(
                f"playing {args.seconds:.1f}s  amp={args.amp:.1f}°  freq={args.freq:.2f} Hz"
                f"  motors={', '.join(MOTORS)}",
                flush=True,
            )
            samples = run_dance(
                robot,
                seconds=args.seconds,
                amp=args.amp,
                freq=args.freq,
            )
            errors = tracking_error(samples)
            print(f"samples={len(samples)}  median |present-target|:", flush=True)
            for name in MOTORS:
                print(f"  {name:16} {errors[name]:6.2f}°", flush=True)
        finally:
            robot.close()

    if args.gif:
        print(f"writing {args.gif}", flush=True)
        render_gif(args.gif, seconds=args.gif_seconds, fps=args.fps, amp=args.amp, freq=args.freq)
        print("gif ready", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
