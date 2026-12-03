"""The dance law, the stick figure, and pypot's dummy Poppy."""

import math
from pathlib import Path

import pytest
from PIL import Image, ImageSequence

from poppy_dance.motion import MOTORS, goal_degrees, tracking_error
from poppy_dance.skeleton import joint_positions, render_gif


def test_goal_is_the_notebook_sine():
    assert goal_degrees(0.0) == 0.0
    assert goal_degrees(0.5, amp=30, freq=0.5) == pytest.approx(30.0)
    assert goal_degrees(1.0, amp=30, freq=0.5) == pytest.approx(0.0, abs=1e-9)
    assert goal_degrees(1.5, amp=30, freq=0.5) == pytest.approx(-30.0)
    # The notebook wrote 3.14. Keep that approximation close to the pi form.
    notebook = 30.0 * math.sin(2 * 3.14 * 0.5 * 0.5)
    assert goal_degrees(0.5) == pytest.approx(notebook, abs=0.05)


def test_positive_angle_swings_arms_forward_and_yaws_left():
    neutral = joint_positions(0.0)
    forward = joint_positions(30.0)
    back = joint_positions(-30.0)

    assert forward["l_hand"][0] > neutral["l_hand"][0] > back["l_hand"][0]
    assert forward["r_hand"][0] > neutral["r_hand"][0] > back["r_hand"][0]
    assert forward["nose"][1] > neutral["nose"][1] > back["nose"][1]
    assert forward["l_toe"][1] > neutral["l_toe"][1] > back["l_toe"][1]
    # The notebook yaws only the left hip, so the right foot stays put.
    assert forward["r_toe"][1] == pytest.approx(back["r_toe"][1])
    # Standing on the floor, hands below the shoulders at the zero pose.
    assert neutral["l_hand"][2] < neutral["l_shoulder"][2]
    assert neutral["l_ankle"][2] == pytest.approx(0.0, abs=1e-9)


def test_readme_gif_is_the_dance():
    path = Path("media/poppy-dance.gif")
    assert path.is_file()
    with Image.open(path) as image:
        frames = list(ImageSequence.Iterator(image))
        assert image.format == "GIF"
        assert len(frames) >= 24
        assert image.size[0] > 400


def test_render_gif_is_an_animated_gif(tmp_path: Path):
    path = render_gif(tmp_path / "dance.gif", seconds=0.5, fps=8, amp=30, freq=0.5)
    with Image.open(path) as image:
        frames = list(ImageSequence.Iterator(image))
        assert image.format == "GIF"
        assert len(frames) >= 4
        assert image.size[0] > 100 and image.size[1] > 100
        assert path.stat().st_size > 10_000


def test_dummy_poppy_tracks_the_dance():
    pytest.importorskip("pypot")
    from poppy_dance.motion import connect, run_dance

    robot = connect("dummy")
    try:
        assert len(robot.motors) == 25
        for name in MOTORS:
            assert hasattr(robot, name)
        samples = run_dance(robot, seconds=0.6, amp=30, freq=0.5, pause=0.01)
    finally:
        robot.close()

    assert len(samples) >= 5
    # head_z has a zero offset, so it starts on the command and stays there.
    head_error = tracking_error(samples)["head_z"]
    assert head_error < 2.0
    last = samples[-1]
    assert last["present"]["head_z"] == pytest.approx(last["target"], abs=2.0)
