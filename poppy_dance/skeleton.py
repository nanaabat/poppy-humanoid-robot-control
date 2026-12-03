"""Schematic Poppy figure for the notebook dance.

Lengths are rounded standing proportions in meters (Poppy is about 84 cm
tall), not a CAD export. Joints the notebook leaves alone are held at a
neutral stand: arms a little out from the ribs and elbows slightly bent, so
the swing of the commanded joints stays readable. Positive angles yaw the
head and the left foot toward the robot's left (+y) and pitch both hands
forward (+x).
"""

from __future__ import annotations

import io
from pathlib import Path

import numpy as np
from PIL import Image

from poppy_dance.motion import goal_degrees

# name, joint chain, color, linewidth
_CHAINS: tuple[tuple[str, tuple[str, ...], str, float], ...] = (
    ("spine", ("pelvis", "chest", "neck", "head"), "#f4f0e6", 5.5),
    ("collar", ("l_shoulder", "chest", "r_shoulder"), "#f4f0e6", 3.5),
    ("pelvic", ("l_hip", "pelvis", "r_hip"), "#f4f0e6", 3.5),
    ("l_arm", ("l_shoulder", "l_elbow", "l_hand"), "#ff8a3d", 4.5),
    ("r_arm", ("r_shoulder", "r_elbow", "r_hand"), "#8eb7ff", 4.5),
    ("l_leg", ("l_hip", "l_knee", "l_ankle"), "#ff8a3d", 4.5),
    ("l_foot", ("l_heel", "l_ankle", "l_toe"), "#ff8a3d", 5.0),
    ("l_sole", ("l_ball", "l_ankle"), "#ff8a3d", 4.0),
    ("r_leg", ("r_hip", "r_knee", "r_ankle"), "#8eb7ff", 4.5),
    ("r_foot", ("r_heel", "r_ankle", "r_toe"), "#8eb7ff", 5.0),
    ("r_sole", ("r_ball", "r_ankle"), "#8eb7ff", 4.0),
    ("face", ("l_temple", "nose", "r_temple"), "#ffd166", 3.5),
    ("crown", ("l_temple", "head", "r_temple"), "#ffd166", 3.0),
)

_BG = "#14181f"
_FLOOR = "#2a3344"
_TEXT = "#f4f0e6"
_MUTED = "#9aa6b2"


def _Rx(deg: float) -> np.ndarray:
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _Ry(deg: float) -> np.ndarray:
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _Rz(deg: float) -> np.ndarray:
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def joint_positions(angle_deg: float) -> dict[str, np.ndarray]:
    """Joint positions for one commanded angle, in meters.

    x is forward, y is to the robot's left, z is up.
    """
    angle = float(angle_deg)
    yaw = _Rz(angle)
    pelvis = np.array([0.0, 0.0, 0.42])
    chest = pelvis + np.array([0.0, 0.0, 0.26])
    neck = chest + np.array([0.0, 0.0, 0.07])
    head = neck + yaw @ np.array([-0.015, 0.0, 0.13])
    nose = neck + yaw @ np.array([0.13, 0.0, 0.055])
    l_temple = neck + yaw @ np.array([-0.02, 0.075, 0.085])
    r_temple = neck + yaw @ np.array([-0.02, -0.075, 0.085])

    l_shoulder = chest + np.array([0.0, 0.12, 0.015])
    r_shoulder = chest + np.array([0.0, -0.12, 0.015])
    l_elbow, l_hand = _arm(l_shoulder, shoulder_y=angle, shoulder_x=20.0, elbow=-22.0)
    r_elbow, r_hand = _arm(r_shoulder, shoulder_y=angle, shoulder_x=-20.0, elbow=-22.0)

    l_hip = pelvis + np.array([0.0, 0.055, 0.0])
    r_hip = pelvis + np.array([0.0, -0.055, 0.0])
    l_knee, l_ankle, l_heel, l_toe, l_ball = _leg(l_hip, yaw_deg=angle, outward=1.0)
    r_knee, r_ankle, r_heel, r_toe, r_ball = _leg(r_hip, yaw_deg=0.0, outward=-1.0)

    return {
        "pelvis": pelvis,
        "chest": chest,
        "neck": neck,
        "head": head,
        "nose": nose,
        "l_temple": l_temple,
        "r_temple": r_temple,
        "l_shoulder": l_shoulder,
        "r_shoulder": r_shoulder,
        "l_elbow": l_elbow,
        "r_elbow": r_elbow,
        "l_hand": l_hand,
        "r_hand": r_hand,
        "l_hip": l_hip,
        "r_hip": r_hip,
        "l_knee": l_knee,
        "r_knee": r_knee,
        "l_ankle": l_ankle,
        "r_ankle": r_ankle,
        "l_heel": l_heel,
        "r_heel": r_heel,
        "l_toe": l_toe,
        "r_toe": r_toe,
        "l_ball": l_ball,
        "r_ball": r_ball,
    }


def _arm(
    shoulder: np.ndarray, shoulder_y: float, shoulder_x: float, elbow: float
) -> tuple[np.ndarray, np.ndarray]:
    # Flexion uses -Y so a positive shoulder_y carries the hand forward (+x).
    frame = _Ry(-shoulder_y) @ _Rx(shoulder_x)
    elbow_pt = shoulder + frame @ np.array([0.0, 0.0, -0.16])
    hand_pt = elbow_pt + frame @ _Ry(elbow) @ np.array([0.0, 0.0, -0.14])
    return elbow_pt, hand_pt


def _leg(
    hip: np.ndarray, yaw_deg: float, outward: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    frame = _Rz(yaw_deg)
    knee = hip + frame @ np.array([0.0, 0.0, -0.21])
    ankle = knee + frame @ np.array([0.0, 0.0, -0.21])
    heel = ankle + frame @ np.array([-0.04, 0.0, 0.012])
    toe = ankle + frame @ np.array([0.14, 0.0, 0.012])
    # Outer edge of the foot, so hip yaw reads as a turn and not a straight stick.
    ball = ankle + frame @ np.array([0.07, outward * 0.06, 0.012])
    return knee, ankle, heel, toe, ball


def _pyplot():
    import sys

    import matplotlib

    if "matplotlib.pyplot" not in sys.modules:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    return plt


def _make_figure(plt):
    fig = plt.figure(figsize=(6.4, 7.2), dpi=110)
    fig.patch.set_facecolor(_BG)
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor(_BG)
    ax.view_init(elev=18, azim=-52)
    ax.set_xlim(-0.38, 0.50)
    ax.set_ylim(-0.38, 0.40)
    ax.set_zlim(0.0, 0.98)
    ax.set_box_aspect((0.88, 0.78, 1.05))
    ax.set_axis_off()
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.pane.set_facecolor((0, 0, 0, 0))
        axis.pane.set_edgecolor((0, 0, 0, 0))
    ax.grid(False)

    theta = np.linspace(0, 2 * np.pi, 90)
    ax.plot(
        0.30 * np.cos(theta),
        0.30 * np.sin(theta),
        np.zeros_like(theta),
        color=_FLOOR,
        linewidth=1.2,
        zorder=0,
    )
    ax.plot([-0.18, 0.22], [0, 0], [0, 0], color=_FLOOR, linewidth=0.8)
    ax.plot([0, 0], [-0.16, 0.16], [0, 0], color=_FLOOR, linewidth=0.8)

    title = fig.text(0.08, 0.955, "Poppy humanoid", color=_TEXT, fontsize=16, fontweight="bold")
    subtitle = fig.text(
        0.08,
        0.915,
        "one sine wave on head, left hip, both shoulders",
        color=_MUTED,
        fontsize=9,
    )
    readout = fig.text(0.08, 0.040, "", color=_TEXT, fontsize=13)
    caption = fig.text(
        0.08,
        0.014,
        "orange is the robot's left    blue is the right    gold is the face",
        color=_MUTED,
        fontsize=8,
    )
    fig.subplots_adjust(left=0.0, right=1.0, top=0.90, bottom=0.07)
    return fig, ax, {"title": title, "subtitle": subtitle, "readout": readout, "caption": caption}


def _chain_xyz(points: dict[str, np.ndarray], names: tuple[str, ...]):
    coords = np.vstack([points[name] for name in names])
    return coords[:, 0], coords[:, 1], coords[:, 2]


def render_gif(
    path: str | Path,
    seconds: float = 4.0,
    fps: int = 12,
    amp: float = 30.0,
    freq: float = 0.5,
) -> Path:
    """Write a looping GIF of the commanded dance. No simulator required."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    plt = _pyplot()
    frames = max(2, int(round(seconds * fps)))
    fig, ax, labels = _make_figure(plt)
    artists = []
    points = joint_positions(0.0)
    for _name, chain, color, width in _CHAINS:
        xs, ys, zs = _chain_xyz(points, chain)
        (line,) = ax.plot(
            xs,
            ys,
            zs,
            color=color,
            linewidth=width,
            solid_capstyle="round",
            marker="o",
            markersize=3.5,
            markerfacecolor=color,
            markeredgecolor=color,
        )
        artists.append(line)

    images: list[Image.Image] = []
    for index in range(frames):
        t = index / fps
        angle = goal_degrees(t, amp=amp, freq=freq)
        points = joint_positions(angle)
        for line, (_name, chain, _color, _width) in zip(artists, _CHAINS):
            xs, ys, zs = _chain_xyz(points, chain)
            line.set_data(xs, ys)
            line.set_3d_properties(zs)
        labels["readout"].set_text(f"t = {t:0.2f} s      {angle:+0.1f}°")
        images.append(_grab(fig))

    plt.close(fig)
    duration_ms = max(20, int(round(1000 / fps)))
    images[0].save(
        path,
        save_all=True,
        append_images=images[1:],
        duration=duration_ms,
        loop=0,
        optimize=True,
        disposal=2,
    )
    return path


def render_still(path: str | Path, angle_deg: float, t: float = 0.5) -> Path:
    """Write one PNG frame, used while tuning the figure."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    plt = _pyplot()
    fig, ax, labels = _make_figure(plt)
    points = joint_positions(angle_deg)
    for _name, chain, color, width in _CHAINS:
        xs, ys, zs = _chain_xyz(points, chain)
        ax.plot(
            xs,
            ys,
            zs,
            color=color,
            linewidth=width,
            solid_capstyle="round",
            marker="o",
            markersize=3.5,
            markerfacecolor=color,
            markeredgecolor=color,
        )
    labels["readout"].set_text(f"t = {t:0.2f} s      {angle_deg:+0.1f}°")
    fig.savefig(path, dpi=110, facecolor=fig.get_facecolor())
    plt.close(fig)
    return path


def _grab(fig) -> Image.Image:
    buffer = io.BytesIO()
    fig.savefig(buffer, format="png", dpi=110, facecolor=fig.get_facecolor())
    buffer.seek(0)
    with Image.open(buffer) as image:
        return image.convert("RGB")
