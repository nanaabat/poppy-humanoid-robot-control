# Poppy humanoid dance

Four joints, one sine wave, and a Poppy humanoid that actually sways.

The head turns, the left foot yaws, and both arms swing forward and back together. It is the same command on pypot's dummy robot, on CoppeliaSim (the simulator that used to be called V-REP), and on the real 25-motor Poppy.

![Poppy humanoid swaying through the notebook dance. Orange is the robot's left side, blue is the right, gold is the face.](media/poppy-dance.gif)

The clip above is drawn with matplotlib from the commanded angles, so you can watch the dance without installing a simulator. This repo is the full-body pair to [robotic-arm-follow](https://github.com/nanaabat/robotic-arm-follow), which drives an arm with the same pypot and V-REP stack.

## The move

`pypot_humanoid_robot_control.ipynb` commands four motors with one expression for 10 seconds:

| Motor | What moves |
| --- | --- |
| `head_z` | Head yaw |
| `l_hip_z` | Left-hip yaw (the left foot turns; the right foot stays put) |
| `l_shoulder_y` | Left shoulder pitch |
| `r_shoulder_y` | Right shoulder pitch |

```text
angle = 30° * sin(2 * π * 0.5 Hz * t)
```

The original notebook used `3.14` for π. The code here uses `math.pi`. At the first peak the two differ by about 0.02°.

Each pass samples the clock once, writes all four joints, and sleeps 40 ms after each write. The body stays in phase, and the loop runs at about 6 Hz. `poppy_dance.run_dance` is that loop.

On a real Poppy, `l_hip_z` is published as −25° to +90° in `poppy_humanoid.json`. The sine reaches −30°, five degrees past that limit. CoppeliaSim 4.6 still moved the hip through roughly −29° to +25°. On hardware, expect the motor to saturate on the negative side.

## Quick start

Python 3.12 is fine. Upstream pypot still lists 3.6–3.9; 5.0.2 installed and ran on 3.12.3 in this check.

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m poppy_dance
```

That connects a dummy Poppy, plays the 10 second dance, prints how far each joint lagged the command, and rewrites `media/poppy-dance.gif`.

```bash
python -m poppy_dance --gif-only          # figure only, no robot object
python -m poppy_dance --simulator vrep    # CoppeliaSim must already be listening
python -m poppy_dance --seconds 4         # shorter robot run; the GIF stays a 4 s loop
```

Open the experiment in a notebook:

```bash
pip install jupyter
jupyter notebook pypot_humanoid_robot_control.ipynb
```

Set `POPPY_SIMULATOR=vrep` in the environment before launching Jupyter when CoppeliaSim is up. The notebook defaults to `dummy`.

Run the tests (they use the dummy robot and a tiny GIF, and they do not need CoppeliaSim):

```bash
pip install pytest
pytest
```

## What still runs

Checked on Ubuntu 24.04, Python 3.12.3, pypot 5.0.2, poppy-humanoid 3.0.0, and CoppeliaSim Edu 4.6.0 rev 18.

| Piece | Result |
| --- | --- |
| `from pypot.vrep import from_vrep` | Imports. The bundled `remoteApi.so` loads. |
| `from pypot.creatures import PoppyHumanoid` | Imports. This is the current path. `poppy.creatures` is not a module in this install. |
| `PoppyHumanoid(simulator="dummy")` | 25 motors. `goal_position` is reflected in `present_position`. |
| Notebook dance on the dummy robot | 10 s run, 63 samples. Median \|present − target\| was 0.0° on all four joints. |
| `PoppyHumanoid(simulator="vrep")` with nothing listening | Raises `OSError: Connection to V-REP failed!` after the 5 s remote-API timeout. |
| Same call against CoppeliaSim 4.6 on port 19997 | Connects in about 3 s, loads `poppy_humanoid.ttt`, exposes `reset_simulation()`. |
| Notebook dance in that scene | Joints reached the amplitude: head −30.1° to +30.1°, left hip −29.2° to +24.7°, shoulders about −29° to +30°. They trail the moving target (median absolute error about 16–25°). |
| `PoppyHumanoid(simulator="poppy-simu")` | Dummy robot plus pypot's REST API on `http://127.0.0.1:8080`. The index lists motors and primitives. It does not draw a body. |
| `dance_beat_motion` | Attached by `PoppyHumanoid.setup` and starts on the dummy robot. A different choreography than this notebook (opposite arms, a beat in bpm). |
| matplotlib figure | `python -m poppy_dance --gif-only` writes the GIF with numpy, matplotlib, and Pillow. |

CoppeliaSim 4.10 and later are the wrong generation for this code. pypot 5.0.2 still speaks the legacy remote API, and Coppelia Robotics discontinued that API in V4.10. This dance was run on Edu 4.6.0 rev 18.

## CoppeliaSim

V-REP was renamed CoppeliaSim in 2019. pypot never renamed its side: the simulator argument is still `"vrep"`, the port is still 19997, and the client library is still the legacy remote API. You do not copy simulator files into the Python environment. You start CoppeliaSim, then pypot loads the Poppy scene over the socket.

The scene path is read by CoppeliaSim on the machine where CoppeliaSim is running (`simxLoadScene` takes a server-side path). The setup below is one computer running both.

### 1. Install CoppeliaSim Edu 4.6.0 rev 18

The build used here is the Ubuntu 22.04 tarball, which also ran on Ubuntu 24.04:

```bash
wget https://downloads.coppeliarobotics.com/V4_6_0_rev18/CoppeliaSim_Edu_V4_6_0_rev18_Ubuntu22_04.tar.xz
tar -xf CoppeliaSim_Edu_V4_6_0_rev18_Ubuntu22_04.tar.xz
cd CoppeliaSim_Edu_V4_6_0_rev18_Ubuntu22_04
```

Other platforms: download Edu 4.6 from the [previous versions](https://www.coppeliarobotics.com/previousVersions) page, matching your OS. On macOS that is the CoppeliaSim app. The 2019 note "add V-REP files to Applications" just meant installing the app. You launch it, then run Python.

On Ubuntu 24.04 the 22.04 build needed one extra library before the window (and the emulated-headless mode) would start:

```bash
sudo apt install libxkbcommon-x11-0
```

A desktop install often has that already. The failure when it is missing is `libqxcb.so: libxkbcommon-x11.so.0: cannot open shared object file`.

### 2. Keep the legacy remote API on port 19997

`remoteApiConnections.txt` in the CoppeliaSim directory already contains:

```text
portIndex1_port             = 19997
portIndex1_debug            = false
portIndex1_syncSimTrigger   = true
```

Leave those three lines active. pypot connects to `127.0.0.1:19997`. If you pass `localhost`, pypot rewrites it to `127.0.0.1`, because `simxStart` does not listen on the name `localhost`.

### 3. Start the simulator, then connect

```bash
./coppeliaSim.sh
```

A machine with no display can suppress the window. This still loads the RemoteApi plugin:

```bash
./coppeliaSim.sh -h
```

`--true-headless` (`-H`) did not open port 19997 on 4.6.0 rev 18. The RemoteApi plugin never logged a load. Use `-h` when you need a display-less process.

CoppeliaSim then prints a Python error, `No module named 'zmq'`, from its own embedded interpreter. The legacy API still comes up. Install `pyzmq` and `cbor2` only if you want CoppeliaSim's Python scripting:

```bash
python3 -m pip install pyzmq cbor2
```

If a connection hangs after the socket opens, close any CoppeliaSim dialog. Modal pop-ups stall the remote API until they are dismissed.

### 4. Play the dance

```bash
source /path/to/.venv/bin/activate
python -m poppy_dance --simulator vrep
```

Or from Python:

```python
from pypot.creatures import PoppyHumanoid
from poppy_dance import run_dance

poppy = PoppyHumanoid(simulator="vrep")
try:
    run_dance(poppy, seconds=10)
    poppy.reset_simulation()
finally:
    poppy.close()
```

`PoppyHumanoid(simulator="vrep")` loads `poppy_humanoid/vrep-scene/poppy_humanoid.ttt` from the installed `poppy-humanoid` package and starts the simulation. Joint names in that scene match the motor names (`head_z`, `l_shoulder_y`, and the rest). `reset_simulation()` exists on this object and puts the scene back. The dummy robot has no scene, so it has no `reset_simulation`.

With nothing listening, the call raises `OSError: Connection to V-REP failed!`.

## Hardware

A physical Poppy Humanoid is the same object without `simulator`:

```python
from pypot.creatures import PoppyHumanoid
from poppy_dance import run_dance

poppy = PoppyHumanoid()
try:
    run_dance(poppy, seconds=10)
finally:
    poppy.close()
```

`poppy_humanoid.json` opens two Dynamixel buses (`upper_body_controller` and `lower_body_controller`) with `port` set to `"auto"`. The robot needs power and a USB-to-Dynamixel adapter (USB2AX or equivalent). Motors are MX-28, MX-64, and AX-12, 25 of them, on a robot about 84 cm tall.

Support the robot before sending this motion. It is a sway, not a balanced walk. Shoulders in the config carry a 90° offset, so a dummy robot with no encoder wakes up showing `present_position == -90°` on `l_shoulder_y` and `r_shoulder_y`. That reading is the raw zero, not Poppy's standing pose. The dance then commands absolute angles around 0°, which is the nominal stand (`StandPosition` sends every motor toward 0°, then a few small trims). In CoppeliaSim the scene already starts near that stand, and the matplotlib figure is drawn there too.

Published angle limits for the four dance joints, in degrees, from `poppy_humanoid.json`:

| Motor | Limit |
| --- | --- |
| `head_z` | −90 to 90 |
| `l_hip_z` | −25 to 90 |
| `l_shoulder_y` | −120 to 155 |
| `r_shoulder_y` | −155 to 120 |

## Layout

| Path | Role |
| --- | --- |
| `pypot_humanoid_robot_control.ipynb` | The experiment: connect, dance, draw |
| `poppy_dance/motion.py` | The sine law and the pypot loop |
| `poppy_dance/skeleton.py` | Stick figure and GIF |
| `media/poppy-dance.gif` | The README clip |
| `tests/test_poppy_dance.py` | Law, figure, dummy robot, committed GIF |

`python -m poppy_dance` is the entry point.

## Roadmap

- Point pypot's simulator bridge at CoppeliaSim's ZeroMQ remote API, so a current CoppeliaSim can replace the 4.6 pin. That change belongs upstream in pypot; this repo only speaks the API pypot ships.
- Give the four joints their own phase and amplitude, then record the result as a pypot `Move`. `dance_beat_motion` (already attached on `PoppyHumanoid`, bpm and amplitude) is the built-in place to start.
- Run the same function on a physical Poppy on a stand, with the hip command clamped to the published −25° limit.
- Keep this dance and [robotic-arm-follow](https://github.com/nanaabat/robotic-arm-follow) on one pypot generation, so an arm behavior and a whole-body behavior can be loaded together.

## Contributing

Issues and pull requests are welcome, especially notes from a real Poppy or from another CoppeliaSim build.

The motion law lives in `poppy_dance.goal_degrees`. The notebook, the CLI, and the GIF all call it. Change that function, then re-render the clip with `python -m poppy_dance --gif-only` and run `pytest`.

CoppeliaSim is not required for the tests. A `vrep` failure with no simulator running is the expected `OSError`, not a regression in the dance.

This repository does not yet declare a license. `pypot` and `poppy-humanoid` are GPL-3.
