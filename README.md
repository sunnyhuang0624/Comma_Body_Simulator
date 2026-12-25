# comma body simulator

A simulator for the two-wheel [comma body](https://www.commabody.com/) that runs **unmodified
openpilot**. openpilot's own body controller (`selfdrive/car/body/carcontroller.py`: speed,
balance and turn PIDs) balances and drives the simulated robot, so you can test and tune it
without hardware.

![Isaac Sim: the body balancing under openpilot control](docs/images/isaac_balance.jpg)

## How it works

```
 physics backend                         bridge.py                       openpilot
 (Isaac Sim or lite)                     (plays panda, sensord,          (FINGERPRINT="COMMA BODY")
                                          camerad)
 wheels, IMU, camera  -- UDP state ----> CAN MOTORS_DATA, IMU msgs  --->  controlsd
                      -- shm camera ---> VisionIPC wide road camera --->  modeld
 hub motor model      <- UDP torque ---- TORQUE_CMD from sendcan   <---   body CarController
```

* **Two processes.** Isaac Sim ships Python 3.11 and cannot import openpilot's cereal, so the
  physics process and the bridge talk over UDP (state, torque) and POSIX shared memory (camera).
  `bodysim/protocol.py` is stdlib only and shared by both sides.
* **Backends.** `isaac/body_sim.py` (Isaac Sim 5.1 articulation, rendered device camera, CAD
  visuals) and `lite/pendulum_sim.py` (pure-Python wheeled inverted pendulum, no GPU).
* **Kickstand.** Like the real body, the robot is held still until openpilot sends its first
  torque command, then it balances.

## Requirements

* openpilot checkout with a working venv (tested on commit `d891d3df4`, about v0.9.1).
  Set `OPENPILOT_ROOT` if it is not at `~/openpilot`.
* For the Isaac backend: Isaac Sim 5.1 (set `ISAAC_SIM_PATH` if not at `/isaac-sim`) and an
  RTX GPU (tested on an RTX 4060 Laptop, 8 GB).
* If ROS is sourced in your shell, run the Python commands with `env -u PYTHONPATH`.

## Run

Four terminals. `PY` is openpilot's venv Python, e.g. `PY=~/openpilot/.venv/bin/python`.

```bash
# 1. physics: Isaac Sim (GUI + device camera) ...
./run_isaac.sh
#    ... or the lightweight backend
$PY lite/pendulum_sim.py

# 2. bridge (type r + Enter to reset the body)
$PY bridge.py --truth_localizer

# 3. openpilot
TRUTH_LOCALIZER=1 ./launch_openpilot.sh

# 4. drive it: keyboard (w/s/a/d) ...
$PY $OPENPILOT_ROOT/tools/joystick/joystickd.py --keyboard
#    ... or a fixed, repeatable sequence
$PY scripted_joystick.py
```

About 5 s after openpilot starts, the bridge prints `engaged=True ... alert='Joystick Mode'`
and the body leaves the kickstand and balances.

`--truth_localizer` publishes ground-truth `liveLocationKalman` at 100 Hz. Without it the real
locationd is used (run `bridge.py` and `launch_openpilot.sh` without the flag/variable). Then the
body oscillates by about ±15°, because this openpilot version's locationd updates orientation at
20 Hz plus pipeline delay, and the balance PID needs fresh pitch (see `tune_pid.py --sweep delay_ms`).

## Results (Isaac Sim, RTX 4060 Laptop)

| Test | Result |
| --- | --- |
| Balance after leaving the kickstand (3° start tilt) | pitch within ±1° |
| Joystick forward (gb 0.5 → 0.4 m/s target) | about 0.5 m/s, pitch within ±5° |
| Turn in place, then stop | balanced, back to ±1° |
| Real time factor (GUI + camera) | about 0.87 |

![Before and after the wheel-sign fix](docs/images/isaac_before_after.jpg)

The first Isaac run fell flat (left): the wheel joint sign was inverted, so "forward" torque
rolled the wheels backward and pushed the body over. A revolute joint about +Y spinning
positively rolls the wheel toward +X, so forward is `+joint velocity` and the effort is `+τ`.
After the fix (right) it balances.

## PID tuning

`tune_pid.py` runs the real `CarController` against the pendulum physics faster than real time,
with any of the six gains overridden, and reports overshoot, settling, tracking error and torque
saturation over a 24 s test (balance recovery, drive forward, stop, turn in place).

```bash
$PY tune_pid.py                                        # stock gains
$PY tune_pid.py --sweep balance_kd 60 150 280 600 --plot kd.png
$PY tune_pid.py --sweep delay_ms 0 20 50 --plot delay.png
```

Tuning order that worked here: balance `kd` (damping) → balance `kp` (stiffness) → speed `kp`/`ki`
(outer loop) → turn `kp`/`ki`. The pitch measurement must be fresh: 50 ms of delay turns a
stable loop into a ±20° oscillation.

## Tests

```bash
env -u PYTHONPATH $PY -m pytest tests
```

11 tests: frame conventions, the wire protocol, the motor model, and a 10 s closed loop with
openpilot's real body `CarController`.

## CAD

`bodysim/body_params.py` holds mass, geometry and the motor model; values marked PLACEHOLDER are
estimates. To use the real comma body CAD, convert it (`/isaac-sim/python.sh isaac/convert_cad.py
body.stl assets/cad/body.usd`, or File > Import in the Isaac GUI for STEP) and run
`./run_isaac.sh --body_usd assets/cad/body.usd --body_usd_scale 0.001`.

## Layout

```
bodysim/            shared library: params, frames, motor model, protocol (stdlib only)
lite/               lightweight pendulum backend
isaac/              Isaac Sim backend: body_sim.py, body_asset.py, convert_cad.py
bridge.py           openpilot side: panda + sensord + camerad stand-in
tune_pid.py         offline PID tuning and gain sweeps
scripted_joystick.py  repeatable joystick sequence
run_isaac.sh, launch_openpilot.sh
tests/
```
