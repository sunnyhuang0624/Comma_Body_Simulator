#!/usr/bin/env python3
"""Offline PID tuning for the comma body controller.

Runs the real selfdrive/car/body CarController against the lightweight pendulum physics,
faster than real time, with the three PID gains overridden. No openpilot processes needed.

Test sequence (24 s, 100 Hz control like controlsd):
  0-3 s    start tilted 3 deg, stand still        -> balance recovery (balance PID)
  3-11 s   joystick forward (0.4 m/s)             -> speed tracking (speed PID)
  11-17 s  release                                -> stop and hold position
  17-21 s  joystick turn in place                 -> turn tracking (turn PID)
  21-24 s  release

Examples:
  python tune_pid.py                                  # stock gains
  python tune_pid.py --balance_kp 900 --balance_kd 150
  python tune_pid.py --delay_ms 50                    # stale pitch
  python tune_pid.py --sweep balance_kp 600 1300 2500 --plot out.png
  python tune_pid.py --sweep delay_ms 0 20 50
"""
import argparse
import math
import os
import sys
from collections import deque

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__))))  # repo root
from bodysim.paths import add_openpilot_to_path  # noqa: E402

add_openpilot_to_path()

from cereal import car  # noqa: E402
from selfdrive.car.body.carcontroller import CarController  # noqa: E402
from selfdrive.car.body.values import CAR, DBC, SPEED_FROM_RPM  # noqa: E402
from selfdrive.controls.lib.pid import PIDController  # noqa: E402
from bodysim.body_params import DEFAULT_BODY  # noqa: E402
from lite.pendulum_sim import PendulumBody  # noqa: E402

STOCK = dict(speed_kp=0.115, speed_ki=0.23, balance_kp=1300., balance_kd=280., turn_kp=110., turn_ki=11.5)
DT = 0.01
PHYS_SUBSTEPS = 10
DURATION = 24.
FWD_SPEED = 0.4   # m/s; CarController uses speed_desired = accel / 5
TURN_CMD = 0.3    # CarController uses speed_diff_desired = -steer (m/s left-right)


def joystick(t):
  accel = FWD_SPEED * 5. if 3. <= t < 11. else 0.
  steer = TURN_CMD if 17. <= t < 21. else 0.
  return accel, steer


def make_controller(g):
  cc = CarController(DBC[CAR.BODY]["pt"], None, None)
  # openpilot PID divides by k_i in error_integral, so use a tiny value instead of 0
  cc.speed_pid = PIDController(g["speed_kp"], k_i=max(g["speed_ki"], 1e-9), rate=1 / DT)
  cc.balance_pid = PIDController(g["balance_kp"], k_i=0, k_d=g["balance_kd"], rate=1 / DT)
  cc.turn_pid = PIDController(g["turn_kp"], k_i=max(g["turn_ki"], 1e-9), rate=1 / DT)
  return cc


def run(g, delay_ms=0., meas_hz=100.):
  class CS:
    out = car.CarState.new_message()

  cc = make_controller(g)
  body = PendulumBody(DEFAULT_BODY, start_tilt_deg=3.)
  delay_n = int(round(delay_ms / 1000. / DT))
  meas_div = max(1, int(round(100. / meas_hz)))
  buf = deque(maxlen=delay_n + 1)
  held = None
  trace = []
  for i in range(int(DURATION / DT)):
    t = i * DT
    st = body.state(i, -1)
    buf.append((list(st.rpy_ned), list(st.gyro_frd)))
    if i % meas_div == 0 or held is None:
      held = buf[0]  # oldest sample = delayed measurement
    CS.out.wheelSpeeds.fl, CS.out.wheelSpeeds.fr = st.wheel_rpm
    CC = car.CarControl.new_message()
    CC.enabled = True
    CC.orientationNED, CC.angularVelocity = held
    CC.actuators.accel, CC.actuators.steer = joystick(t)
    act, _ = cc.update(CC, CS, 0)
    for _ in range(PHYS_SUBSTEPS):
      body.step(act.accel, act.steer, DT / PHYS_SUBSTEPS)
    speed = SPEED_FROM_RPM * (st.wheel_rpm[0] + st.wheel_rpm[1]) / 2.
    diff = SPEED_FROM_RPM * (st.wheel_rpm[0] - st.wheel_rpm[1])
    trace.append((t, math.degrees(body.theta), speed, diff, act.accel, act.steer, body.fallen))
    if body.fallen:
      break
  return trace


def metrics(trace):
  fallen = trace[-1][6]
  pitch = [abs(r[1]) for r in trace]
  settle = next((r[0] for k, r in enumerate(trace) if r[0] < 3. and all(abs(x[1]) < 0.5 for x in trace[k:300])), None)
  fwd = [r for r in trace if 8. <= r[0] < 11.]
  fwd_all = [r for r in trace if 3. <= r[0] < 11.]
  stop = [r for r in trace if 11. <= r[0] < 17.]
  turn = [r for r in trace if 19. <= r[0] < 21.]
  hold = [r for r in trace if 15. <= r[0] < 17.]
  sat = sum(1 for r in trace if max(abs(r[4]), abs(r[5])) >= 500) / len(trace)
  mean = lambda xs: sum(xs) / len(xs) if xs else float("nan")
  return dict(
    fallen=fallen,
    max_pitch=max(pitch),
    settle_s=settle,
    hold_pitch=max((abs(r[1]) for r in hold), default=float("nan")),
    speed_overshoot=max((r[2] for r in fwd_all), default=0.) - FWD_SPEED,
    stop_overshoot=-min((r[2] for r in stop), default=0.),
    speed_err=abs(mean([r[2] for r in fwd]) - FWD_SPEED) if fwd else float("nan"),
    turn_err=abs(mean([r[3] for r in turn]) + TURN_CMD) if turn else float("nan"),
    saturated=sat,
  )


def fmt(m):
  if m["fallen"]:
    return f"FELL (peak pitch {m['max_pitch']:.0f} deg)"
  settle = f"{m['settle_s']:.2f}s" if m["settle_s"] is not None else " >3s"
  return (f"peak {m['max_pitch']:5.2f} deg  settle {settle:>6}  "
          f"speed err {m['speed_err']:.3f}  overshoot {m['speed_overshoot']:+.2f}  stop overshoot {m['stop_overshoot']:.2f} m/s  "
          f"turn err {m['turn_err']:.3f} m/s  torque@limit {m['saturated']*100:4.1f}%")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  for k, v in STOCK.items():
    ap.add_argument(f"--{k}", type=float, default=v)
  ap.add_argument("--delay_ms", type=float, default=0., help="age of pitch/pitch-rate given to the controller")
  ap.add_argument("--meas_hz", type=float, default=100., help="pitch update rate (locationd ~20 Hz on PC)")
  ap.add_argument("--sweep", nargs="+", metavar=("GAIN", "VALUE"), help="gain (or delay_ms / meas_hz) followed by values")
  ap.add_argument("--plot", help="save a pitch/speed plot (png)")
  ap.add_argument("--csv", help="save the trace of the last run (csv)")
  a = ap.parse_args()

  base = {k: getattr(a, k) for k in STOCK}
  runs = []
  if a.sweep:
    name, values = a.sweep[0], [float(v) for v in a.sweep[1:]]
    sensor = ("delay_ms", "meas_hz")
    if name not in STOCK and name not in sensor:
      ap.error(f"unknown parameter {name}; choose from {', '.join(list(STOCK) + list(sensor))}")
    for v in values:
      if name in sensor:
        cond = {"delay_ms": a.delay_ms, "meas_hz": a.meas_hz, name: v}
        runs.append((f"{name}={v:g}", base, cond))
      else:
        runs.append((f"{name}={v:g}", dict(base, **{name: v}), None))
  else:
    runs.append(("gains", base, None))

  print("gains: " + ", ".join(f"{k}={v:g}" for k, v in base.items())
        + f"  delay {a.delay_ms:g} ms  pitch rate {a.meas_hz:g} Hz")
  results = []
  for label, g, cond in runs:
    cond = cond or {"delay_ms": a.delay_ms, "meas_hz": a.meas_hz}
    tr = run(g, cond["delay_ms"], cond["meas_hz"])
    results.append((label, tr))
    print(f"{label:>20}: {fmt(metrics(tr))}")

  if a.csv:
    with open(a.csv, "w") as f:
      f.write("t,pitch_deg,speed,speed_diff,torque_l,torque_r,fallen\n")
      for r in results[-1][1]:
        f.write(",".join(f"{x:.4f}" if isinstance(x, float) else str(int(x)) for x in r) + "\n")

  if a.plot:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 13})
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 6.2), sharex=True)
    for label, tr in results:
      ax1.plot([r[0] for r in tr], [r[1] for r in tr], label=label)
      ax2.plot([r[0] for r in tr], [r[2] for r in tr], label=label)
    ax2.plot([0, 3, 3, 11, 11, DURATION], [0, 0, FWD_SPEED, FWD_SPEED, 0, 0], "k--", lw=1, label="target")
    ax1.set_ylabel("pitch (deg)")
    lim = min(45., max(10., 1.1 * max(abs(r[1]) for _, tr in results for r in tr)))
    ax1.set_ylim(-lim, lim)
    ax2.set_ylabel("speed (m/s)")
    ax2.set_xlabel("time (s)")
    for x in (3, 11, 17, 21):
      ax1.axvline(x, color="0.8", lw=1)
      ax2.axvline(x, color="0.8", lw=1)
    ax1.legend(loc="upper right", fontsize=11)
    fig.tight_layout()
    fig.savefig(a.plot, dpi=120)
    print(f"plot: {a.plot}")


if __name__ == "__main__":
  main()
