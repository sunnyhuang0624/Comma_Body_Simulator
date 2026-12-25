#!/usr/bin/env python3
"""Publish testJoystick on a fixed schedule, like tools/joystick/joystickd.py but without a keyboard.

Gives the same drive sequence every run, so runs with different sims or gains can be compared.
Axes are [gb, steer] in -1..1, as joystickd sends them. controlsd sets accel = 4 * gb and the
body CarController uses speed = accel / 5, so gb 0.5 means a 0.4 m/s target; steer is the
left-right wheel speed difference in m/s (negated).

  python scripted_joystick.py                     # default sequence
  python scripted_joystick.py --start 15 --fwd 0.5 --turn 0.5
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__))))  # repo root
from bodysim.paths import add_openpilot_to_path  # noqa: E402

add_openpilot_to_path()

import cereal.messaging as messaging  # noqa: E402
from common.realtime import Ratekeeper  # noqa: E402


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--start", type=float, default=20., help="seconds to wait (balance only) before driving")
  ap.add_argument("--fwd", type=float, default=0.5, help="gb axis while driving forward")
  ap.add_argument("--turn", type=float, default=0.5, help="steer axis while turning")
  ap.add_argument("--fwd_s", type=float, default=8.)
  ap.add_argument("--turn_s", type=float, default=4.)
  ap.add_argument("--rest_s", type=float, default=6.)
  ap.add_argument("--loop", action="store_true", help="repeat the sequence")
  a = ap.parse_args()

  # (duration, gb, steer)
  seq = [(a.start, 0., 0.), (a.fwd_s, a.fwd, 0.), (a.rest_s, 0., 0.), (a.turn_s, 0., a.turn), (a.rest_s, 0., 0.)]
  pm = messaging.PubMaster(["testJoystick"])
  rk = Ratekeeper(100, print_delay_threshold=None)
  t0 = time.monotonic()
  last = None
  while True:
    t = time.monotonic() - t0
    acc = 0.
    gb = steer = 0.
    done = True
    for dur, g, s in seq:
      if t < acc + dur:
        gb, steer, done = g, s, False
        break
      acc += dur
    if done:
      if a.loop:
        t0 = time.monotonic()
        continue
      break
    if (gb, steer) != last:
      print(f"t={t:6.1f}s  gb={gb:+.2f}  steer={steer:+.2f}", flush=True)
      last = (gb, steer)
    dat = messaging.new_message("testJoystick")
    dat.testJoystick.axes = [gb, steer]
    dat.testJoystick.buttons = [False]
    pm.send("testJoystick", dat)
    rk.keep_time()
  print("sequence done")


if __name__ == "__main__":
  main()
