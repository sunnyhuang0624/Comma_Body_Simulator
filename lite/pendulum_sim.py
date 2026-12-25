#!/usr/bin/env python3
"""Lightweight sim backend: planar wheeled inverted pendulum + yaw, no GPU needed.

Speaks the same protocol as the Isaac Sim backend, so the bridge and openpilot can be
developed and tested without Isaac. Physics runs at 1 kHz and state is sent at 100 Hz.
"""
import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))  # repo root

from bodysim.body_params import DEFAULT_BODY, DEFAULT_CAMERA, BodyParams  # noqa: E402
from bodysim.frames import GRAVITY  # noqa: E402
from bodysim.motor_model import MotorModel  # noqa: E402
from bodysim.protocol import (FAULT_FALLEN, FLAG_RESET, CameraShm, SimCommand,  # noqa: E402
                              SimState, sim_endpoint)

RAD_S_TO_RPM = 60. / (2. * math.pi)
FALL_ANGLE = math.radians(70.)


class PendulumBody:
  """State: x (m, along heading), theta (rad, forward tilt), psi (rad, NED yaw)."""

  def __init__(self, p: BodyParams, start_tilt_deg: float = 0., use_stand: bool = False):
    self.p = p
    self.motors = [MotorModel(p.motor), MotorModel(p.motor)]
    self.start_tilt = math.radians(start_tilt_deg)
    # Like the real body's kickstand: hold the body still until the motors are first commanded.
    self.use_stand = use_stand
    self.reset()

  def reset(self) -> None:
    self.t = 0.
    self.x = self.x_dot = 0.
    self.theta, self.theta_dot = self.start_tilt, 0.
    self.psi = self.psi_dot = 0.
    self.north = self.east = 0.
    self.x_ddot = self.theta_ddot = 0.
    self.fallen = False
    self.on_stand = self.use_stand
    for m in self.motors:
      m.reset()

  def wheel_rel_omega(self):
    p = self.p
    half = p.track_width_m / 2.
    v_l = self.x_dot + self.psi_dot * half
    v_r = self.x_dot - self.psi_dot * half
    return v_l / p.wheel_radius_m - self.theta_dot, v_r / p.wheel_radius_m - self.theta_dot

  def step(self, cmd_l: float, cmd_r: float, dt: float) -> None:
    p = self.p
    r, half = p.wheel_radius_m, p.track_width_m / 2.
    M, m, l = p.base_mass_kg, p.wheel_mass_kg, p.base_com_height_m
    Iw = p.wheel_inertia_kgm2

    w_l, w_r = self.wheel_rel_omega()
    tau_l = self.motors[0].step(cmd_l, w_l, dt)
    tau_r = self.motors[1].step(cmd_r, w_r, dt)
    self.t += dt

    if self.on_stand and (cmd_l != 0. or cmd_r != 0.):
      self.on_stand = False
    if self.fallen or self.on_stand:
      self.x_dot = self.theta_dot = self.psi_dot = 0.
      self.x_ddot = self.theta_ddot = 0.
      return

    tau = tau_l + tau_r
    s, c = math.sin(self.theta), math.cos(self.theta)
    a11 = M + 2 * m + 2 * Iw / r ** 2
    a12 = M * l * c
    a22 = p.base_pitch_inertia_kgm2 + M * l ** 2
    b1 = tau / r + M * l * s * self.theta_dot ** 2
    b2 = M * GRAVITY * l * s - tau
    det = a11 * a22 - a12 * a12
    self.x_ddot = (b1 * a22 - a12 * b2) / det
    self.theta_ddot = (a11 * b2 - a12 * b1) / det

    iz = p.base_yaw_inertia_kgm2 + 2 * m * half ** 2 + 2 * Iw * half ** 2 / r ** 2
    psi_ddot = (tau_l - tau_r) * half / r / iz

    # semi-implicit Euler
    self.x_dot += self.x_ddot * dt
    self.theta_dot += self.theta_ddot * dt
    self.psi_dot += psi_ddot * dt
    self.x += self.x_dot * dt
    self.theta += self.theta_dot * dt
    self.psi += self.psi_dot * dt
    self.north += self.x_dot * math.cos(self.psi) * dt
    self.east += self.x_dot * math.sin(self.psi) * dt

    if abs(self.theta) > FALL_ANGLE:
      self.theta = math.copysign(FALL_ANGLE, self.theta)
      self.fallen = True

  def state(self, seq: int, camera_frame_id: int) -> SimState:
    p = self.p
    th, thd, thdd = self.theta, self.theta_dot, self.theta_ddot
    h = p.device_offset_m[2]
    s, c = math.sin(th), math.cos(th)
    # device acceleration in the vertical plane (forward, up), plus gravity
    ax = self.x_ddot + h * (c * thdd - s * thd ** 2)
    az = -h * (s * thdd + c * thd ** 2)
    fx, fz = ax, az + GRAVITY
    f_bx = c * fx - s * fz
    f_bz = s * fx + c * fz
    w_l, w_r = self.wheel_rel_omega()
    return SimState(
      seq=seq, sim_time=self.t,
      wheel_rpm=(w_l * RAD_S_TO_RPM, w_r * RAD_S_TO_RPM),
      accel_frd=(f_bx, self.x_dot * self.psi_dot, -f_bz),
      gyro_frd=(0., -thd, self.psi_dot),
      rpy_ned=(0., -th, self.psi),
      pos_ned=(self.north, self.east, 0.),
      vel_ned=(self.x_dot * math.cos(self.psi), self.x_dot * math.sin(self.psi), 0.),
      battery_v=p.motor.battery_voltage_v,
      fault=FAULT_FALLEN if self.fallen else 0,
      camera_frame_id=camera_frame_id,
    )


class SyntheticCamera:
  """Sky/floor image whose horizon follows pitch and whose floor stripes follow yaw/position."""

  def __init__(self, width: int, height: int, hfov_deg: float):
    self.w, self.h = width, height
    self.f = (width / 2.) / math.tan(math.radians(hfov_deg) / 2.)
    self.rows = np.arange(height, dtype=np.float32)[:, None]
    self.cols = np.arange(width, dtype=np.float32)[None, :]

  def render(self, body: PendulumBody) -> bytes:
    horizon = self.h / 2. + self.f * math.tan(body.theta)  # forward tilt -> horizon moves up
    img = np.empty((self.h, self.w, 3), dtype=np.uint8)
    img[:] = (150, 190, 230)
    floor = self.rows > horizon
    depth = np.maximum(self.rows - horizon, 1.)
    dist = self.f * body.p.device_offset_m[2] / depth                  # metres ahead
    lateral = (self.cols - self.w / 2.) * dist / self.f + body.psi * 3.  # crude yaw cue
    checker = ((np.floor(dist + body.x) + np.floor(lateral)) % 2).astype(np.uint8)
    shade = (90 + 60 * checker)
    img[..., 0] = np.where(floor, shade, img[..., 0])
    img[..., 1] = np.where(floor, shade, img[..., 1])
    img[..., 2] = np.where(floor, shade - 20, img[..., 2])
    return img.tobytes()


def main():
  parser = argparse.ArgumentParser(description="comma body lite sim (no GPU)")
  parser.add_argument("--start_tilt_deg", type=float, default=3., help="initial forward tilt (+ = nose down)")
  parser.add_argument("--no_stand", action="store_true", help="don't hold the body until motors are commanded")
  parser.add_argument("--no_camera", action="store_true", help="bridge will send a blank frame instead")
  parser.add_argument("--auto_reset", type=float, default=3., help="seconds fallen before auto reset (0=never)")
  args = parser.parse_args()

  p = DEFAULT_BODY
  cam_p = DEFAULT_CAMERA
  body = PendulumBody(p, args.start_tilt_deg, use_stand=not args.no_stand)
  ep = sim_endpoint()
  cam = None if args.no_camera else CameraShm(cam_p.render_width, cam_p.render_height, create=True)
  synth = SyntheticCamera(cam_p.render_width, cam_p.render_height, cam_p.horizontal_fov_deg)

  physics_dt, substeps = 0.001, 10
  cmd = SimCommand()
  seq = frame_id = 0
  fallen_since = None
  last_print = 0.
  next_t = time.monotonic()
  print("lite sim running: physics 1 kHz, state 100 Hz" + ("" if cam is None else ", camera 20 Hz"))
  try:
    while True:
      for raw in ep.recv_all():
        c = SimCommand.unpack(raw)
        if c is not None:
          cmd = c
          if c.flags & FLAG_RESET:
            body.reset()

      for _ in range(substeps):
        body.step(cmd.torque_l, cmd.torque_r, physics_dt)

      if cam is not None and seq % 5 == 0:
        cam.write(synth.render(body), frame_id, body.t)
        frame_id += 1
      ep.send(body.state(seq, frame_id - 1 if cam is not None else -1).pack())
      seq += 1

      if body.fallen:
        fallen_since = fallen_since or time.monotonic()
        if args.auto_reset > 0 and time.monotonic() - fallen_since > args.auto_reset:
          print("fallen -> reset")
          body.reset()
          fallen_since = None
      else:
        fallen_since = None

      if time.monotonic() - last_print > 1.:
        last_print = time.monotonic()
        print(f"t={body.t:7.2f}s pitch={-math.degrees(body.theta):6.2f}deg v={body.x_dot:5.2f}m/s "
              f"yaw={math.degrees(body.psi):7.1f}deg cmd=({cmd.torque_l:5.0f},{cmd.torque_r:5.0f})"
              + ("  FALLEN" if body.fallen else "") + ("  ON STAND" if body.on_stand else ""))

      next_t += substeps * physics_dt
      sleep = next_t - time.monotonic()
      if sleep > 0:
        time.sleep(sleep)
      elif sleep < -0.1:
        next_t = time.monotonic()  # fell behind; don't try to catch up
  except KeyboardInterrupt:
    pass
  finally:
    ep.close()
    if cam is not None:
      cam.close()


if __name__ == "__main__":
  main()
