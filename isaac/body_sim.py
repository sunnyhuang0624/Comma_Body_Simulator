"""comma body simulator on Isaac Sim 5.x. Run with ./run_isaac.sh (Isaac's python.sh).

Acts as the body's hardware: the two hub motors (via the shared motor model), the
device IMU, and the device's wide road camera. Talks to bridge.py over
UDP + shared memory (bodysim/protocol.py).
"""
import argparse
import math
import os
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.append(REPO_ROOT)  # append, so nothing here shadows Isaac's own modules

from bodysim.body_params import DEFAULT_BODY, DEFAULT_CAMERA  # noqa: E402

parser = argparse.ArgumentParser(description="comma body simulator (Isaac Sim)")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--no_camera", action="store_true", help="don't render the device camera (bridge: --blank_camera)")
parser.add_argument("--physics_hz", type=int, default=400)
parser.add_argument("--start_tilt_deg", type=float, default=3., help="initial forward tilt (+ = nose down)")
parser.add_argument("--no_stand", action="store_true", help="don't hold the body until motors are commanded")
parser.add_argument("--auto_reset", type=float, default=3., help="seconds fallen before reset (0 = never)")
parser.add_argument("--no_markers", action="store_true", help="empty ground plane")
parser.add_argument("--no_follow", action="store_true", help="GUI viewport stays put instead of following the body")
parser.add_argument("--body_usd", default=None, help="CAD visual for base_link (from convert_cad.py)")
parser.add_argument("--body_usd_scale", type=float, default=1.0)
parser.add_argument("--body_usd_translate", type=float, nargs=3, default=(0., 0., 0.))
parser.add_argument("--body_usd_rotate", type=float, nargs=3, default=(0., 0., 0.), help="XYZ degrees")
parser.add_argument("--wheel_usd", default=None, help="CAD visual for one wheel (mirrored for the right)")
parser.add_argument("--wheel_usd_scale", type=float, default=1.0)
parser.add_argument("--wheel_usd_rotate", type=float, nargs=3, default=(0., 0., 0.))
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

from body_asset import CadVisual, add_floor_markers, add_lighting, build_body  # noqa: E402
from bodysim.frames import (flu_to_frd, mat_t_vec, mat_vec, nwu_to_ned, quat_from_rpy_nwu,  # noqa: E402
                                      quat_to_matrix, rpy_ned_from_quat_nwu, specific_force_body_flu)
from bodysim.motor_model import MotorModel  # noqa: E402
from bodysim.protocol import FAULT_FALLEN, FLAG_RESET, CameraShm, SimCommand, SimState, sim_endpoint  # noqa: E402

ROOT = "/World/CommaBody"
STATE_HZ = 100
FALL_PITCH = math.radians(60.)
RAD_S_TO_RPM = 60. / (2. * math.pi)
FOLLOW_EYE = (-1.6, -1.6, 1.0)     # GUI chase-camera offset from the body (m, world axes)
FOLLOW_TARGET = (0., 0., 0.35)


def cross(a, b):
  return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


class BodySim:
  def __init__(self):
    self.p = DEFAULT_BODY
    self.cam_p = DEFAULT_CAMERA
    self.physics_dt = 1. / args.physics_hz
    self.steps_per_state = max(1, args.physics_hz // STATE_HZ)
    self.steps_per_frame = max(1, int(round(args.physics_hz / self.cam_p.fps)))

    self.world = World(stage_units_in_meters=1.0, physics_dt=self.physics_dt, rendering_dt=self.physics_dt)
    stage = omni.usd.get_context().get_stage()
    self.world.scene.add_default_ground_plane(static_friction=1.0, dynamic_friction=0.8, restitution=0.)
    add_lighting(stage)
    if not args.no_markers:
      add_floor_markers(stage)

    body_cad = wheel_cad = None
    if args.body_usd:
      body_cad = CadVisual(os.path.abspath(args.body_usd), args.body_usd_translate, args.body_usd_rotate,
                           args.body_usd_scale)
    if args.wheel_usd:
      wheel_cad = CadVisual(os.path.abspath(args.wheel_usd), (0., 0., 0.), args.wheel_usd_rotate, args.wheel_usd_scale)
    self.paths = build_body(stage, ROOT, self.p, body_cad, wheel_cad)

    self.camera = None
    if not args.no_camera:
      self._create_camera(stage)

    self.body = self.world.scene.add(SingleArticulation(prim_path=ROOT, name="comma_body"))
    self.world.reset()
    self.dof = [self.body.get_dof_index(j) for j in self.paths["joints"]]
    if self.camera is not None:
      self.camera.initialize()
      self.cam_shm = CameraShm(self.cam_p.render_width, self.cam_p.render_height, create=True)

    self.motors = [MotorModel(self.p.motor), MotorModel(self.p.motor)]
    self.ep = sim_endpoint()
    self.cmd = SimCommand()
    self.seq = self.frame_id = self.step_i = 0
    self.prev_dev_vel = None
    self.sim_time = 0.
    self.reset()
    if not args.headless:
      set_camera_view(eye=list(FOLLOW_EYE), target=list(FOLLOW_TARGET))

  def _create_camera(self, stage):
    from isaacsim.sensors.camera import Camera
    path = f"{self.paths['base']}/device_camera"
    w, h = self.cam_p.render_width, self.cam_p.render_height
    # Camera class "world" axes: +X forward, +Z up -> identity looks along the body's +X.
    # Lens on the front face of the device box (the IMU stays at the box centre).
    ox, oy, oz = self.p.device_offset_m
    lens = (ox + self.p.device_size_m[0] / 2. + 0.005, oy, oz)
    self.camera = Camera(prim_path=path, resolution=(w, h), translation=np.array(lens),
                         orientation=np.array([1., 0., 0., 0.]))
    cam = UsdGeom.Camera(stage.GetPrimAtPath(path))
    h_ap = 20.955
    cam.GetHorizontalApertureAttr().Set(h_ap)
    cam.GetVerticalApertureAttr().Set(h_ap * h / w)
    cam.GetFocalLengthAttr().Set(h_ap / (2. * math.tan(math.radians(self.cam_p.horizontal_fov_deg) / 2.)))
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 1000.))

  # ---------------------------------------------------------------------------
  def reset(self):
    q = quat_from_rpy_nwu(0., math.radians(args.start_tilt_deg), 0.)
    z = self.p.wheel_radius_m + 0.002
    self.body.set_world_pose(position=np.array([0., 0., z]), orientation=np.array(q))
    self.body.set_linear_velocity(np.zeros(3))
    self.body.set_angular_velocity(np.zeros(3))
    self.body.set_joint_velocities(np.zeros(self.body.num_dof))
    self.body.set_joint_efforts(np.zeros(self.body.num_dof))
    for m in self.motors:
      m.reset()
    self.on_stand = not args.no_stand
    self.stand_pose = (np.array([0., 0., z]), np.array(q))
    self.fallen_since = None
    self.prev_dev_vel = None

  def wheel_forward_omega(self):
    # Joint axis is +Y (left) and the joint angle is wheel relative to base. A positive spin
    # about +Y rolls the wheel toward +X (forward), so forward = +joint velocity. The reaction
    # on the base is about -Y (nose up), as on the real body.
    jv = self.body.get_joint_velocities()
    return [float(jv[i]) for i in self.dof]

  def apply_motors(self):
    if self.on_stand and (self.cmd.torque_l != 0. or self.cmd.torque_r != 0.):
      self.on_stand = False
    omega = self.wheel_forward_omega()
    efforts = np.zeros(self.body.num_dof)
    for k, cmd in enumerate((self.cmd.torque_l, self.cmd.torque_r)):
      efforts[self.dof[k]] = self.motors[k].step(cmd, omega[k], self.physics_dt)
    self.body.set_joint_efforts(efforts)
    if self.on_stand:  # kickstand: hold the base still until the motors are first commanded
      self.body.set_world_pose(*self.stand_pose)
      self.body.set_linear_velocity(np.zeros(3))
      self.body.set_angular_velocity(np.zeros(3))

  def make_state(self, dt: float) -> SimState:
    pos, quat = self.body.get_world_pose()
    q = tuple(float(x) for x in quat)
    v = [float(x) for x in self.body.get_linear_velocity()]
    w = [float(x) for x in self.body.get_angular_velocity()]
    rot = quat_to_matrix(q)
    r_dev = mat_vec(rot, self.p.device_offset_m)
    wxr = cross(w, r_dev)
    v_dev = (v[0] + wxr[0], v[1] + wxr[1], v[2] + wxr[2])
    if self.prev_dev_vel is None:
      a_dev = (0., 0., 0.)
    else:
      a_dev = tuple((v_dev[i] - self.prev_dev_vel[i]) / dt for i in range(3))
    self.prev_dev_vel = v_dev

    accel = flu_to_frd(specific_force_body_flu(q, a_dev))
    gyro = flu_to_frd(mat_t_vec(rot, w))
    rpy = rpy_ned_from_quat_nwu(q)
    omega = self.wheel_forward_omega()
    fallen = abs(rpy[1]) > FALL_PITCH or abs(rpy[0]) > FALL_PITCH
    return SimState(
      seq=self.seq, sim_time=self.sim_time,
      wheel_rpm=(omega[0] * RAD_S_TO_RPM, omega[1] * RAD_S_TO_RPM),
      accel_frd=accel, gyro_frd=gyro, rpy_ned=rpy,
      pos_ned=nwu_to_ned([float(x) for x in pos]), vel_ned=nwu_to_ned(v),
      battery_v=self.p.motor.battery_voltage_v,
      fault=FAULT_FALLEN if fallen else 0,
      camera_frame_id=self.frame_id - 1,
    )

  def follow_camera(self):
    """Chase view for the GUI: keep the same offset from the body, in world axes."""
    pos, _ = self.body.get_world_pose()
    p = [float(x) for x in pos]
    set_camera_view(eye=[p[i] + FOLLOW_EYE[i] for i in range(3)],
                    target=[p[0] + FOLLOW_TARGET[0], p[1] + FOLLOW_TARGET[1], FOLLOW_TARGET[2]])

  def publish_camera(self):
    rgba = self.camera.get_rgba()
    if rgba is None or rgba.size == 0 or rgba.ndim != 3:
      return
    self.cam_shm.write(np.ascontiguousarray(rgba[..., :3]).tobytes(), self.frame_id, self.sim_time)
    self.frame_id += 1

  # ---------------------------------------------------------------------------
  def run(self):
    print(f"comma body sim: physics {args.physics_hz} Hz, state {STATE_HZ} Hz, "
          f"camera {'off' if self.camera is None else f'{self.cam_p.fps:.0f} Hz'}")
    state_dt = self.steps_per_state * self.physics_dt
    next_t = time.monotonic()
    last_print = 0.
    while simulation_app.is_running():
      for raw in self.ep.recv_all():
        c = SimCommand.unpack(raw)
        if c is not None:
          self.cmd = c
          if c.flags & FLAG_RESET:
            self.reset()

      for _ in range(self.steps_per_state):
        self.apply_motors()
        self.step_i += 1
        render = self.step_i % self.steps_per_frame == 0
        self.world.step(render=render)
        self.sim_time += self.physics_dt
        if render and self.camera is not None:
          self.publish_camera()

      st = self.make_state(state_dt)
      self.ep.send(st.pack())
      self.seq += 1
      if not args.headless and not args.no_follow and self.seq % 5 == 0:
        self.follow_camera()

      if st.fault & FAULT_FALLEN:
        self.fallen_since = self.fallen_since or time.monotonic()
        if args.auto_reset > 0 and time.monotonic() - self.fallen_since > args.auto_reset:
          print("fallen -> reset")
          self.reset()
      else:
        self.fallen_since = None

      if time.monotonic() - last_print > 1.:
        last_print = time.monotonic()
        print(f"t={self.sim_time:7.2f}s pitch={math.degrees(st.rpy_ned[1]):6.2f}deg "
              f"rpm=({st.wheel_rpm[0]:5.0f},{st.wheel_rpm[1]:5.0f}) cmd=({self.cmd.torque_l:5.0f},{self.cmd.torque_r:5.0f})"
              + ("  FALLEN" if st.fault else "") + ("  ON STAND" if self.on_stand else ""), flush=True)

      # keep real time: openpilot runs on wall clock
      next_t += state_dt
      sleep = next_t - time.monotonic()
      if sleep > 0:
        time.sleep(sleep)
      elif sleep < -0.25:
        next_t = time.monotonic()

  def close(self):
    self.ep.close()
    if self.camera is not None:
      self.cam_shm.close()


if __name__ == "__main__":
  sim = BodySim()
  try:
    sim.run()
  except KeyboardInterrupt:
    pass
  finally:
    sim.close()
    simulation_app.close()
