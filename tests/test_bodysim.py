#!/usr/bin/env python3
import math
import unittest

from bodysim.body_params import DEFAULT_BODY, SPEED_FROM_RPM
from bodysim.frames import (frd_to_imu_raw, quat_from_rpy_nwu, rpy_ned_from_quat_nwu,
                                         specific_force_body_flu, flu_to_frd)
from bodysim.motor_model import MotorModel
from bodysim.protocol import CameraShm, SimCommand, SimState
from lite.pendulum_sim import RAD_S_TO_RPM, PendulumBody


class TestFrames(unittest.TestCase):
  def test_nose_up_is_positive_ned_pitch(self):
    # In the Z-up sim frame, a negative rotation about +y (left) lifts the nose.
    q = quat_from_rpy_nwu(0., math.radians(-10.), 0.)
    roll, pitch, yaw = rpy_ned_from_quat_nwu(q)
    self.assertAlmostEqual(pitch, math.radians(10.), places=6)
    self.assertAlmostEqual(roll, 0., places=6)

  def test_left_turn_is_negative_ned_yaw(self):
    q = quat_from_rpy_nwu(0., 0., math.radians(30.))
    self.assertAlmostEqual(rpy_ned_from_quat_nwu(q)[2], math.radians(-30.), places=6)

  def test_accelerometer_at_rest(self):
    f = flu_to_frd(specific_force_body_flu((1., 0., 0., 0.), (0., 0., 0.)))
    self.assertAlmostEqual(f[2], -9.81)
    # locationd's own "device fell" check expects ~(+g, 0, 0) in the raw chip frame
    raw = frd_to_imu_raw(f)
    self.assertAlmostEqual(raw[0], 9.81)
    # and locationd maps raw back to device frame with (-v2, -v1, -v0)
    self.assertEqual((-raw[2], -raw[1], -raw[0]), f)


class TestProtocol(unittest.TestCase):
  def test_state_roundtrip(self):
    s = SimState(seq=7, sim_time=1.5, wheel_rpm=(10., -3.), accel_frd=(.1, .2, -9.8), gyro_frd=(.3, .4, .5),
                 rpy_ned=(.01, .02, .03), pos_ned=(1., 2., 3.), vel_ned=(4., 5., 6.), battery_v=37.,
                 fault=1, camera_frame_id=42)
    s2 = SimState.unpack(s.pack())
    for f in ("seq", "fault", "camera_frame_id"):
      self.assertEqual(getattr(s, f), getattr(s2, f))
    for a, b in zip(s.accel_frd + s.rpy_ned + s.vel_ned, s2.accel_frd + s2.rpy_ned + s2.vel_ned):
      self.assertAlmostEqual(a, b, places=5)
    self.assertIsNone(SimState.unpack(b"garbage"))

  def test_command_roundtrip(self):
    c = SimCommand.unpack(SimCommand(3, 120., -45., 1).pack())
    self.assertEqual((c.seq, c.torque_l, c.torque_r, c.flags), (3, 120., -45., 1))

  def test_camera_shm(self):
    w, h = 8, 4
    writer = CameraShm(w, h, create=True, name="comma_body_sim_cam_test")
    try:
      reader = CameraShm(0, 0, name="comma_body_sim_cam_test")
      self.assertIsNone(reader.read())
      writer.write(bytes(range(w * h * 3)), 5, 0.25)
      fid, t, data = reader.read()
      self.assertEqual((fid, t, data), (5, 0.25, bytes(range(w * h * 3))))
      self.assertIsNone(reader.read(last_frame_id=5))
      reader.close()
    finally:
      writer.close()


class TestMotorModel(unittest.TestCase):
  def test_torque_sign_and_saturation(self):
    m = MotorModel(DEFAULT_BODY.motor)
    for _ in range(100):
      tq = m.step(1000., 0., 0.001)
    p = DEFAULT_BODY.motor
    self.assertAlmostEqual(tq, p.kt_nm_per_a * p.max_current_a, delta=0.01)
    m.reset()
    for _ in range(100):
      tq = m.step(-5000., 0., 0.001)
    self.assertLess(tq, 0.)

  def test_back_emf_limits_torque(self):
    m = MotorModel(DEFAULT_BODY.motor)
    no_load = DEFAULT_BODY.motor.battery_voltage_v / DEFAULT_BODY.motor.kt_nm_per_a
    for _ in range(100):
      tq = m.step(1000., no_load * 1.01, 0.001)
    self.assertLess(tq, 0.)


class TestPendulum(unittest.TestCase):
  def test_wheel_radius_matches_openpilot(self):
    self.assertAlmostEqual(DEFAULT_BODY.wheel_radius_m * 2 * math.pi / 60., SPEED_FROM_RPM)

  def test_falls_forward_without_control(self):
    b = PendulumBody(DEFAULT_BODY, start_tilt_deg=2.)
    for _ in range(3000):
      b.step(0., 0., 0.001)
    self.assertTrue(b.fallen)
    self.assertGreater(b.theta, 0.)

  def test_balances_with_openpilot_carcontroller(self):
    """Close the loop with the real selfdrive/car/body CarController at 100 Hz."""
    from cereal import car
    from selfdrive.car.body.carcontroller import CarController
    from selfdrive.car.body.values import DBC, CAR

    class CS:
      out = car.CarState.new_message()

    cc_ctrl = CarController(DBC[CAR.BODY]["pt"], None, None)
    b = PendulumBody(DEFAULT_BODY, start_tilt_deg=3.)
    cmd = (0, 0)
    for i in range(1000):  # 10 s
      st = b.state(i, -1)
      CS.out.wheelSpeeds.fl = st.wheel_rpm[0]
      CS.out.wheelSpeeds.fr = st.wheel_rpm[1]
      CC = car.CarControl.new_message()
      CC.enabled = True
      CC.orientationNED = list(st.rpy_ned)
      CC.angularVelocity = list(st.gyro_frd)
      CC.actuators.accel = 2.0 if 300 <= i < 600 else 0.  # joystick forward for 3 s
      act, _ = cc_ctrl.update(CC, CS, 0)
      cmd = (act.accel, act.steer)
      for _ in range(10):
        b.step(cmd[0], cmd[1], 0.001)
    self.assertFalse(b.fallen)
    self.assertLess(abs(b.theta), math.radians(3.))
    self.assertGreater(b.x, 0.3)  # moved forward when commanded
    self.assertLess(abs(b.wheel_rel_omega()[0]) * RAD_S_TO_RPM, 60.)


if __name__ == "__main__":
  unittest.main()
