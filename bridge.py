#!/usr/bin/env python3
"""Bridge between a comma body sim backend (Isaac Sim or lite) and openpilot.

The bridge stands in for the hardware openpilot normally talks to:
  * panda      -> publishes `can` (MOTORS_DATA, VAR_VALUES, BODY_DATA) and `pandaStates`,
                  decodes TORQUE_CMD from `sendcan` and forwards it to the sim
  * sensord    -> publishes `accelerometer` / `gyroscope` (LSM6DS3 chip frame)
  * camerad    -> serves the wide road camera over VisionIPC (NV12, 1928x1208)
  * optionally locationd -> publishes ground-truth `liveLocationKalman` (--truth_localizer)
"""
import argparse
import math
import os
import select
import sys
import threading
import time
from typing import List, Optional

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__))))  # repo root
from bodysim.paths import add_openpilot_to_path  # noqa: E402

add_openpilot_to_path()

import cereal.messaging as messaging  # noqa: E402
from cereal import log
from cereal.visionipc import VisionIpcServer, VisionStreamType
from common.params import Params
from common.realtime import DT_DMON
from opendbc.can.packer import CANPacker
from selfdrive.boardd.boardd_api_impl import can_list_to_can_capnp  # pylint: disable=no-name-in-module,import-error
from selfdrive.car.body.values import DBC, CAR
from selfdrive.test.helpers import set_params_enabled
from bodysim.body_params import DEFAULT_CAMERA
from bodysim.frames import frd_to_imu_raw
from bodysim.protocol import FLAG_RESET, CameraShm, SimCommand, SimState, bridge_endpoint

W, H = DEFAULT_CAMERA.out_width, DEFAULT_CAMERA.out_height
TORQUE_CMD_ADDR = 592
SENDCAN_TIMEOUT = 0.2   # s without sendcan -> zero torque (like the body firmware's CAN timeout)
STATE_TIMEOUT = 0.5     # s without sim state -> stop publishing sensors/CAN

# LSM6DS3 sensor ids/types expected by locationd (selfdrive/sensord/sensors/constants.h)
SENSOR_ACCELEROMETER, SENSOR_TYPE_ACCELEROMETER = 1, 1
SENSOR_GYRO_UNCALIBRATED, SENSOR_TYPE_GYROSCOPE_UNCALIBRATED = 5, 16


def decode_torque_cmd(sendcan_msgs: List[bytes]) -> Optional[tuple]:
  """Return (torque_l, torque_r) from the newest TORQUE_CMD in raw sendcan messages."""
  out = None
  for raw in sendcan_msgs:
    evt = messaging.log_from_bytes(raw)
    for c in evt.sendcan:
      if c.address == TORQUE_CMD_ADDR and len(c.dat) >= 4:
        d = c.dat
        out = (int.from_bytes(d[0:2], "big", signed=True), int.from_bytes(d[2:4], "big", signed=True))
  return out


class Nv12Converter:
  """RGB (any size) -> NV12 at W x H using nearest-neighbour upscaling and BT.601 integer math."""

  def __init__(self, src_w: int, src_h: int):
    self.src_w, self.src_h = src_w, src_h
    self.y_rows = (np.arange(H) * src_h // H)[:, None]
    self.y_cols = (np.arange(W) * src_w // W)[None, :]
    self.uv_rows = (np.arange(0, H, 2) * src_h // H)[:, None]
    self.uv_cols = (np.arange(0, W, 2) * src_w // W)[None, :]

  def convert(self, rgb_bytes: bytes) -> bytes:
    rgb = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape(self.src_h, self.src_w, 3).astype(np.int32)
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    y_small = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16
    y = y_small[self.y_rows, self.y_cols].astype(np.uint8)
    rs, gs, bs = r[self.uv_rows, self.uv_cols], g[self.uv_rows, self.uv_cols], b[self.uv_rows, self.uv_cols]
    u = ((-38 * rs - 74 * gs + 112 * bs + 128) >> 8) + 128
    v = ((112 * rs - 94 * gs - 18 * bs + 128) >> 8) + 128
    uv = np.empty((H // 2, W), dtype=np.uint8)
    uv[:, 0::2] = np.clip(u, 0, 255)
    uv[:, 1::2] = np.clip(v, 0, 255)
    return y.tobytes() + uv.tobytes()


class Camerad:
  def __init__(self):
    self.pm = messaging.PubMaster(["wideRoadCameraState"])
    self.server = VisionIpcServer("camerad")
    self.server.create_buffers(VisionStreamType.VISION_STREAM_WIDE_ROAD, 5, False, W, H)
    self.server.start_listener()
    self.frame_id = 0
    self.blank = (np.full(W * H, 16, np.uint8).tobytes() + np.full(W * H // 2, 128, np.uint8).tobytes())

  def send(self, nv12: bytes) -> None:
    eof = int(self.frame_id * 0.05 * 1e9)
    self.server.send(VisionStreamType.VISION_STREAM_WIDE_ROAD, nv12, self.frame_id, eof, eof)
    dat = messaging.new_message("wideRoadCameraState")
    dat.wideRoadCameraState = {"frameId": self.frame_id, "transform": [1., 0., 0., 0., 1., 0., 0., 0., 1.]}
    self.pm.send("wideRoadCameraState", dat)
    self.frame_id += 1


def camera_thread(exit_event: threading.Event, blank_camera: bool):
  camerad = Camerad()
  shm, conv, last_id = None, None, -1
  next_t = time.monotonic()
  while not exit_event.is_set():
    if blank_camera:
      camerad.send(camerad.blank)
      next_t += 1. / DEFAULT_CAMERA.fps
      time.sleep(max(0., next_t - time.monotonic()))
      continue

    if shm is None:
      try:
        shm = CameraShm(0, 0)
        conv = Nv12Converter(shm.width, shm.height)
        print(f"bridge: camera connected ({shm.width}x{shm.height} -> {W}x{H})")
      except FileNotFoundError:
        time.sleep(0.5)
        continue
    frame = shm.read(last_id)
    if frame is None:
      time.sleep(0.003)
      continue
    last_id = frame[0]
    camerad.send(conv.convert(frame[2]))
  if shm is not None:
    shm.close()


def panda_and_peripheral_thread(exit_event: threading.Event):
  pm = messaging.PubMaster(["pandaStates", "peripheralState"])
  params = Params()
  while not exit_event.is_set():
    # boardd's handshake: car fingerprinting waits for this after its OBD queries (fw_versions.py)
    if params.get_bool("FirmwareObdQueryDone") and not params.get_bool("ObdMultiplexingDisabled"):
      params.put_bool("ObdMultiplexingDisabled", True)

    dat = messaging.new_message("pandaStates", 1)
    dat.valid = True
    dat.pandaStates[0] = {
      "ignitionLine": True,
      "pandaType": "blackPanda",
      "controlsAllowed": True,
      "safetyModel": "body",
    }
    pm.send("pandaStates", dat)

    dat = messaging.new_message("peripheralState")
    dat.valid = True
    dat.peripheralState = {"pandaType": log.PandaState.PandaType.blackPanda, "voltage": 12000,
                           "current": 5678, "fanSpeedRpm": 1000}
    pm.send("peripheralState", dat)
    time.sleep(0.5)


def fake_driver_monitoring_thread(exit_event: threading.Event):
  pm = messaging.PubMaster(["driverStateV2", "driverMonitoringState"])
  while not exit_event.is_set():
    dat = messaging.new_message("driverStateV2")
    dat.driverStateV2.leftDriverData.faceOrientation = [0., 0., 0.]
    dat.driverStateV2.leftDriverData.faceProb = 1.0
    dat.driverStateV2.rightDriverData.faceOrientation = [0., 0., 0.]
    dat.driverStateV2.rightDriverData.faceProb = 1.0
    pm.send("driverStateV2", dat)

    dat = messaging.new_message("driverMonitoringState")
    dat.driverMonitoringState = {"faceDetected": True, "isDistracted": False, "awarenessStatus": 1.}
    pm.send("driverMonitoringState", dat)
    time.sleep(DT_DMON)


class BodyBridge:
  def __init__(self, args):
    self.args = args
    services = ["can", "accelerometer", "gyroscope"]
    if args.truth_localizer:
      services.append("liveLocationKalman")
    self.pm = messaging.PubMaster(services)
    self.sendcan = messaging.sub_sock("sendcan", conflate=False, timeout=0)
    self.sm = messaging.SubMaster(["controlsState", "carControl"])
    self.packer = CANPacker(DBC[CAR.BODY]["pt"])
    self.ep = bridge_endpoint(args.host)
    self.exit_event = threading.Event()
    self.reset_requested = False

    self.can_idx = 0
    self.torque = (0, 0)
    self.last_sendcan_t = 0.
    self.last_state: Optional[SimState] = None
    self.last_state_t = 0.
    self.cmd_seq = 0

  # --- openpilot -> sim ---------------------------------------------------------
  def forward_commands(self, now: float) -> None:
    t = decode_torque_cmd(messaging.drain_sock_raw(self.sendcan))
    if t is not None:
      self.torque = t
      self.last_sendcan_t = now
    if now - self.last_sendcan_t > SENDCAN_TIMEOUT:
      self.torque = (0, 0)

    flags = 0
    if self.reset_requested:
      flags |= FLAG_RESET
      self.reset_requested = False
    self.ep.send(SimCommand(self.cmd_seq, float(self.torque[0]), float(self.torque[1]), flags).pack())
    self.cmd_seq += 1

  # --- sim -> openpilot ---------------------------------------------------------
  def publish_can(self, s: SimState) -> None:
    i = self.can_idx
    msgs = [self.packer.make_can_msg("MOTORS_DATA", 0, {
      "SPEED_L": int(round(s.wheel_rpm[0])),
      "SPEED_R": int(round(s.wheel_rpm[1])),
      "COUNTER": i % 16,
    })]
    if i % 10 == 0:
      msgs.append(self.packer.make_can_msg("VAR_VALUES", 0, {
        "IGNITION": 1, "ENABLE_MOTORS": 1, "FAULT": 0, "MOTOR_ERR_L": 0, "MOTOR_ERR_R": 0,
      }))
    if i % 100 == 0:
      pct = int(np.clip((s.battery_v - 30.) / (42. - 30.) * 100., 0, 100))
      msgs.append(self.packer.make_can_msg("BODY_DATA", 0, {
        "MCU_TEMP": 35., "BATT_VOLTAGE": s.battery_v, "BATT_PERCENTAGE": pct, "CHARGER_CONNECTED": 0,
      }))
    self.pm.send("can", can_list_to_can_capnp(msgs))
    self.can_idx += 1

  def publish_imu(self, s: SimState) -> None:
    ts = int(time.monotonic() * 1e9)

    dat = messaging.new_message("accelerometer")
    dat.accelerometer.sensor = SENSOR_ACCELEROMETER
    dat.accelerometer.type = SENSOR_TYPE_ACCELEROMETER
    dat.accelerometer.source = log.SensorEventData.SensorSource.lsm6ds3
    dat.accelerometer.timestamp = ts
    dat.accelerometer.init("acceleration")
    dat.accelerometer.acceleration.v = list(frd_to_imu_raw(s.accel_frd))
    self.pm.send("accelerometer", dat)

    dat = messaging.new_message("gyroscope")
    dat.gyroscope.sensor = SENSOR_GYRO_UNCALIBRATED
    dat.gyroscope.type = SENSOR_TYPE_GYROSCOPE_UNCALIBRATED
    dat.gyroscope.source = log.SensorEventData.SensorSource.lsm6ds3
    dat.gyroscope.timestamp = ts
    dat.gyroscope.init("gyroUncalibrated")
    dat.gyroscope.gyroUncalibrated.v = list(frd_to_imu_raw(s.gyro_frd))
    self.pm.send("gyroscope", dat)

  def publish_truth_localizer(self, s: SimState) -> None:
    roll, pitch, yaw = s.rpy_ned
    cy, sy = math.cos(yaw), math.sin(yaw)
    vn, ve, vd = s.vel_ned
    v_body = [cy * vn + sy * ve, -sy * vn + cy * ve, vd]

    def meas(v):
      return {"value": list(v), "std": [0.01] * len(v), "valid": True}

    dat = messaging.new_message("liveLocationKalman")
    dat.valid = True
    llk = dat.liveLocationKalman
    llk.positionGeodetic = meas([32.7157 + s.pos_ned[0] / 111111., -117.1611 + s.pos_ned[1] / 93000., 20.])
    llk.velocityNED = meas(s.vel_ned)
    llk.velocityCalibrated = meas(v_body)
    llk.velocityDevice = meas(v_body)
    llk.orientationNED = meas(s.rpy_ned)
    llk.calibratedOrientationNED = meas(s.rpy_ned)
    llk.angularVelocityCalibrated = meas(s.gyro_frd)
    llk.angularVelocityDevice = meas(s.gyro_frd)
    llk.accelerationCalibrated = meas([0., 0., 0.])
    llk.accelerationDevice = meas([0., 0., 0.])
    llk.status = "valid"
    llk.inputsOK = llk.sensorsOK = llk.posenetOK = llk.gpsOK = llk.deviceStable = True
    llk.unixTimestampMillis = int(time.time() * 1000)
    self.pm.send("liveLocationKalman", dat)

  # --- main loop ------------------------------------------------------------------
  def keyboard_thread(self):
    print("bridge: type 'r' + Enter to reset the body, 'q' + Enter to quit")
    while not self.exit_event.is_set():
      r, _, _ = select.select([sys.stdin], [], [], 0.2)
      if r:
        line = sys.stdin.readline().strip().lower()
        if line == "r":
          self.reset_requested = True
        elif line == "q":
          self.exit_event.set()

  def run(self):
    threads = [
      threading.Thread(target=camera_thread, args=(self.exit_event, self.args.blank_camera), daemon=True),
      threading.Thread(target=panda_and_peripheral_thread, args=(self.exit_event,), daemon=True),
      threading.Thread(target=fake_driver_monitoring_thread, args=(self.exit_event,), daemon=True),
    ]
    if sys.stdin.isatty():
      threads.append(threading.Thread(target=self.keyboard_thread, daemon=True))
    for t in threads:
      t.start()

    print(f"bridge: waiting for sim state on udp {self.ep.sock.getsockname()} ...")
    n, last_print, connected = 0, 0., False
    try:
      while not self.exit_event.is_set():
        r, _, _ = select.select([self.ep.sock], [], [], 0.02)
        now = time.monotonic()
        if r:
          for raw in self.ep.recv_all():
            st = SimState.unpack(raw)
            if st is None:
              continue
            self.last_state, self.last_state_t = st, now
            if not connected:
              print("bridge: sim connected")
              connected = True
            self.publish_can(st)
            self.publish_imu(st)
            if self.args.truth_localizer and n % self.args.llk_div == 0:
              self.publish_truth_localizer(st)
            n += 1
        elif connected and now - self.last_state_t > STATE_TIMEOUT:
          print("bridge: sim state lost")
          connected = False

        self.forward_commands(now)

        self.sm.update(0)
        if now - last_print > 1. and self.last_state is not None:
          last_print = now
          s = self.last_state
          cs = self.sm["controlsState"]
          print(f"sim t={s.sim_time:7.2f} pitch={math.degrees(s.rpy_ned[1]):6.2f}deg "
                f"rpm=({s.wheel_rpm[0]:5.0f},{s.wheel_rpm[1]:5.0f}) torque={self.torque} "
                f"engaged={self.sm['carControl'].enabled} state={cs.state} alert='{cs.alertText1}'")
    except KeyboardInterrupt:
      pass
    finally:
      self.exit_event.set()
      self.ep.close()


def setup_params(args):
  set_params_enabled()
  params = Params()
  msg = messaging.new_message("liveCalibration")
  msg.liveCalibration.validBlocks = 20
  msg.liveCalibration.rpyCalib = [0.0, 0.0, 0.0]
  params.put("CalibrationParams", msg.to_bytes())
  params.put_bool("WideCameraOnly", True)
  params.put_bool("JoystickDebugMode", True)
  params.put_bool("DisableLogging", True)


def main():
  parser = argparse.ArgumentParser(description="comma body sim <-> openpilot bridge")
  parser.add_argument("--host", default="127.0.0.1", help="address both UDP endpoints bind/send on")
  parser.add_argument("--truth_localizer", action="store_true",
                      help="publish ground-truth liveLocationKalman (run openpilot with locationd blocked)")
  parser.add_argument("--llk_div", type=int, default=1,
                      help="with --truth_localizer: publish every Nth sim tick (1 = 100 Hz, 5 = locationd's 20 Hz)")
  parser.add_argument("--blank_camera", action="store_true", help="send blank frames instead of sim camera")
  args = parser.parse_args()

  os.environ.setdefault("SIMULATION", "1")
  setup_params(args)
  BodyBridge(args).run()


if __name__ == "__main__":
  main()
