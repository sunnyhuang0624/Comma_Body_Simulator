"""Wire protocol between a sim backend and the openpilot bridge (stdlib only).

The physics process (Isaac Sim, Python 3.11) cannot import openpilot's cereal, so it
talks to the bridge (openpilot venv) over:

  * UDP  sim -> bridge : SimState     (one packet per IMU/CAN tick, ~100 Hz)
  * UDP  bridge -> sim : SimCommand   (motor torque commands, as sent on TORQUE_CMD)
  * POSIX shared memory: latest RGB camera frame, guarded by a seqlock counter

In this split the sim is the hardware (motors, IMU, camera) and the bridge plays panda.
"""
import socket
import struct
from dataclasses import dataclass, field
from multiprocessing import shared_memory
from typing import Optional, Tuple

STATE_PORT = 50411
CMD_PORT = 50412
CAMERA_SHM_NAME = "comma_body_sim_cam"

FLAG_RESET = 1
FAULT_FALLEN = 1


@dataclass
class SimState:
  seq: int = 0
  sim_time: float = 0.
  wheel_rpm: Tuple[float, float] = (0., 0.)          # left, right; motor relative to body, + = forward
  accel_frd: Tuple[float, float, float] = (0., 0., -9.81)  # specific force at the device, m/s^2
  gyro_frd: Tuple[float, float, float] = (0., 0., 0.)      # rad/s
  rpy_ned: Tuple[float, float, float] = (0., 0., 0.)       # ground truth device orientation
  pos_ned: Tuple[float, float, float] = (0., 0., 0.)
  vel_ned: Tuple[float, float, float] = (0., 0., 0.)
  battery_v: float = 36.
  fault: int = 0
  camera_frame_id: int = -1

  _FMT = "<4sIdffffffffffffffffffBi"
  MAGIC = b"CBS1"

  def pack(self) -> bytes:
    return struct.pack(self._FMT, self.MAGIC, self.seq & 0xFFFFFFFF, self.sim_time, *self.wheel_rpm,
                       *self.accel_frd, *self.gyro_frd, *self.rpy_ned, *self.pos_ned, *self.vel_ned,
                       self.battery_v, self.fault, self.camera_frame_id)

  @classmethod
  def unpack(cls, data: bytes) -> Optional["SimState"]:
    if len(data) != struct.calcsize(cls._FMT):
      return None
    f = struct.unpack(cls._FMT, data)
    if f[0] != cls.MAGIC:
      return None
    return cls(seq=f[1], sim_time=f[2], wheel_rpm=f[3:5], accel_frd=f[5:8], gyro_frd=f[8:11],
               rpy_ned=f[11:14], pos_ned=f[14:17], vel_ned=f[17:20], battery_v=f[20], fault=f[21],
               camera_frame_id=f[22])


@dataclass
class SimCommand:
  seq: int = 0
  torque_l: float = 0.   # firmware counts, [-1000, 1000]
  torque_r: float = 0.
  flags: int = 0

  _FMT = "<4sIffI"
  MAGIC = b"CBC1"

  def pack(self) -> bytes:
    return struct.pack(self._FMT, self.MAGIC, self.seq & 0xFFFFFFFF, self.torque_l, self.torque_r, self.flags)

  @classmethod
  def unpack(cls, data: bytes) -> Optional["SimCommand"]:
    if len(data) != struct.calcsize(cls._FMT):
      return None
    f = struct.unpack(cls._FMT, data)
    if f[0] != cls.MAGIC:
      return None
    return cls(seq=f[1], torque_l=f[2], torque_r=f[3], flags=f[4])


class UdpEndpoint:
  """Non-blocking UDP socket that keeps only the newest datagram when drained."""

  def __init__(self, bind_port: int, send_port: int, host: str = "127.0.0.1"):
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind((host, bind_port))
    self.sock.setblocking(False)
    self.dest = (host, send_port)

  def send(self, payload: bytes) -> None:
    try:
      self.sock.sendto(payload, self.dest)
    except OSError:
      pass  # peer not up yet

  def recv_all(self):
    out = []
    while True:
      try:
        out.append(self.sock.recv(4096))
      except (BlockingIOError, InterruptedError):
        return out
      except ConnectionRefusedError:
        continue

  def close(self) -> None:
    self.sock.close()


def sim_endpoint(host: str = "127.0.0.1") -> UdpEndpoint:
  return UdpEndpoint(CMD_PORT, STATE_PORT, host)


def bridge_endpoint(host: str = "127.0.0.1") -> UdpEndpoint:
  return UdpEndpoint(STATE_PORT, CMD_PORT, host)


# ---- camera shared memory ----------------------------------------------------
# header: seq (u64, odd while writing), width, height, frame_id (u32), sim_time (f64)
_CAM_HDR = struct.Struct("<QIIId")


@dataclass
class CameraShm:
  width: int
  height: int
  create: bool = False
  name: str = CAMERA_SHM_NAME
  _shm: shared_memory.SharedMemory = field(init=False, repr=False)
  _seq: int = field(init=False, default=0)

  def __post_init__(self):
    size = _CAM_HDR.size + self.width * self.height * 3
    if self.create:
      try:
        old = shared_memory.SharedMemory(name=self.name)
        old.close()
        old.unlink()
      except FileNotFoundError:
        pass
      self._shm = shared_memory.SharedMemory(name=self.name, create=True, size=size)
      _CAM_HDR.pack_into(self._shm.buf, 0, 0, self.width, self.height, 0, 0.)
    else:
      self._shm = shared_memory.SharedMemory(name=self.name)
      # Python's resource tracker would unlink the segment when this reader exits.
      try:
        from multiprocessing import resource_tracker
        resource_tracker.unregister(self._shm._name, "shared_memory")  # type: ignore[attr-defined]
      except Exception:
        pass
      _, self.width, self.height, _, _ = _CAM_HDR.unpack_from(self._shm.buf, 0)

  def write(self, rgb: bytes, frame_id: int, sim_time: float) -> None:
    n = self.width * self.height * 3
    self._seq += 1  # odd: writing
    _CAM_HDR.pack_into(self._shm.buf, 0, self._seq, self.width, self.height, frame_id, sim_time)
    self._shm.buf[_CAM_HDR.size:_CAM_HDR.size + n] = rgb[:n]
    self._seq += 1  # even: done
    _CAM_HDR.pack_into(self._shm.buf, 0, self._seq, self.width, self.height, frame_id, sim_time)

  def read(self, last_frame_id: int = -1) -> Optional[Tuple[int, float, bytes]]:
    """Return (frame_id, sim_time, rgb bytes) if a new, consistent frame is available."""
    seq0, w, h, frame_id, t = _CAM_HDR.unpack_from(self._shm.buf, 0)
    if seq0 == 0 or seq0 & 1 or frame_id == last_frame_id:
      return None
    data = bytes(self._shm.buf[_CAM_HDR.size:_CAM_HDR.size + w * h * 3])
    seq1 = _CAM_HDR.unpack_from(self._shm.buf, 0)[0]
    if seq1 != seq0:
      return None
    return frame_id, t, data

  def close(self) -> None:
    self._shm.close()
    if self.create:
      try:
        self._shm.unlink()
      except FileNotFoundError:
        pass
