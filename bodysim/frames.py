"""Frame conventions shared by the sim backends and the bridge (stdlib only).

Sim world frame: x = north, y = west, z = up (right-handed, Z-up like Isaac Sim).
Sim body frame:  x = forward, y = left, z = up (FLU), origin at the axle centre.

openpilot uses NED for the world and FRD for the device. Converting FLU<->FRD and
NWU<->NED are both the same flip T = diag(1, -1, -1).

The comma 3/3X IMU (LSM6DS3) reports in its own chip frame; locationd maps it to
the device FRD frame with   device = (-v[2], -v[1], -v[0])   (locationd.cc), so the
inverse mapping is  v = (-d[2], -d[1], -d[0]).
"""
import math
from typing import Sequence, Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # (w, x, y, z)
GRAVITY = 9.81


def flu_to_frd(v: Sequence[float]) -> Vec3:
  return (v[0], -v[1], -v[2])


nwu_to_ned = flu_to_frd


def frd_to_imu_raw(v: Sequence[float]) -> Vec3:
  return (-v[2], -v[1], -v[0])


def quat_to_matrix(q: Quat):
  w, x, y, z = q
  return (
    (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
    (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
    (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
  )


def mat_vec(m, v: Sequence[float]) -> Vec3:
  return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))  # type: ignore


def mat_t_vec(m, v: Sequence[float]) -> Vec3:
  return tuple(m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2] for i in range(3))  # type: ignore


def rpy_ned_from_quat_nwu(q_world_body: Quat) -> Vec3:
  """Roll/pitch/yaw (ZYX, NED convention, rad) of the body given its sim-frame quaternion.

  pitch > 0 is nose up, yaw > 0 is turning right (clockwise seen from above).
  """
  r = quat_to_matrix(q_world_body)
  # R_ned_frd = T * R_nwu_flu * T with T = diag(1, -1, -1)
  s = (1., -1., -1.)
  m = [[s[i] * r[i][j] * s[j] for j in range(3)] for i in range(3)]
  pitch = math.asin(max(-1., min(1., -m[2][0])))
  roll = math.atan2(m[2][1], m[2][2])
  yaw = math.atan2(m[1][0], m[0][0])
  return (roll, pitch, yaw)


def quat_from_rpy_nwu(roll: float, pitch: float, yaw: float) -> Quat:
  """Quaternion (w, x, y, z) for a ZYX rotation expressed in the sim (Z-up) frame."""
  cr, sr = math.cos(roll / 2), math.sin(roll / 2)
  cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
  cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
  return (
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  )


def specific_force_body_flu(q_world_body: Quat, accel_world: Sequence[float]) -> Vec3:
  """What an accelerometer at rest reads: a - g, expressed in the FLU body frame."""
  r = quat_to_matrix(q_world_body)
  f_world = (accel_world[0], accel_world[1], accel_world[2] + GRAVITY)
  return mat_t_vec(r, f_world)
