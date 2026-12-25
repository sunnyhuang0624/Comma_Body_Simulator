"""Hub motor + FOC firmware model: TORQUE_CMD counts -> wheel torque (Nm).

Stdlib only (shared by the Isaac and lite backends).
"""
import math

from bodysim.body_params import MotorParams


def _clip(x: float, lo: float, hi: float) -> float:
  return lo if x < lo else hi if x > hi else x


class MotorModel:
  def __init__(self, params: MotorParams):
    self.p = params
    self.current_a = 0.

  def reset(self) -> None:
    self.current_a = 0.

  def current_limit(self, omega_rad_s: float, sign: float) -> float:
    """Maximum achievable current in the direction `sign`, limited by back-EMF."""
    p = self.p
    back_emf = p.kt_nm_per_a * omega_rad_s
    headroom = sign * p.battery_voltage_v - back_emf
    return max(0., sign * headroom / p.phase_resistance_ohm)

  def step(self, cmd: float, omega_rad_s: float, dt: float) -> float:
    """Advance the current loop by dt and return the torque on the wheel (Nm).

    cmd: firmware torque command in counts, [-max_cmd, max_cmd].
    omega_rad_s: wheel angular velocity relative to the body.
    """
    p = self.p
    cmd = _clip(cmd, -p.max_cmd, p.max_cmd)
    target = cmd / p.max_cmd * p.max_current_a
    if target != 0.:
      sign = 1. if target > 0. else -1.
      target = sign * min(abs(target), self.current_limit(omega_rad_s, sign))

    alpha = 1. - math.exp(-dt / p.current_time_constant_s) if p.current_time_constant_s > 0. else 1.
    self.current_a += alpha * (target - self.current_a)

    torque = p.kt_nm_per_a * self.current_a
    torque -= p.viscous_friction_nm_s * omega_rad_s
    if omega_rad_s != 0.:
      torque -= math.copysign(p.coulomb_friction_nm, omega_rad_s)
    return torque
