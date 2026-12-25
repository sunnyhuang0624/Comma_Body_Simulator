"""Physical parameters of the two-wheel comma body.

Stdlib only: this module is imported both by the openpilot bridge (Python 3.8 venv)
and by the Isaac Sim process (Isaac's bundled Python 3.11).

Values marked PLACEHOLDER are estimates until the CAD (mass properties) is imported
and the motor model is fit against real body logs.
"""
import math
from dataclasses import dataclass, field
from typing import Tuple

# From selfdrive/car/body/values.py: wheel surface speed (m/s) per motor rpm.
SPEED_FROM_RPM = 0.008587


@dataclass
class MotorParams:
  # Hoverboard hub motor driven by the body's FOC firmware in torque mode.
  # The firmware maps TORQUE_CMD [-1000, 1000] to a phase-current setpoint.
  max_cmd: float = 1000.
  max_current_a: float = 15.          # PLACEHOLDER: current at |cmd| == 1000
  kt_nm_per_a: float = 0.64           # PLACEHOLDER: ~15 rpm/V hub motor
  battery_voltage_v: float = 36.
  phase_resistance_ohm: float = 0.25  # PLACEHOLDER
  current_time_constant_s: float = 0.004
  viscous_friction_nm_s: float = 0.02  # PLACEHOLDER: bearing/tyre losses per rad/s
  coulomb_friction_nm: float = 0.05    # PLACEHOLDER


@dataclass
class BodyParams:
  # Geometry (body frame: x forward, y left, z up, origin at axle centre).
  wheel_radius_m: float = SPEED_FROM_RPM * 60. / (2. * math.pi)  # ~0.082 m (6.5" hub wheel)
  wheel_width_m: float = 0.055
  track_width_m: float = 0.406        # CarParams.wheelbase in selfdrive/car/body/interface.py

  # Mass properties.
  total_mass_kg: float = 9.0          # CarParams.mass
  wheel_mass_kg: float = 1.9          # PLACEHOLDER: hub motor + tyre, each
  base_com_height_m: float = 0.12     # PLACEHOLDER: base COM above axle
  base_com_forward_m: float = 0.0
  base_pitch_inertia_kgm2: float = 0.25  # PLACEHOLDER: about COM
  base_yaw_inertia_kgm2: float = 0.20    # PLACEHOLDER: about COM

  # Placeholder shapes used until the CAD is imported (also used as colliders).
  deck_size_m: Tuple[float, float, float] = (0.16, 0.30, 0.08)  # under/around axle
  stick_height_m: float = 0.62
  stick_radius_m: float = 0.012
  # comma 3/3X on top of the stick, looking forward.
  device_offset_m: Tuple[float, float, float] = (0.03, 0.0, 0.70)
  device_size_m: Tuple[float, float, float] = (0.03, 0.15, 0.075)

  # Contact.
  tyre_static_friction: float = 1.0
  tyre_dynamic_friction: float = 0.8

  motor: MotorParams = field(default_factory=MotorParams)

  @property
  def base_mass_kg(self) -> float:
    return self.total_mass_kg - 2. * self.wheel_mass_kg

  @property
  def wheel_inertia_kgm2(self) -> float:
    # Hub motor: most mass near the rim (stator is on the axle, rotor is the rim).
    return 0.7 * self.wheel_mass_kg * self.wheel_radius_m ** 2


@dataclass
class CameraParams:
  # openpilot always receives 1928x1208 NV12; the sim may render smaller and upscale.
  out_width: int = 1928
  out_height: int = 1208
  render_width: int = 964
  render_height: int = 604
  horizontal_fov_deg: float = 120.  # wide road camera; CARLA bridge uses the same
  fps: float = 20.


DEFAULT_BODY = BodyParams()
DEFAULT_CAMERA = CameraParams()
