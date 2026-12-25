"""Builds the comma body articulation in a USD stage (Isaac Sim 5.x).

Physics is always defined here from BodyParams (masses, inertias, joints, simple
colliders), so the dynamics don't depend on how the CAD was modelled. CAD only provides
visuals: pass USD files (see convert_cad.py) and they are referenced under the links,
and the placeholder shapes are hidden.

Layout (body frame FLU, origin at the axle centre):

  <root>                       Xform, ArticulationRootAPI
    base_link                  rigid body: deck + stick + device colliders, explicit mass/COM/inertia
      visual/                  placeholder visuals or CAD reference
      device_camera            (created by body_sim.py)
    wheel_left / wheel_right   rigid bodies, sphere colliders (smooth rolling on any ground)
    joints/wheel_{left,right}  revolute about +Y, no drive: driven by joint efforts
"""
import math
from dataclasses import dataclass
from typing import Optional, Sequence

from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade

from bodysim.body_params import BodyParams


@dataclass
class CadVisual:
  usd_path: str
  translate: Sequence[float] = (0., 0., 0.)   # m, in link frame
  rotate_xyz_deg: Sequence[float] = (0., 0., 0.)
  scale: float = 1.0                           # e.g. 0.001 if the CAD is in mm


def _xform(stage, path: str, translate=(0., 0., 0.)) -> UsdGeom.Xform:
  x = UsdGeom.Xform.Define(stage, path)
  x.AddTranslateOp().Set(Gf.Vec3d(*translate))
  return x


def _color(gprim, rgb):
  gprim.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])


def _collider(prim, visible: bool):
  UsdPhysics.CollisionAPI.Apply(prim)
  if not visible:
    UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)


def _box(stage, path, size, center, rgb, collide=True, visible=True):
  cube = UsdGeom.Cube.Define(stage, path)
  cube.CreateSizeAttr(1.0)
  cube.AddTranslateOp().Set(Gf.Vec3d(*center))
  cube.AddScaleOp().Set(Gf.Vec3f(*size))
  _color(cube, rgb)
  if collide:
    _collider(cube.GetPrim(), visible)
  elif not visible:
    UsdGeom.Imageable(cube).CreatePurposeAttr(UsdGeom.Tokens.guide)
  return cube


def _cylinder(stage, path, radius, height, center, axis, rgb, collide=False, visible=True):
  cyl = UsdGeom.Cylinder.Define(stage, path)
  cyl.CreateRadiusAttr(radius)
  cyl.CreateHeightAttr(height)
  cyl.CreateAxisAttr(axis)
  cyl.AddTranslateOp().Set(Gf.Vec3d(*center))
  _color(cyl, rgb)
  if collide:
    _collider(cyl.GetPrim(), visible)
  elif not visible:
    UsdGeom.Imageable(cyl).CreatePurposeAttr(UsdGeom.Tokens.guide)
  return cyl


def _reference_cad(stage, path: str, cad: CadVisual):
  x = UsdGeom.Xform.Define(stage, path)
  x.AddTranslateOp().Set(Gf.Vec3d(*cad.translate))
  x.AddRotateXYZOp().Set(Gf.Vec3f(*cad.rotate_xyz_deg))
  x.AddScaleOp().Set(Gf.Vec3f(cad.scale, cad.scale, cad.scale))
  x.GetPrim().GetReferences().AddReference(cad.usd_path)
  # visuals only: make sure CAD never brings its own physics
  for p in stage.Traverse():
    if str(p.GetPath()).startswith(path):
      for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.CollisionAPI, UsdPhysics.MassAPI):
        if p.HasAPI(api):
          p.RemoveAPI(api)


def _physics_material(stage, path: str, static_f: float, dynamic_f: float):
  mat = UsdShade.Material.Define(stage, path)
  api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
  api.CreateStaticFrictionAttr(static_f)
  api.CreateDynamicFrictionAttr(dynamic_f)
  api.CreateRestitutionAttr(0.0)
  return mat


def _bind_material(prim, mat):
  UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def build_body(stage, root: str, p: BodyParams, body_cad: Optional[CadVisual] = None,
               wheel_cad: Optional[CadVisual] = None) -> dict:
  """Create the articulation under `root`. Returns prim paths of interest."""
  r = p.wheel_radius_m
  half = p.track_width_m / 2.

  root_x = _xform(stage, root)
  UsdPhysics.ArticulationRootAPI.Apply(root_x.GetPrim())
  physx_art = PhysxSchema.PhysxArticulationAPI.Apply(root_x.GetPrim())
  physx_art.CreateEnabledSelfCollisionsAttr(False)
  physx_art.CreateSolverPositionIterationCountAttr(16)
  physx_art.CreateSolverVelocityIterationCountAttr(4)

  # ---- base link -------------------------------------------------------------
  base = f"{root}/base_link"
  base_x = _xform(stage, base)
  UsdPhysics.RigidBodyAPI.Apply(base_x.GetPrim())
  mass = UsdPhysics.MassAPI.Apply(base_x.GetPrim())
  mass.CreateMassAttr(p.base_mass_kg)
  mass.CreateCenterOfMassAttr(Gf.Vec3f(p.base_com_forward_m, 0., p.base_com_height_m))
  mass.CreateDiagonalInertiaAttr(Gf.Vec3f(p.base_pitch_inertia_kgm2, p.base_pitch_inertia_kgm2,
                                          p.base_yaw_inertia_kgm2))

  show_placeholder = body_cad is None
  vis = f"{base}/visual"
  _xform(stage, vis)
  dark, grey, black = (0.12, 0.12, 0.13), (0.55, 0.55, 0.58), (0.05, 0.05, 0.05)
  deck_center = (0., 0., p.deck_size_m[2] / 2. - 0.02)
  _box(stage, f"{vis}/deck", p.deck_size_m, deck_center, dark, visible=show_placeholder)
  stick_z = p.deck_size_m[2] + p.stick_height_m / 2.
  _cylinder(stage, f"{vis}/stick", p.stick_radius_m, p.stick_height_m, (0., 0., stick_z), "Z", grey,
            collide=True, visible=show_placeholder)
  _box(stage, f"{vis}/device", p.device_size_m, p.device_offset_m, black, visible=show_placeholder)
  if body_cad is not None:
    _reference_cad(stage, f"{base}/cad", body_cad)

  # ---- wheels ------------------------------------------------------------------
  tyre = _physics_material(stage, f"{root}/materials/tyre", p.tyre_static_friction, p.tyre_dynamic_friction)
  joints = _xform(stage, f"{root}/joints")
  paths = {"root": root, "base": base, "wheels": [], "joints": []}
  for side, y in (("left", half), ("right", -half)):
    wpath = f"{root}/wheel_{side}"
    w = _xform(stage, wpath, (0., y, 0.))
    UsdPhysics.RigidBodyAPI.Apply(w.GetPrim())
    wm = UsdPhysics.MassAPI.Apply(w.GetPrim())
    wm.CreateMassAttr(p.wheel_mass_kg)
    wm.CreateCenterOfMassAttr(Gf.Vec3f(0., 0., 0.))
    i_axle = p.wheel_inertia_kgm2
    i_rad = 0.5 * i_axle + p.wheel_mass_kg * p.wheel_width_m ** 2 / 12.
    wm.CreateDiagonalInertiaAttr(Gf.Vec3f(i_rad, i_axle, i_rad))

    sphere = UsdGeom.Sphere.Define(stage, f"{wpath}/collider")
    sphere.CreateRadiusAttr(r)
    _collider(sphere.GetPrim(), visible=False)
    _bind_material(sphere.GetPrim(), tyre)

    if wheel_cad is None:
      _cylinder(stage, f"{wpath}/tyre", r, p.wheel_width_m, (0., 0., 0.), "Y", black)
      # spokes make rotation visible
      _box(stage, f"{wpath}/spoke", (r * 1.6, p.wheel_width_m * 1.05, 0.015), (0., 0., 0.), grey, collide=False)
    else:
      cad = wheel_cad if side == "left" else CadVisual(
        wheel_cad.usd_path, wheel_cad.translate,
        (wheel_cad.rotate_xyz_deg[0], wheel_cad.rotate_xyz_deg[1], wheel_cad.rotate_xyz_deg[2] + 180.),
        wheel_cad.scale)
      _reference_cad(stage, f"{wpath}/cad", cad)

    jpath = f"{joints.GetPath()}/wheel_{side}"
    j = UsdPhysics.RevoluteJoint.Define(stage, jpath)
    j.CreateAxisAttr("Y")
    j.CreateBody0Rel().SetTargets([Sdf.Path(base)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(wpath)])
    j.CreateLocalPos0Attr(Gf.Vec3f(0., y, 0.))
    j.CreateLocalPos1Attr(Gf.Vec3f(0., 0., 0.))
    j.CreateLocalRot0Attr(Gf.Quatf(1., 0., 0., 0.))
    j.CreateLocalRot1Attr(Gf.Quatf(1., 0., 0., 0.))
    # Effort-controlled: a drive with zero gains so set_joint_efforts is the only actuation.
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(0.)
    drive.CreateDampingAttr(0.)
    drive.CreateMaxForceAttr(1e4)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(math.degrees(200.))

    paths["wheels"].append(wpath)
    paths["joints"].append(f"wheel_{side}")
  return paths


def add_lighting(stage):
  sun = UsdGeom.Xform.Define(stage, "/World/Lights")
  from pxr import UsdLux
  d = UsdLux.DistantLight.Define(stage, f"{sun.GetPath()}/sun")
  d.CreateIntensityAttr(2500.)
  d.CreateAngleAttr(0.53)
  UsdGeom.Xformable(d).AddRotateXYZOp().Set(Gf.Vec3f(-40., 20., 0.))
  dome = UsdLux.DomeLight.Define(stage, f"{sun.GetPath()}/sky")
  dome.CreateIntensityAttr(600.)
  dome.CreateColorAttr(Gf.Vec3f(0.75, 0.85, 1.0))


def add_floor_markers(stage, n: int = 12, spacing: float = 1.0):
  """Some static boxes so the camera (and modeld) see texture and motion."""
  root = UsdGeom.Xform.Define(stage, "/World/Markers").GetPath()
  k = 0
  for i in range(-n // 2, n // 2 + 1):
    for j in (-1.5, 1.5):
      c = (0.9, 0.4, 0.1) if (i % 2) else (0.15, 0.35, 0.8)
      _box(stage, f"{root}/m{k}", (0.15, 0.15, 0.3), (i * spacing * 2., j, 0.15), c, collide=True)
      k += 1
