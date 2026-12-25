"""Convert mesh CAD exports (STL/OBJ/FBX/glTF/...) to USD for the body sim.

  ./run_isaac.sh is not used here; run with Isaac's python directly:
  /isaac-sim/python.sh isaac/convert_cad.py body.stl assets/cad/body.usd

STEP / SolidWorks / Parasolid / JT go through Isaac Sim's HOOPS CAD converter, which is
UI-driven: open Isaac Sim, File > Import, pick the file, and save the result into
assets/cad/, then pass it to run_isaac.sh with --body_usd / --wheel_usd.
"""
import argparse
import asyncio
import os

parser = argparse.ArgumentParser()
parser.add_argument("input")
parser.add_argument("output", help=".usd / .usda / .usdc")
parser.add_argument("--keep_materials", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("omni.kit.asset_converter")
app.update()

import omni.kit.asset_converter as converter  # noqa: E402


async def convert(src: str, dst: str) -> bool:
  ctx = converter.AssetConverterContext()
  ctx.ignore_materials = not args.keep_materials
  ctx.ignore_animations = True
  ctx.ignore_camera = True
  ctx.ignore_light = True
  ctx.merge_all_meshes = False
  ctx.use_meter_as_world_unit = True
  ctx.create_world_as_default_root_prim = True
  task = converter.get_instance().create_converter_task(src, dst, None, ctx)
  ok = await task.wait_until_finished()
  if not ok:
    print(f"conversion failed: {task.get_status()} {task.get_error_message()}")
  return ok


src, dst = os.path.abspath(args.input), os.path.abspath(args.output)
os.makedirs(os.path.dirname(dst), exist_ok=True)
ok = asyncio.get_event_loop().run_until_complete(convert(src, dst))
print(f"{'wrote' if ok else 'FAILED'}: {dst}")
app.close()
