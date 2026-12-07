"""Runs when Isaac Sim starts (start.sh):  1) opens the scene  2) starts drone.py  3) loads the extra modules.

TEAM: a new feature goes into its own file in scripts/modules/ and gets one line in MODULES below.
drone.py is not changed for that. A module that is missing or crashes is skipped with a message; the drone still works.
"""
import builtins
import os
import sys
import traceback

import omni.usd

# ---------------- the list of files to load, in this order (paths inside scripts/) ----------------
MODULES = [
    "drone.py",                  # the drone itself (owner: A). Always first
    "modules/example.py",        # example module (owner: B). Copy it to start a new one
    "modules/sensor_horn.py",    # Mid-360 lidar + Insta360 on a mast (mass, drag, SENSORS ON/OFF, ROS 2)
    "modules/lidar_brake.py",    # HOVER: lidar stops the drone 3 m before obstacles (LIDAR BRAKE ON/OFF, needs sensor_horn)
    "modules/obstacles.py",      # unmapped random obstacles (trees, poles, tent) for planning tests (OBSTACLES ON/OFF, NEW SEED)
    # "modules/replay.py",
]
# -------------------------------------------------------------------------------------------------

ROOT = os.environ.get("DRONE_PROJECT_ROOT")
if not ROOT and "__file__" in globals():
    ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = ROOT or os.path.expanduser("~/drone_project")
SCRIPTS = os.path.join(ROOT, "scripts")
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)
import importlib
import paths
importlib.reload(paths)

print("[AUTOSTART] project:", paths.PROJECT_ROOT)
try:
    scene = paths.map_scene()                   # MAP=city (default) or MAP=zal2, see start.sh
except ValueError as e:
    print("[AUTOSTART]", e, "-> city")
    scene = paths.SCENE
ok = omni.usd.get_context().open_stage(scene)
print("[AUTOSTART] Scene opened:", ok, scene, f"(MAP={os.environ.get('MAP') or 'city'})")

for name in MODULES:
    path = os.path.join(SCRIPTS, name)
    if not os.path.exists(path):
        print(f"[AUTOSTART] module {name}: file not found, skipped")
        continue
    ns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT,
          "drone": getattr(builtins, "_drone_sim", None)}
    try:
        exec(compile(open(path).read(), path, "exec"), ns)
        print(f"[AUTOSTART] module {name}: loaded")
    except Exception:
        print(f"[AUTOSTART] module {name}: ERROR, skipped")
        traceback.print_exc()
