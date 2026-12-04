"""All project paths in one place. Reads project.cfg (and project.local.cfg) from the project folder.

Use in any script in this folder:
    import paths
    paths.SCENE, paths.DRONE_MODEL, paths.LOGS, paths.ISAAC_PY, paths.script("drone.py") ...

Order: environment variable > project.local.cfg > project.cfg. The bash twin of this file is scripts/config.sh.
"""
import os

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.environ["DRONE_PROJECT_ROOT"] = PROJECT_ROOT     # drone.py reads this to find the logs folder


def _read(name):
    out = {}
    path = os.path.join(PROJECT_ROOT, name)
    if os.path.exists(path):
        for line in open(path):
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip()
    return out


_CFG = _read("project.cfg")
_CFG.update(_read("project.local.cfg"))


def get(key, default=None):
    """A value from the config as a full path (relative paths are inside the project folder)."""
    v = os.environ.get(key) or _CFG.get(key) or default
    if v is None:
        raise KeyError(f"{key} is not set in project.cfg")
    v = os.path.expanduser(v)
    return v if os.path.isabs(v) else os.path.join(PROJECT_ROOT, v)


ISAAC_SIM = get("ISAAC_SIM", "~/isaacsim62")
ISAAC_APP = os.path.join(ISAAC_SIM, "bin", "isaacsim")
ISAAC_PY = os.path.join(ISAAC_SIM, "bin", "python3")
SCENE = get("SCENE", "assets/drone_city.usd")
SCENE_VTOL = os.path.join(os.path.dirname(SCENE), "drone_city_vtol.usd")    # old Stage 0 scene (fly.py)
DRONE_DESCRIPTION = get("DRONE_DESCRIPTION", "assets/stl_drone_description")
DRONE_MODEL = get("DRONE_MODEL", "assets/stl_drone_description/urdf/stl_drone/stl_drone.usda")
LOGS = get("LOGS", "logs")
BACKUP = get("BACKUP", "backup")
SENSOR_DATA = get("SENSOR_DATA", "sensor_data")
SCRIPTS = os.path.join(PROJECT_ROOT, "scripts")


def script(name):
    return os.path.join(SCRIPTS, name)


def log(*parts):
    return os.path.join(LOGS, *parts)


# Maps (start.sh: MAP=city|zal2, default city). Each map is a scene with the drone in it.
MAPS = {
    "city": SCENE,                                                                     # 1 x 1 km box city
    "zal2": os.path.join(PROJECT_ROOT, "assets", "maps", "zal2", "zal2.usda"),        # scanned hall (Mid-360), 11 x 8 m
}


def map_scene(name=None):
    """Scene file of a map. name None = the MAP environment variable, else "city"."""
    name = (name or os.environ.get("MAP") or "city").strip().lower()
    if name not in MAPS:
        raise ValueError(f"unknown MAP {name!r}: use one of {', '.join(MAPS)}")
    return MAPS[name]


def tmp_scene(tag):
    """Path for a temporary copy of the scene. It sits NEXT TO the scene, so the scene's relative links still work.
    (git ignores these files)"""
    return os.path.join(os.path.dirname(SCENE), f"_{tag}_tmp.usd")


# The flight-log folder line in drone.py. Tests swap it to write their logs somewhere else.
LOG_LINE = '"folder": os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.expanduser("~/drone_project")), "logs"),'
LOG_LINE_OLD = '"folder": "/home/aybergen/drone_project/logs",'     # drone.py before the team setup


def redirect_flight_log(code, folder):
    """drone.py source -> the same source, but flight logs go to FOLDER. Works with old and new drone.py."""
    for x in (LOG_LINE, LOG_LINE_OLD):
        if code.count(x) == 1:
            return code.replace(x, f'"folder": {folder!r},')
    raise ValueError("drone.py: flight log 'folder' line not found")
