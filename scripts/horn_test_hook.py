"""Puts the sensor horn into a flight test. The tests run drone.py directly (not through autostart.py), so they
call load() right after drone.py has started. The environment variable HORN chooses:
    not set   no horn: the test runs exactly as before
    HORN=off  horn mass + drag on the drone, sensors OFF
    HORN=on   horn mass + drag, sensors ON (lidar + 2 fisheye cameras render, ROS 2 topics are published)
Example:  HORN=on ~/isaacsim62/bin/python3 scripts/test_stage4.py
"""
import builtins
import os

import paths


def mode():
    m = os.environ.get("HORN", "").strip().lower()
    if m not in ("", "off", "on"):
        raise ValueError("HORN must be off or on")
    return m


def load(app, drone):
    """Loads modules/sensor_horn.py like autostart.py does. Returns the SensorHorn object (or None)."""
    m = mode()
    if not m:
        return None
    path = paths.script("modules/sensor_horn.py")
    ns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": drone}
    exec(compile(open(path).read(), path, "exec"), ns)
    horn = builtins._sensor_horn
    if m == "on":
        horn.set_sensors(True)
    for _ in range(30):
        app.update()
    print(f"[TEST] sensor horn loaded, sensors {m.upper()}", flush=True)
    return horn
