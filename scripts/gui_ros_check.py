"""Real-window check of the ROS 2 side: Play, SENSORS ON, keep them ON for HOLD_S seconds (listen from outside, e.g.
scripts/ros2_horn_check.py or RViz), then close Isaac Sim without the save dialog. Run it after autostart.py:
    source scripts/config.sh && ros2_setup && "$ISAAC_SIM/bin/isaacsim" --exec scripts/autostart.py --exec scripts/gui_ros_check.py
Writes logs/sensor_horn/gui_ros.txt (was the ROS 2 bridge running, which domain).
"""
import asyncio
import builtins
import json
import os

import carb.settings
import omni.kit.app
import omni.timeline
import omni.usd

HOLD_S = float(os.environ.get("HOLD_S", "40"))
OUT_FILE = os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.dirname(os.path.dirname(os.path.abspath(
    globals().get("__file__", "scripts/x"))))), "logs", "sensor_horn", "gui_ros.txt")


async def _check():
    app = omni.kit.app.get_app()
    r = {}
    try:
        for _ in range(600):
            await app.next_update_async()
        h = builtins._sensor_horn
        omni.timeline.get_timeline_interface().play()
        for _ in range(120):
            await app.next_update_async()
        h.set_sensors(True)
        r.update(sensors_on=h.on, ros_ok=h.ros_ok, ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),
                 ros_distro=os.environ.get("ROS_DISTRO"), status=h.status.text if h.status else None)
        print("[GUI_ROS] sensors ON " + json.dumps(r), flush=True)
        t0 = asyncio.get_event_loop().time()
        while asyncio.get_event_loop().time() - t0 < HOLD_S:
            await app.next_update_async()
        h.set_sensors(False)
    except Exception as e:
        r["error"] = repr(e)
    os.makedirs(os.path.dirname(OUT_FILE), exist_ok=True)
    open(OUT_FILE, "w").write(json.dumps(r, indent=1) + "\n")
    s = carb.settings.get_settings()
    s.set("/app/file/ignoreUnsavedOnExit", True)       # no "save this stage?" dialog
    s.set("/app/file/ignoreUnsavedStage", True)
    omni.usd.get_context().close_stage()
    app.post_quit()


asyncio.ensure_future(_check())
