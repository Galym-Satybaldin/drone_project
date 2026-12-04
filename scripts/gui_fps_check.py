"""Measures the frame rate of the REAL Isaac Sim window (viewport) with the sensor horn: sensors OFF and ON,
in hover and in plane flight. Then it closes Isaac Sim. Run it after autostart.py:
    source scripts/config.sh && "$ISAAC_SIM/bin/isaacsim" --exec scripts/autostart.py --exec scripts/gui_fps_check.py
Writes logs/sensor_horn/gui_fps.txt
"""
import asyncio
import builtins
import json
import os
import time

import omni.kit.app
import omni.timeline

OUT_FILE = os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.dirname(os.path.dirname(os.path.abspath(
    globals().get("__file__", "scripts/x"))))), "logs", "sensor_horn", "gui_fps.txt")


async def _check():
    app = omni.kit.app.get_app()

    async def frames(n):
        for _ in range(n):
            await app.next_update_async()

    async def fps(seconds):
        n, t0 = 0, time.time()
        while time.time() - t0 < seconds:
            await app.next_update_async()
            n += 1
        return round(n / (time.time() - t0), 1)

    r = {}
    try:
        await frames(600)                                   # scene, drone and modules ready, window drawn
        d, h = builtins._drone_sim, builtins._sensor_horn
        tl = omni.timeline.get_timeline_interface()
        r["stopped_off"] = await fps(5)
        tl.play()
        await frames(240)
        r["hover_off"] = await fps(10)
        h.set_sensors(True)
        await frames(120)
        r["hover_on"] = await fps(15)
        r["label_hover_on"] = h.fps_label.text if h.fps_label else None
        d.set_mode("TRANSITION")
        t0 = time.time()
        while d.flight_mode != "PLANE" and time.time() - t0 < 400:
            await frames(60)
        await frames(300)
        r["mode"] = d.flight_mode
        r["plane_on"] = await fps(15)
        r["label_plane_on"] = h.fps_label.text if h.fps_label else None
        h.set_sensors(False)
        await frames(60)
        r["plane_off"] = await fps(10)
        tl.stop()
        await frames(30)
    except Exception as e:
        r["error"] = repr(e)
    os.makedirs(os.path.dirname(OUT_FILE), exist_ok=True)
    open(OUT_FILE, "w").write(json.dumps(r, indent=1) + "\n")
    print("[GUI_FPS] " + json.dumps(r), flush=True)
    app.post_quit()


asyncio.ensure_future(_check())
