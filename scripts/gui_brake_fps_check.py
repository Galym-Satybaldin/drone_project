"""Measures the time per frame of the REAL Isaac Sim window (viewport) in HOVER with:
SENSORS OFF, SENSORS ON, LIDAR BRAKE ON (hovering still) and LIDAR BRAKE ON while flying towards something.
Also measures how long the brake's own work takes (per call) and how long pressing LIDAR BRAKE ON blocks the window.
Then it closes Isaac Sim. Run it after autostart.py:
    source scripts/config.sh && "$ISAAC_SIM/bin/isaacsim" --exec scripts/autostart.py --exec scripts/gui_brake_fps_check.py
Writes logs/lidar_brake/gui_fps.txt (saved runs: gui_fps_before_*.json, gui_fps_after_*.json)
"""
import asyncio
import builtins
import json
import os
import time

import numpy as np
import omni.kit.app
import omni.timeline

OUT_FILE = os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.dirname(os.path.dirname(os.path.abspath(
    globals().get("__file__", "scripts/x"))))), "logs", "lidar_brake", "gui_fps.txt")
TIMED = ("read_scan", "limit", "on_update")       # brake methods to time (only the ones that exist)


async def _check():
    app = omni.kit.app.get_app()
    calls = {}

    def timed(name, fn):
        def w(*a, **k):
            t = time.perf_counter()
            try:
                return fn(*a, **k)
            finally:
                calls.setdefault(name, []).append((time.perf_counter() - t) * 1000.0)
        return w

    async def frames(n):
        for _ in range(n):
            await app.next_update_async()

    async def measure(seconds):
        calls.clear()
        dts, t_last, t0 = [], time.perf_counter(), time.perf_counter()
        while time.perf_counter() - t0 < seconds:
            await app.next_update_async()
            t = time.perf_counter()
            dts.append((t - t_last) * 1000.0)
            t_last = t
        a = np.array(dts[1:])
        out = dict(fps=round(1000.0 / a.mean(), 1), frame_ms_mean=round(float(a.mean()), 1),
                   frame_ms_p95=round(float(np.percentile(a, 95)), 1), frame_ms_max=round(float(a.max()), 1))
        for k, v in calls.items():
            out[f"{k}_calls_per_s"] = round(len(v) / seconds, 1)
            out[f"{k}_ms_mean"] = round(float(np.mean(v)), 3)
            out[f"{k}_ms_max"] = round(float(np.max(v)), 2)
        return out

    r = {}
    try:
        await frames(600)                                   # scene, drone and modules ready, window drawn
        d, h, b = builtins._drone_sim, builtins._sensor_horn, builtins._lidar_brake
        for name in TIMED:
            if hasattr(b, name):
                setattr(b, name, timed(name, getattr(b, name)))
        tl = omni.timeline.get_timeline_interface()
        tl.play()
        await frames(240)
        r["0_start_brake_sensors"] = [b.on, h.on]
        r["1_sensors_off"] = await measure(10)
        h.set_sensors(True)
        await frames(180)
        r["2_sensors_on"] = await measure(10)
        h.set_sensors(False)
        await frames(120)
        # press LIDAR BRAKE ON with the sensors OFF (the worst case): how long is the window blocked?
        t = time.perf_counter()
        b.set_on(True)
        r["3_brake_on_press_blocks_ms"] = round((time.perf_counter() - t) * 1000.0, 1)
        r["3_label_right_after_press"] = b.label.text if getattr(b, "label", None) else None
        dts, t_last = [], time.perf_counter()
        for _ in range(240):
            await app.next_update_async()
            tt = time.perf_counter()
            dts.append((tt - t_last) * 1000.0)
            t_last = tt
        r["3_first_4s_after_press_longest_frame_ms"] = round(max(dts), 1)
        r["3_status_after_press"] = {k: (v if not isinstance(v, np.ndarray) else None) for k, v in b.status.items()}
        await frames(120)
        n0 = getattr(b, "scans", 0)
        r["4_brake_on_hover_still"] = await measure(10)
        r["4_new_scans_per_s"] = round((getattr(b, "scans", 0) - n0) / 10.0, 1)
        d.unlock() if hasattr(d, "unlock") else None
        d.set_joy(0.0, 1.0)                                 # full stick forward: the brake has to work
        await frames(60)
        n0 = getattr(b, "scans", 0)
        r["5_brake_on_flying"] = await measure(10)
        r["5_new_scans_per_s"] = round((getattr(b, "scans", 0) - n0) / 10.0, 1)
        r["5_mode_playing_brake_sensors"] = [d.flight_mode, tl.is_playing(), b.on, h.on]
        r["5_status"] = {k: (round(float(v), 2) if isinstance(v, (int, float)) else str(v))
                         for k, v in b.status.items() if k != "point"}
        d.set_joy(0.0, 0.0)
        b.set_on(False)
        tl.stop()
        await frames(30)
    except Exception as e:
        import traceback
        r["error"] = traceback.format_exc()
    os.makedirs(os.path.dirname(OUT_FILE), exist_ok=True)
    open(OUT_FILE, "w").write(json.dumps(r, indent=1, default=str) + "\n")
    print("[GUI_FPS] " + json.dumps(r, default=str), flush=True)
    quit_without_saving(app)


def quit_without_saving(app):
    """Close Isaac Sim WITHOUT the "Would you like to save this stage?" dialog: the test only changed things
    in memory (sensors, play), nothing should be saved. Only this test run is affected."""
    import carb.settings
    import omni.usd
    s = carb.settings.get_settings()
    s.set("/app/file/ignoreUnsavedOnExit", True)       # omni.kit.window.file: no save dialog on exit
    s.set("/app/file/ignoreUnsavedStage", True)
    try:
        omni.usd.get_context().close_stage()             # discard the changes
    except Exception as e:
        print("[TEST] close_stage:", e)
    app.post_quit()


asyncio.ensure_future(_check())
