"""Checks two panel fixes (headless). Usage:  <ISAAC_SIM>/bin/python3 scripts/test_panel_fixes.py
1) MISSION TAKEOFF (vertical climb): the panel must NOT show "STALL!" and must show "AoA -" (no angle of attack).
2) LIDAR BRAKE ON pressed in PLANE (not HOVER): the sensors still switch ON and the brake says it works in HOVER only
   (it must not stay at "loading lidar...").
Writes logs/panel_fixes/result.txt
"""
import os, sys, shutil, builtins, json, time
import paths
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("panel_fixes") + "/"
os.makedirs(OUT, exist_ok=True)
TMP = paths.tmp_scene("panel_fixes")
res = open(OUT + "result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
try:
    import omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); omni.usd.get_context().open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, "/tmp/_panel_rec")
    exec(code, {}); up(60); c = builtins._drone_sim
    for name in ("modules/sensor_horn.py", "modules/lidar_brake.py"):
        path = paths.script(name)
        mns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
        exec(compile(open(path).read(), path, "exec"), mns); up(20)
    h, b = builtins._sensor_horn, builtins._lidar_brake
    tl = omni.timeline.get_timeline_interface()

    # ---- 1) mission takeoff
    path = os.path.join(paths.PROJECT_ROOT, "missions", "city_loop.json")
    ok("START MISSION accepted", c.start_mission(path))
    mc = c.controllers["MISSION"]
    stall_txt, aoa_txt, n_take, fast = [], [], 0, 0
    for i in range(60 * 40):
        app.update()
        if c.tel is None or mc.phase not in ("TAKEOFF", "CLIMB"):
            continue
        n_take += 1
        if c.tel["airspeed"] > 10.0:
            fast += 1
            continue
        if "STALL" in c.label.text:
            stall_txt.append(c.label.text)
        aoa = [lab.text for lab in c.tel_labels.values() if "AoA" in lab.text]
        if aoa and not aoa[0].rstrip().endswith("AoA -"):
            aoa_txt.append(aoa[0])
    ok("mission TAKEOFF/CLIMB frames seen", n_take > 100, f"{n_take} frames ({fast} above 10 m/s airspeed)")
    ok("no STALL text in TAKEOFF/CLIMB below 10 m/s", not stall_txt, stall_txt[:2])
    ok("AoA shows '-' in TAKEOFF/CLIMB below 10 m/s", not aoa_txt, aoa_txt[:2])
    tl.stop(); up(30)

    # ---- 2) brake ON in PLANE
    if h.on:
        h.set_sensors(False); up(10)
    c.set_mode("PLANE"); up(240)
    say("mode now", c.flight_mode, "playing", tl.is_playing())
    b.set_on(True)
    seen = []
    for i in range(240):
        app.update()
        if i % 30 == 0:
            seen.append(b.label.text)
    say("brake labels:", seen)
    ok("flight mode is PLANE for the brake test", c.flight_mode == "PLANE", c.flight_mode)
    ok("brake ON in PLANE: sensors switched ON", h.on)
    ok("brake ON in PLANE: not stuck at 'loading lidar...'", "loading" not in b.label.text, b.label.text)
    ok("brake ON in PLANE: says it works in HOVER only, sensors ON", "only in HOVER" in b.label.text and "sensors ON" in b.label.text, b.label.text)
    # old "no data" status from HOVER + sensors switched OFF by hand (the case that hung at "loading lidar...")
    h.set_sensors(False); up(10)
    b.status = dict(dist=None, vmax=None, active=False, nodata=True, loading=False); b.scans = 0
    up(90)
    ok("old 'no data' status outside HOVER: not stuck at 'loading lidar...'", "loading" not in b.label.text, b.label.text)
    b.set_on(False); h.set_sensors(False); tl.stop(); up(20)
    say("RESULT: all passed" if not bad else f"RESULT: {len(bad)} FAILED: " + "; ".join(bad))
    c.close(); up(5)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
