"""Unmapped obstacles test (headless). Usage:  <ISAAC_SIM>/bin/python3 scripts/test_obstacles.py
1) place() makes the prims under /World/Obstacles (session layer, with collisions), same seed = same obstacles,
   the mission planner does not know them (drone.buildings and check_route unchanged).
2) collisions: a tent is put 12 m in front of the drone, HOVER at full joystick into it -> it must not pass through.
Writes logs/obstacles/result.txt
"""
import os, sys, shutil, builtins, json, math
import paths
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("obstacles") + "/"
os.makedirs(OUT, exist_ok=True)
TMP = paths.tmp_scene("obstacles")
res = open(OUT + "result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
try:
    import numpy as np, omni.timeline, omni.usd
    from pxr import UsdPhysics
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); omni.usd.get_context().open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, "/tmp/_obst_rec")
    exec(code, {}); up(60); c = builtins._drone_sim
    path = paths.script("modules/obstacles.py")
    mns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
    exec(compile(open(path).read(), path, "exec"), mns)
    o, OB = builtins._obstacles, mns["OBST"]
    tl = omni.timeline.get_timeline_interface()
    st = omni.usd.get_context().get_stage()
    mission = os.path.join(paths.PROJECT_ROOT, "missions", "survey_south_east.json")
    n_b = len(c.buildings)
    warn0 = c.check_route(json.load(open(mission)), np.array(c.start_pos))
    a = o.place(seed=3, count=15, area="mixed", mission=mission)
    up(10)
    prims = [p for p in st.GetPrimAtPath("/World/Obstacles").GetChildren()]
    ok("15 obstacles placed as prims", len(a) == 15 and len(prims) == 15, f"{len(a)} items, {len(prims)} prims")
    ok("every obstacle has a collider", all(p.HasAPI(UsdPhysics.CollisionAPI) for p in prims))
    ok("obstacles are on the session layer (not saved with Ctrl+S)",
       st.GetSessionLayer().GetPrimAtPath("/World/Obstacles") is not None
       and st.GetRootLayer().GetPrimAtPath("/World/Obstacles") is None)
    ok("same seed = same obstacles", o.place(seed=3, count=15, area="mixed", mission=mission) == a)
    ok("other seed = other obstacles", o.place(seed=4, count=15, area="mixed", mission=mission) != a)
    home = np.array(c.start_pos)
    ok("nothing on the pad (centre clearance >= 2 m)", o.clearance(home) >= 2.0, f"{o.clearance(home):.2f} m")
    ok("mission planner does not know them (buildings, route check unchanged)",
       len(c.buildings) == n_b and c.check_route(json.load(open(mission)), home) == warn0)
    kinds = {k: sum(i["kind"] == k for i in o.place(seed=5, count=60, area="random")) for k in ("tree", "pole", "tent")}
    ok("all three kinds appear", all(kinds.values()), kinds)

    # ---- collision: one tent 12 m in front (+x), drone flies into it in HOVER (on both layers)
    def crash_test(layer):
        tl.stop(); up(20)
        OB["layer"] = layer
        o.items = [dict(kind="tent", x=float(home[0] + 15.0), y=float(home[1]), z0=0.0, h=8.0, sx=6.0, sy=20.0, r=10.4, area="test")]
        o.build(); up(10)
        c.set_mode("HOVER"); up(5)
        c.unlock()                                   # joystick relative to the nose (nose = +x at the start)
        tl.play(); up(180)
        xs, crashed = [], False
        c.set_joy(0.0, 1.0)
        for i in range(60 * 20):
            app.update()
            if c.last is None:
                continue
            xs.append(float(c.last[0][0]))
            if c.tel and "CRASH" in str(c.tel["mode"]):
                crashed = True
        c.set_joy(0.0, 0.0)
        face = home[0] + 12.0
        say(f"layer {layer}: max x {max(xs) - home[0]:.2f} m from the start (tent face at 12 m, back face at 18 m), crashed {crashed}")
        ok(f"layer {layer}: drone moved towards the tent", max(xs) - home[0] > 6.0, f"{max(xs) - home[0]:.2f} m")
        ok(f"layer {layer}: drone did NOT pass through the tent (collision works)", max(xs) < face + 6.0,
           f"max x {max(xs) - home[0]:.1f} m from start")
        ok(f"layer {layer}: touching the tent counts as a crash (CRASHED)", crashed, str(getattr(c, "touched", None)))
        tl.stop(); up(20)
    crash_test("session")
    crash_test("root")
    o.clear()
    say("RESULT: all passed" if not bad else f"RESULT: {len(bad)} FAILED: " + "; ".join(bad))
    c.close(); up(5)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
