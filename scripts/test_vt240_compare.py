"""Stage 4.4 test: VT240 numbers + propeller parking, for the OLD and the NEW code.
Usage (Isaac Sim python, no window):  ~/isaacsim62/bin/python3 test_vt240_compare.py TAG DRONE_PY
Writes into ~/drone_project/logs/vt240/:
    TAG_polar.csv   (level flight at each speed: thrust, lift/drag, throttle, elevator)
    TAG_auto.csv    (AUTO take-off -> PLANE, every frame: airspeed, lift motors, blade angles)
    TAG_vmax.csv    (PLANE at full throttle)      TAG_props.png (picture of the stopped lift propellers)
    TAG_result.txt
"""
import os, sys, shutil, math, builtins, csv, io, contextlib
import isaacsim
from isaacsim import SimulationApp
TAG, SRC = sys.argv[1], sys.argv[2]
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = "/home/aybergen/drone_project/logs/vt240/"
TMP = f"/home/aybergen/_vt_{TAG}_tmp.usd"
os.makedirs(OUT, exist_ok=True)
res = open(OUT + f"{TAG}_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from omni.physx import get_physx_interface
    from pxr import Usd, UsdGeom
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy("/home/aybergen/drone_city.usd", TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(SRC).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    x = '"folder": "/home/aybergen/drone_project/logs",'
    if x in code: code = code.replace(x, '"folder": "/tmp/_vt_rec",')
    ns = {}; exec(code, ns); up(60); c = builtins._drone_sim; CFG = ns["_DRONE_SIM_CONFIG"]
    st = ctx.get_stage(); tl = omni.timeline.get_timeline_interface()
    W = c.params["m"] * 9.81
    BASE = "/World/stl_drone/Geometry/base_link"
    PROPS = ("prop_front_left", "prop_front_right", "prop_rear_left", "prop_rear_right")

    # ---------------- 1. level flight at each speed (the drone's own trim calculation)
    cruise0 = CFG["cruise_speed"]
    say(f"== {TAG}: cruise_speed in CONFIG {cruise0} m/s; stall {c.v_stall:.2f} m/s (wing CL max {c.cl_max:.2f} at {c.alpha_stall:.1f} deg)")
    rows = []
    for V in np.arange(14.0, 36.01, 0.5):
        CFG["cruise_speed"] = float(V)
        try:
            with contextlib.redirect_stdout(io.StringIO()): c.prepare()
            t = c.trim
            rows.append((V, t["thrust"], W / t["thrust"], 100 * t["throttle"], math.degrees(t["elevator"]), math.degrees(t["alpha"]),
                         c.pusher.thrust_at(1.0, V)))
        except Exception:
            rows.append((V, *[float("nan")] * 6))
    CFG["cruise_speed"] = cruise0
    with contextlib.redirect_stdout(io.StringIO()): c.prepare()
    with open(OUT + f"{TAG}_polar.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(("airspeed", "drag_N", "lift_drag", "throttle_pct", "elevator_deg", "alpha_deg", "full_thrust_N"))
        w.writerows(rows)
    R = np.array(rows, float); ok_ = ~np.isnan(R[:, 1])
    vmax = R[ok_ & (R[:, 6] >= R[:, 1]), 0].max()
    i18 = np.argmin(np.abs(R[:, 0] - 18)); ib = np.nanargmax(R[:, 2])
    say(f"  18 m/s: drag {R[i18, 1]:.1f} N, L/D {R[i18, 2]:.1f}, throttle {R[i18, 3]:.0f}%, elevator {R[i18, 4]:+.1f} deg | "
        f"best L/D {R[ib, 2]:.1f} at {R[ib, 0]:.1f} m/s | full-throttle level speed {vmax:.1f} m/s")
    say(f"  transition: lift motors may stop above {c.controllers['AUTO'].v1:.1f} m/s")

    # ---------------- blade angles measured here, independent of the drone code
    def rot(path):
        t = get_physx_interface().get_rigidbody_transformation(path)
        x, y, z, w_ = [float(v) for v in t["rotation"]]
        return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w_), 2*(x*z+y*w_)], [2*(x*y+z*w_), 1-2*(x*x+z*z), 2*(y*z-x*w_)], [2*(x*z-y*w_), 2*(y*z+x*w_), 1-2*(x*x+y*y)]])
    xc = UsdGeom.XformCache(); Mb = xc.GetLocalToWorldTransform(st.GetPrimAtPath(BASE)); inv = Mb.GetInverse()
    REST, BLADE0 = {}, {}
    for n in PROPS:
        prim = st.GetPrimAtPath(f"{BASE}/{n}")
        REST[n] = np.array(xc.GetLocalToWorldTransform(prim) * inv)[:3, :3].T
        P = np.vstack([(np.c_[np.array(UsdGeom.Mesh(q).GetPointsAttr().Get(), float), np.ones(len(UsdGeom.Mesh(q).GetPointsAttr().Get()))]
                        @ np.array(xc.GetLocalToWorldTransform(q) * inv))[:, :2]
                       for q in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()) if q.IsA(UsdGeom.Mesh)])
        P -= P.mean(0); ev = np.linalg.eigh(P.T @ P)[1][:, -1]; BLADE0[n] = math.degrees(math.atan2(ev[1], ev[0]))
    def blade_err():
        Rb = rot(BASE); out = []
        for n in PROPS:
            q = Rb.T @ rot(f"{BASE}/{n}") @ REST[n].T
            out.append(((BLADE0[n] + math.degrees(math.atan2(q[1, 0], q[0, 0])) + 90) % 180) - 90)
        return np.array(out)

    # ---------------- 2. AUTO: take off -> PLANE, then 15 s more
    say("== AUTO take-off -> PLANE")
    frames, off_speed = [], None
    c.set_mode("AUTO")
    t_end = None
    for i in range(int(150 * 60)):
        app.update()
        x = c.tel
        if x is None: continue
        be = blade_err()
        lift = float(x["thrust"].sum())
        frames.append((len(frames) / 60.0, x["mode"].replace(",", ";"), x["airspeed"], lift, float(c.last[0][2]), *be))
        if off_speed is None and c.flight_mode == "PLANE":
            off_speed = x["airspeed"]; t_end = len(frames) + 15 * 60
            say(f"  lift motors off at airspeed {off_speed:.1f} m/s, t = {len(frames) / 60:.1f} s")
        if t_end and len(frames) >= t_end: break
    be = blade_err()
    say(f"  15 s after the lift motors stopped: blade angle to the boom (deg) {np.round(be, 1)}; panel: {c.tel['mode']}")
    # picture from above, paused
    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
    tl.pause(); up(3)
    t = get_physx_interface().get_rigidbody_transformation(BASE); p0 = np.array([float(v) for v in t["position"]]); R0 = rot(BASE)
    c.set_camera(p0 + R0 @ np.array([-0.05, 0.0, 2.6]), p0 + R0 @ np.array([0.0, 0.0, 0.0])); up(10)
    f = f"/tmp/_vt_{TAG}.png"
    if os.path.exists(f): os.remove(f)
    capture_viewport_to_file(get_active_viewport(), f)
    for _ in range(200):
        app.update()
        if os.path.exists(f) and os.path.getsize(f) > 0: break
    up(3); shutil.copy(f, OUT + f"{TAG}_props.png"); os.remove(f)
    tl.play(); up(2); tl.stop(); up(20)
    with open(OUT + f"{TAG}_auto.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(("t", "status", "airspeed", "lift_thrust", "z", *[f"blade_{n}" for n in PROPS])); w.writerows(frames)

    # ---------------- 3. PLANE at full throttle (top speed)
    say("== PLANE, full throttle for 60 s")
    c.launch(); up(40); fr = []
    c.keys.add("U")
    for i in range(60 * 60):
        app.update(); x = c.tel
        fr.append((i / 60.0, x["airspeed"], 100 * x["throttle"], x["push"], float(c.last[0][2]), x["pitch"], x["mode"].replace(",", ";")))
    c.keys.discard("U")
    say(f"  after 60 s: airspeed {fr[-1][1]:.1f} m/s, throttle {fr[-1][2]:.0f}%, height change {fr[-1][4] - fr[0][4]:+.1f} m, panel: {fr[-1][6]}")
    tl.stop(); up(20)
    with open(OUT + f"{TAG}_vmax.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(("t", "airspeed", "throttle", "pusher_thrust", "z", "pitch", "status")); w.writerows(fr)
    c.close(); up(5)
    say("DONE")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
