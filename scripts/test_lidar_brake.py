"""Lidar brake test (headless). Usage:  <ISAAC_SIM>/bin/python3 scripts/test_lidar_brake.py city|zal2 [+x|-x|+y|-y  (zal2 only)]
city: hover, full joystick towards the nearest building face (straight along X), brake ON, then the same with brake OFF.
zal2: hover at the safe spot in the hall, full joystick towards the side with the most room, brake ON, then OFF.
Brake ON must stop the drone about 3 m (margin) before the obstacle, without touching it; OFF shows what happens without.
Writes logs/lidar_brake/<map>_result.txt, <map>_track.png
"""
import os, sys, shutil, math, builtins, json, time
import paths
import isaacsim
from isaacsim import SimulationApp
MAP = (sys.argv[1] if len(sys.argv) > 1 else "city").lower()
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("lidar_brake") + "/"
os.makedirs(OUT, exist_ok=True)
SCENE = paths.map_scene(MAP)
TMP = os.path.join(os.path.dirname(SCENE), f"_brake_{MAP}_tmp" + os.path.splitext(SCENE)[1])
TAG = MAP + (f"_{sys.argv[2]}" if len(sys.argv) > 2 else "")      # e.g. zal2_+x
res = open(OUT + f"{TAG}_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, "/tmp/_brake_rec")
    ns = {}
    exec(code, ns); up(60); c = builtins._drone_sim
    for name in ("modules/sensor_horn.py", "modules/lidar_brake.py"):
        path = paths.script(name)
        mns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
        exec(compile(open(path).read(), path, "exec"), mns); up(20)
        if name.endswith("lidar_brake.py"):
            BRAKE = mns["BRAKE"]
    h, b = builtins._sensor_horn, builtins._lidar_brake
    tl = omni.timeline.get_timeline_interface()
    c.unlock()                                          # joystick relative to the drone heading (forward = nose)
    corners = np.array([[x, y, z] for x in BRAKE["body_box"][0] for y in BRAKE["body_box"][1] for z in BRAKE["body_box"][2]])
    start = np.array(c.start_pos)

    if MAP == "city":
        # nearest building face straight ahead along +-X or +-Y from the start, at the drone's height
        best = None
        for bl in c.buildings:
            _, xa, ya, za, xb, yb, zb = bl
            if not za < start[2] < zb:
                continue
            for ax, other, lo_o, hi_o in ((0, 1, ya, yb), (1, 0, xa, xb)):
                if not lo_o - 1.5 < start[other] < hi_o + 1.5:
                    continue
                for sign, face in ((1, (xa, ya)[ax]), (-1, (xb, yb)[ax])):
                    d = sign * (face - start[ax])
                    if d > 8 and (best is None or d < best[0]):
                        best = (d, ax, sign, bl)
        if best is None:
            raise RuntimeError("no building straight along X or Y from the start")
        dist0, ax, sign, bl = best
        say(f"target: {bl[0]} face {dist0:.1f} m from the start along {'+' if sign > 0 else '-'}{'XY'[ax]}")
        def gap(p, R):
            """Distance from the drone's outline (box) to the building box (0 = touching)."""
            W = p + corners @ R.T
            lo, hi = np.array(bl[1:4]), np.array(bl[4:7])
            dd = np.maximum(np.maximum(lo - W, W - hi), 0.0)
            return float(np.min(np.linalg.norm(dd, axis=1)))
        theta = (0.0 if sign > 0 else math.pi) if ax == 0 else (math.pi / 2 if sign > 0 else -math.pi / 2)
        T_PUSH = min(90.0, 15.0 + dist0 / 2.0)          # enough time to reach it (max hover speed 5 m/s or more)
    else:
        mp = json.load(open(os.path.join(os.path.dirname(SCENE), "map.json")))
        runs = mp["free_run_from_spawn_m"]
        k = sys.argv[2] if len(sys.argv) > 2 else max(runs, key=runs.get)     # default: the side with the most room
        theta = {"+x": 0.0, "-x": math.pi, "+y": math.pi / 2, "-y": -math.pi / 2}[k]
        say(f"push towards {k}: {runs[k]} m free from the drone centre (spawn clearance {mp['spawn_clearance_m']} m)")
        gap, T_PUSH = None, 15.0

    def run(brake_on):
        tl.stop(); up(30)
        b.set_on(brake_on)
        if not brake_on and not h.on:
            h.set_sensors(True)
        tl.play(); up(180)
        yaw = 0.0
        ang = yaw - theta
        p_start = np.array(c.last[0])
        rows, t = [], 0.0
        c.set_joy(math.sin(ang), math.cos(ang))
        n = int(T_PUSH * 60)
        for i in range(n):
            app.update()
            if c.last is None:
                continue
            p, R = np.array(c.last[0]), np.array(c.last[1])
            s = b.status
            rows.append((i / 60.0, *p.tolist(), float(np.linalg.norm(c.vel[:2])), gap(p, R) if gap else np.nan,
                         s.get("dist") if s.get("dist") is not None else np.nan, s.get("vmax") if s.get("vmax") is not None else np.nan,
                         1.0 if s.get("active") else 0.0, *(s["point"][:2] if s.get("point") is not None else (np.nan,) * 2)))
            if c.ctrl and str(c.ctrl.mode).startswith("CRASHED"):
                break
        c.set_joy(0, 0); up(120)
        A = np.array(rows)
        move = (A[:, 1:3] - p_start[:2]) @ np.array([math.cos(theta), math.sin(theta)])
        crashed = c.ctrl is not None and str(c.ctrl.mode).startswith("CRASHED")
        return A, move, crashed

    out = {}
    for on in (True, False):
        A, move, crashed = run(on)
        tag = "ON" if on else "OFF"
        out[tag] = (A, move, crashed)
        np.save(OUT + f"{TAG}_{tag}_rows.npy", A)   # t, x, y, z, speed, gap, dist ahead, vmax, braking, nearest point xy
        g = A[:, 5]
        say(f"brake {tag}: moved {np.nanmax(move):.2f} m towards it, max speed {np.nanmax(A[:, 4]):.2f} m/s, "
            f"end speed {A[-1, 4]:.2f} m/s, crashed {crashed}" +
            (f", closest gap to the building {np.nanmin(g):.2f} m" if gap else "") +
            f", lidar distance ahead min {np.nanmin(A[:, 6]) if np.isfinite(A[:, 6]).any() else float('nan'):.2f} m, braking {A[:, 8].mean() * 100:.0f}% of the time")
    A_on, m_on, c_on = out["ON"]
    A_off, m_off, c_off = out["OFF"]
    ok("brake ON: no crash", not c_on)
    if MAP == "city":
        g_on, g_off = np.nanmin(A_on[:, 5]), np.nanmin(A_off[:, 5])
        ok(f"brake ON: stops about {BRAKE['margin_m']:g} m before the building (closest gap 2.0 .. 4.5 m)", 2.0 <= g_on <= 4.5, f"{g_on:.2f} m")
        ok("brake ON: stopped (speed < 0.3 m/s at the end)", A_on[-1, 4] < 0.3, f"{A_on[-1, 4]:.2f}")
        ok("brake ON: the lidar saw the building (distance ahead was measured)", np.isfinite(A_on[:, 6]).any())
        ok("brake OFF (to compare): gets much closer or hits it", g_off < 1.0 or c_off, f"closest {g_off:.2f} m, crashed {c_off}")
    else:
        d_on = A_on[np.isfinite(A_on[:, 6]), 6]
        ok(f"brake ON: never closer than 2.0 m to the nearest point ahead, ends near {BRAKE['margin_m']:g} m (2.5 .. 3.5 m) or never moved",
           len(d_on) > 0 and ((d_on.min() >= 2.0 and 2.5 <= d_on[-1] <= 3.5) or np.nanmax(m_on) < 0.1),
           f"min {d_on.min():.2f} m, end {d_on[-1]:.2f} m" if len(d_on) else "no lidar distance")
        ok("brake ON: moves less than with the brake OFF", np.nanmax(m_on) < np.nanmax(m_off) - 0.5,
           f"ON {np.nanmax(m_on):.2f} m, OFF {np.nanmax(m_off):.2f} m")
        ok("brake OFF (to compare): moves towards it (> 0.5 m) or hits", np.nanmax(m_off) > 0.5 or c_off, f"{np.nanmax(m_off):.2f} m, crashed {c_off}")
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        for tag, (A, move, _) in out.items():
            ax[0].plot(A[:, 0], move, label=f"brake {tag}")
            ax[1].plot(A[:, 0], A[:, 5] if gap else A[:, 6], label=f"brake {tag}")
        ax[0].set_ylabel("moved towards obstacle, m"); ax[0].legend(); ax[0].grid(alpha=.3)
        ax[1].set_ylabel("gap to building, m" if gap else "lidar distance ahead, m"); ax[1].set_xlabel("time, s")
        ax[1].axhline(BRAKE["margin_m"], color="r", ls="--", lw=1); ax[1].grid(alpha=.3)
        fig.suptitle(f"lidar brake, {TAG}"); fig.tight_layout(); fig.savefig(OUT + f"{TAG}_track.png", dpi=90)
    except Exception as e:
        say("no plot:", e)
    tl.stop(); up(20)
except Exception:
    import traceback; say("ERROR " + traceback.format_exc()); bad.append("exception")
finally:
    say("RESULT:", "ALL PASSED" if not bad else f"{len(bad)} FAILED: {bad}")
    res.close()
    try:
        os.remove(TMP)
    except OSError:
        pass
    app.close()
