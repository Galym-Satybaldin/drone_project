"""Stage 4.2 test: the same scripted hover flight for the OLD and the NEW hover controller.
Usage (Isaac Sim python, no window):
    <ISAAC_SIM>/bin/python3 test_hover_compare.py TAG DRONE_PY
TAG = before or after. Writes into logs/hover_compare/:
    TAG_maneuver.csv  (flight log, 20 Hz)    TAG_frames.csv (every physics frame: speed, attitude, command)
    TAG_step.csv      (attitude step test)   TAG_auto.csv   (TRANSITION to PLANE and back to HOVER)
    TAG_result.txt
"""
import os, sys, shutil, math, builtins, glob, csv
import paths   # project paths from project.cfg
import isaacsim
from isaacsim import SimulationApp
TAG, SRC = sys.argv[1], sys.argv[2]
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("hover_compare") + "/"
REC = OUT + f"_rec_{TAG}/"
TMP = paths.tmp_scene(f"hover_{TAG}")
os.makedirs(OUT, exist_ok=True)
res = open(OUT + f"{TAG}_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.rmtree(REC, ignore_errors=True)
    shutil.copy(paths.SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(SRC).read(); ns = {}
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")      # never read the real keyboard
    code = paths.redirect_flight_log(code, REC[:-1])
    exec(code, ns); up(60); c = builtins._drone_sim
    import horn_test_hook; horn_test_hook.load(app, c)       # HORN=off|on: sensor horn (not set = no horn)
    G = 9.81
    tl = omni.timeline.get_timeline_interface()
    frames = []
    def sample(seg):
        t = c.tel
        if t is None: return
        cmd = t.get("att_cmd") or (float("nan"), float("nan"))
        frames.append((len(frames) / 60.0, seg, t["mode"].replace(",", ";"), *c.vel, t["roll"], t["pitch"], t["yaw"], *cmd,
                       float(t["thrust"].sum()), t["push"], float(c.last[0][2])))
    def sec(t, seg=""):
        for _ in range(int(round(t * 60))):
            app.update(); sample(seg)
    def last_csv(name):
        f = sorted(glob.glob(REC + "flight_*.csv"), key=os.path.getmtime)[-1]
        shutil.copy(f, OUT + f"{TAG}_{name}.csv"); return f

    # ---------------- 0. numbers: inertia, and the wing in hover (5 m/s forward, different pitch)
    J, m = c.params["J"], c.params["m"]
    say(f"== mass {m:.2f} kg, inertia Ixx Iyy Izz = {np.round(np.diag(J), 2)} kg*m2")
    say("== wing + tail + fins + body drag at 5 m/s forward (world axes, N). Nose down = negative pitch")
    for th in (5, 0, -4, -10, -20):
        a = math.radians(th)
        R = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])
        vb = R.T @ np.array([5.0, 0, 0])
        F = np.zeros(3)
        for mdl in c.models[1:]:
            if mdl is c.pusher: continue
            for f_, _ in mdl.wrench(vb, np.zeros(3))[0]: F += R @ f_
        say(f"  pitch {th:+4d} deg: up force {F[2]:+6.1f} N   drag {-F[0]:5.1f} N")
    c.aero.reset()

    # ---------------- 1. scripted hover flight
    say(f"== {TAG}: scripted hover flight ({SRC})")
    c.set_mode("HOVER"); up(5); tl.play(); sec(3, "hover")
    # climb to 15 m first, so the moves are away from the ground
    c.keys.add("U"); sec(7, "climb"); c.keys.discard("U"); sec(4, "hover")
    for seg, joy, t_on, t_off in (("forward", (0, 1), 12, 12), ("right", (1, 0), 8, 10), ("back", (0, -1), 8, 10)):
        c.set_joy(*joy); sec(t_on, seg); c.set_joy(0, 0); sec(t_off, seg + "_stop")
    c.keys.add("TR"); sec(5, "yaw"); c.keys.discard("TR"); sec(5, "yaw_stop")
    say("  end:", c.tel["mode"], "pos", np.round(c.last[0], 2))
    tl.stop(); up(20); last_csv("maneuver")
    with open(OUT + f"{TAG}_frames.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(("t", "segment", "status", "vx", "vy", "vz", "roll", "pitch", "yaw", "roll_cmd", "pitch_cmd",
                                       "lift_thrust", "pusher_thrust", "z"))
        w.writerows(frames)

    # ---------------- 2. attitude step response (the tilt command jumps, no smoothing)
    say("== attitude step test")
    frames.clear(); c.set_mode("HOVER"); up(5); tl.play(); sec(3)
    hv = c.controllers["HOVER"]; target = [np.zeros(2)]
    hv.tilt_command = lambda st, stick, dt: setattr(hv, "a", target[0].copy())
    rows = []
    for name, a, cr, cp in (("roll +5", (0, -G * math.tan(math.radians(5))), 5, 0), ("level", (0, 0), 0, 0),
                            ("pitch +5", (-G * math.tan(math.radians(5)), 0), 0, 5), ("level", (0, 0), 0, 0)):
        target[0] = np.array(a, float)
        for _ in range(150):
            app.update(); t = c.tel
            rows.append((len(rows) / 60.0, name, cr, cp, t["roll"], t["pitch"]))
    del hv.tilt_command
    tl.stop(); up(20)
    with open(OUT + f"{TAG}_step.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(("t", "step", "roll_cmd", "pitch_cmd", "roll", "pitch")); w.writerows(rows)

    # ---------------- 3. TRANSITION to PLANE, then HOVER again (the transition must still work)
    say("== TRANSITION -> PLANE -> HOVER")
    frames.clear(); c.set_mode("TRANSITION")
    for _ in range(150):
        sec(1, "auto")
        if c.flight_mode == "PLANE": break
    say("  reached", c.flight_mode, "after", round(len(frames) / 60), "s, airspeed", round(c.tel["airspeed"], 1))
    sec(5, "plane"); c.set_mode("HOVER")
    for _ in range(60):
        sec(1, "back")
        if c.flight_mode == "HOVER" and np.linalg.norm(c.vel[:2]) < 0.1: break
    sec(3, "hover"); say("  end:", c.flight_mode, c.tel["mode"], "speed", round(float(np.linalg.norm(c.vel[:2])), 2), "alt", round(float(c.last[0][2]), 1))
    tl.stop(); up(20); last_csv("auto")
    c.close(); up(5)
    say("DONE")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    shutil.rmtree(REC, ignore_errors=True)
    app.close()
