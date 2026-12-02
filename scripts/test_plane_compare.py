"""Stage 4.3 test: the same scripted PLANE flight for the OLD and the NEW code.
Usage (Isaac Sim python, no window):
    ~/isaacsim62/bin/python3 test_plane_compare.py TAG DRONE_PY
Writes into ~/drone_project/logs/plane_fix/:  TAG_plane_frames.csv (every physics frame), TAG_plane_result.txt
"""
import os, sys, shutil, math, builtins, csv
import isaacsim
from isaacsim import SimulationApp
TAG, SRC = sys.argv[1], sys.argv[2]
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = "/home/aybergen/drone_project/logs/plane_fix/"
TMP = f"/home/aybergen/_plane_{TAG}_tmp.usd"
os.makedirs(OUT, exist_ok=True)
res = open(OUT + f"{TAG}_plane_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy("/home/aybergen/drone_city.usd", TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(SRC).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    x = '"folder": "/home/aybergen/drone_project/logs",'
    if x in code: code = code.replace(x, '"folder": "/tmp/_plane_rec",')
    exec(code, {}); up(60); c = builtins._drone_sim
    tl = omni.timeline.get_timeline_interface()
    say(f"== {TAG}: trim at cruise: alpha {math.degrees(c.trim['alpha']):+.2f} deg, elevator {math.degrees(c.trim['elevator']):+.2f} deg, "
        f"thrust {c.trim['thrust']:.1f} N, throttle {100 * c.trim['throttle']:.1f}%")
    frames = []
    def sec(t, seg):
        for _ in range(int(round(t * 60))):
            app.update(); x = c.tel
            if x is None: continue
            frames.append((len(frames) / 60.0, seg, x["mode"].replace(",", ";"), float(c.last[0][2]), float(c.vel[2]), x["roll"], x["pitch"],
                           x["airspeed"], 100 * x["throttle"], x["push"], *x["surf"], x["alpha"] if x["alpha"] is not None else float("nan")))
    c.launch(); up(40)
    say("  launched:", c.flight_mode, round(c.tel["airspeed"], 1), "m/s at", round(float(c.last[0][2]), 1), "m")
    sec(25, "cruise")                                     # joystick centred
    c.set_joy(0.8, 0); sec(10, "turn_right")              # bank right
    c.set_joy(0, 0); sec(15, "release_right")
    c.set_joy(-0.8, 0); sec(10, "turn_left")
    c.set_joy(0, 0); sec(15, "release_left")
    c.set_joy(0, 0.6); sec(4, "nose_up")                  # climb a bit
    c.set_joy(0, 0); sec(15, "release_up")
    c.set_joy(0, -0.6); sec(4, "nose_down")               # dive a bit (faster than cruise)
    c.set_joy(0, 0); sec(15, "release_down")
    c.keys.add("U"); sec(0.4, "throttle_up"); c.keys.discard("U"); sec(20, "more_throttle")    # +10% throttle
    c.keys.add("D"); sec(0.6, "throttle_down"); c.keys.discard("D"); sec(20, "less_throttle")  # -15%: 5% below the start
    say("  end:", c.tel["mode"], "alt", round(float(c.last[0][2]), 1), "airspeed", round(c.tel["airspeed"], 1))
    tl.stop(); up(20)
    with open(OUT + f"{TAG}_plane_frames.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(("t", "segment", "status", "z", "vz", "roll", "pitch", "airspeed", "throttle", "pusher_thrust",
                                       "ail_l", "ail_r", "elevator", "rudder", "alpha"))
        w.writerows(frames)
    c.close(); up(5)
    say("DONE")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
