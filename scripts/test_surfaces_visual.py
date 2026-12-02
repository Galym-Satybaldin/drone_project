"""Stage 4.3 test: do the ailerons, elevator and rudder MOVE ON SCREEN?
Renders close-up pictures with the surfaces at 0, + and - (headless Isaac Sim, copy of the scene) and compares
the pixels. Also reads the real link angles from the physics engine.
Usage:  ~/isaacsim62/bin/python3 test_surfaces_visual.py [DRONE_PY] [OUT_PREFIX]
Pictures: ~/drone_project/logs/plane_fix/<OUT_PREFIX>_surfaces.png
"""
import os, sys, shutil, math, builtins
import isaacsim
from isaacsim import SimulationApp
SRC = sys.argv[1] if len(sys.argv) > 1 else "/home/aybergen/drone_project/scripts/drone.py"
TAG = sys.argv[2] if len(sys.argv) > 2 else "after"
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = "/home/aybergen/drone_project/logs/plane_fix/"
TMP = f"/home/aybergen/_surf_{TAG}_tmp.usd"
os.makedirs(OUT, exist_ok=True)
res = open(OUT + f"{TAG}_surfaces_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
bad = []
def ok(name, cond, *info):
    say(("OK   " if cond else "FAIL ") + name, *info)
    if not cond: bad.append(name)
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from omni.physx import get_physx_interface
    from pxr import Gf, Usd, UsdGeom, Sdf
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy("/home/aybergen/drone_city.usd", TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(SRC).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    x = '"folder": "/home/aybergen/drone_project/logs",'
    if x in code: code = code.replace(x, '"folder": "/tmp/_surf_rec",')
    exec(code, {}); up(60); c = builtins._drone_sim
    MODE = os.environ.get("SURF_MODE", "HOVER")
    if os.environ.get("SURF_OPVIEW"):        # like autostart.py: the Operator View runs too
        exec(open("/home/aybergen/drone_project/scripts/operator_view.py").read(), {}); up(60)
    st = ctx.get_stage(); tl = omni.timeline.get_timeline_interface()
    BASE = "/World/stl_drone/Geometry/base_link"; BL = BASE + "/"
    MAXA = 20.0

    def pose(path):
        t = get_physx_interface().get_rigidbody_transformation(path)
        x, y, z, w = [float(v) for v in t["rotation"]]
        R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        return np.array([float(v) for v in t["position"]]), R

    # surfaces are forced to a test angle on every physics step, in HOVER (the mode where they did nothing before)
    target = [np.zeros(4)]
    hv = c.controllers[MODE]; orig = hv.update
    def forced(*a, **k):
        orig(*a, **k); c.servos.cmd = np.radians(target[0])
    hv.update = forced
    if MODE == "PLANE":
        c.launch(); up(60); up(60)
        say("  PLANE launched:", c.flight_mode, c.tel and c.tel["mode"], "airspeed", c.tel and round(c.tel["airspeed"], 1))
    else:
        c.set_mode("HOVER"); up(5); tl.play(); up(180)

    # views of the left aileron and of the tail: the main viewport camera, fixed to the drone's pose now
    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
    vp = get_active_viewport()
    VIEWS = {"aileron": ((0.30, 1.60, 0.60), (-0.13, 0.88, 0.08)), "tail": ((-0.10, 0.80, 0.55), (-0.80, 0.0, 0.10))}
    if os.environ.get("SURF_DEBUG"):
        VIEWS["wide"] = ((3.0, 3.0, 1.5), (0.0, 0.0, 0.0))
    cnt = [0]
    def grab(view):
        eye_b, look_b = VIEWS[view]
        tl.pause(); up(3); p0, R0 = pose(BASE)
        c.set_camera(p0 + R0 @ np.array(eye_b), p0 + R0 @ np.array(look_b)); up(10)
        cnt[0] += 1; f = f"/tmp/_surf_{TAG}_{cnt[0]}.png"
        if os.path.exists(f): os.remove(f)
        cap = capture_viewport_to_file(vp, f)
        for _ in range(200):
            app.update()
            if os.path.exists(f) and os.path.getsize(f) > 0: break
        up(3)
        img = plt.imread(f)[:, :, :3]; os.remove(f); tl.play(); up(2)
        return (img * 255).astype(np.uint8) if img.dtype != np.uint8 else img
    cams = VIEWS

    # hinge axes in body axes (X nose, Y left, Z up), chosen so that + = trailing edge down (rudder: trailing edge right)
    HINGE = {"aileron_left": (.015, -1, 0), "aileron_right": (-.015, -1, 0), "elevator": (0, -1, 0), "rudder": (-.012, 0, 1)}
    def link_angles():
        """Real SIGNED angles of the visible parts relative to the body, from physics (deg)."""
        _, Rb = pose(BASE); out = []
        for n, ax in HINGE.items():
            _, Rl = pose(BL + n); q = Rb.T @ Rl @ Q0[n].T
            v = np.array([q[2, 1] - q[1, 2], q[0, 2] - q[2, 0], q[1, 0] - q[0, 1]]) / 2
            ax = np.array(ax) / np.linalg.norm(ax)
            out.append(math.degrees(math.asin(float(np.clip(v @ ax, -1, 1)))))
        return np.array(out)
    Q0 = {}
    tl.pause(); up(2); _, Rb = pose(BASE)
    for n in ("aileron_left", "aileron_right", "elevator", "rudder"):
        _, Rl = pose(BL + n); Q0[n] = Rb.T @ Rl
    tl.play(); up(2)

    shots = {}
    for name, ang in (("zero", (0, 0, 0, 0)), ("plus", (MAXA, -MAXA, MAXA, MAXA)), ("minus", (-MAXA, MAXA, -MAXA, -MAXA))):
        target[0] = np.array(ang, float); up(90)
        tl.pause(); up(2); la = link_angles(); tl.play()
        say(f"  {name:5s}: servo {np.round(np.degrees(c.servos.angle), 1)}  physics link angle from zero {np.round(la, 1)}")
        shots[name] = {k: grab(k) for k in cams}
        if name != "zero":
            ok(f"visible parts turn the commanded way, right axis and direction ({name})",
               np.all(np.abs(la - np.array(ang)) < 2.0), "measured", np.round(la, 1), "commanded", ang)
    for k in cams:
        d1 = np.abs(shots["plus"][k].astype(int) - shots["zero"][k].astype(int)).sum(2)
        d2 = np.abs(shots["minus"][k].astype(int) - shots["zero"][k].astype(int)).sum(2)
        n1, n2 = int((d1 > 60).sum()), int((d2 > 60).sum())
        ok(f"picture changes when the surfaces move ({k} camera)", n1 > 500 and n2 > 500, f"changed pixels: + {n1}, - {n2}")
    # the TEST SURFACES button (what you will use in the real window)
    hv.update = orig; target[0] = np.zeros(4); up(60)
    c.test_surfaces(); peak = np.zeros((2, 4))
    for _ in range(int(6.5 * 60)):
        app.update(); a = np.degrees(c.servos.angle); peak[0] = np.maximum(peak[0], a); peak[1] = np.minimum(peak[1], a)
    say("  TEST SURFACES button: max", np.round(peak[0], 1), "min", np.round(peak[1], 1))
    ok("TEST SURFACES button moves every surface both ways", np.all(peak[0] > 20) and np.all(peak[1] < -20))
    ok("TEST SURFACES ends by itself, surfaces back to 0", c.surf_test is None and np.abs(np.degrees(c.servos.angle)).max() < 1, np.round(np.degrees(c.servos.angle), 1))
    tl.stop(); up(20)

    fig, axs = plt.subplots(len(cams), 3, figsize=(15, 3.5 * len(cams)))
    for i, k in enumerate(cams):
        for j, (name, lab) in enumerate((("minus", f"-{MAXA:.0f} deg"), ("zero", "0 deg"), ("plus", f"+{MAXA:.0f} deg"))):
            axs[i, j].imshow(shots[name][k]); axs[i, j].set_title(f"{k}: surfaces {lab}"); axs[i, j].axis("off")
    fig.suptitle(f"{TAG.upper()}: close-up, surfaces commanded to -{MAXA:.0f} / 0 / +{MAXA:.0f} deg "
                 "(+ = trailing edge down; rudder + = trailing edge right)")
    fig.tight_layout(); fig.savefig(OUT + f"{TAG}_surfaces.png", dpi=90); plt.close(fig)
    c.close(); up(5)
    say("\nRESULT:", "all passed" if not bad else f"FAILED: {bad}")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
