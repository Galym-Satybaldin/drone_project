"""Stage 2 test: plane flight. Full Isaac Sim UI without a window, on a copy of the scene."""
import os, shutil, math, asyncio, builtins
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
LOG = "/home/aybergen/drone_project/logs/"; TMP = "/home/aybergen/_stage2_test_tmp.usd"
res = open(LOG + "stage2_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
bad = []
def ok(name, cond, *info):
    say(("OK   " if cond else "FAIL ") + name, *info)
    if not cond: bad.append(name)
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd, omni.ui as ui, omni.kit.renderer_capture
    from omni.physx import get_physx_interface
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("omni.kit.ui_test", True)
    def up(n): [app.update() for _ in range(n)]
    up(60)
    from omni.kit.ui_test import Vec2
    from omni.kit.ui_test.input import emulate_mouse, emulate_keyboard
    from carb.input import KeyboardInput as K, KeyboardEventType as KE, MouseEventType as ME
    def run(co):
        f = asyncio.ensure_future(co)
        for _ in range(500):
            if f.done(): break
            app.update()
        return f.result()
    def key(k, d): run(emulate_keyboard(KE.KEY_PRESS if d else KE.KEY_RELEASE, k, 0)); up(3)
    def mouse(t, p=None): run(emulate_mouse(t, p) if p is not None else emulate_mouse(t)); up(3)
    shutil.copy("/home/aybergen/drone_city.usd", TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open("/home/aybergen/drone_project/scripts/drone.py").read(); ns = {}
    # The test must never read the user's real keyboard (they may be flying in their own Isaac Sim window)
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    exec(code, ns); up(20); old = builtins._drone_sim; exec(code, ns); up(60); c = builtins._drone_sim
    M = c.motors; A = c.aero; P = c.pusher; com = c.params["com"]; m = c.params["m"]; W = m * 9.81; tr = c.trim; V0 = 22.0
    tl = omni.timeline.get_timeline_interface(); st = ctx.get_stage()
    say("== geometry used"); say("  wing strips", A.nw, "area", round(A.area[:A.nw].sum(), 4), "| tail", round(A.area[A.nw:A.nt].sum(), 4), "| fins", np.round(A.area[A.nt:], 4))
    ok("areas match the measured values", abs(A.area[:A.nw].sum() - .662) < 1e-6 and abs(A.area[A.nw:A.nt].sum() - .1227) < 1e-6)
    say("== physics checks without flying (controller not used)")
    def tot(V, al, be=0.0, om=(0, 0, 0), s=(0, 0, 0, 0)):
        v = V * np.array([math.cos(al) * math.cos(be), math.sin(be), -math.sin(al) * math.cos(be)])
        F, tq, cl, sg = A.compute(v, np.array(om, float), np.array(s, float)); return F.sum(0), tq + np.cross(A.r - com, F).sum(0), cl, sg
    al, de = tr["alpha"], tr["elevator"]; S0 = (0, 0, de, 0)
    say("  trim: alpha %.2f elevator %.2f thrust %.1f throttle %.2f margin %.1f%% | stall %.1f m/s at %.1f deg, CLmax %.2f" % (math.degrees(al), math.degrees(de), tr["thrust"], tr["throttle"], 100 * tr["margin"], c.v_stall, c.alpha_stall, c.cl_max))
    F, T, cl, _ = tot(V0, al, s=S0); L = F[2] * math.cos(al) - F[0] * math.sin(al)
    ok("at cruise the wing + tail carry the weight", abs(L + tr["thrust"] * math.sin(al) - W) < 1.5, "lift %.1f N, weight %.1f N" % (L, W))
    ok("lift grows with speed squared", abs(tot(2 * V0, al, s=S0)[0][2] / F[2] - 4) < 1e-6)
    ok("left and right are equal", abs(F[1]) < 1e-9 and abs(T[0]) < 1e-9 and abs(T[2]) < 1e-9)
    d = .02; base = T
    ok("pitch stable (nose up -> nose-down torque)", tot(V0, al + d, s=S0)[1][1] > base[1])
    ok("yaw stable (turns into the wind)", tot(V0, al, be=d, s=S0)[1][2] > 0)
    ok("roll, pitch, yaw damping", all(np.array(tot(V0, al, om=np.eye(3)[i] * .3, s=S0)[1] - base)[i] < 0 for i in range(3)), [round(float((tot(V0, al, om=np.eye(3)[i] * .3, s=S0)[1] - base)[i]), 2) for i in range(3)])
    x = tot(V0, al, s=(.1, -.1, de, 0))[1]; ok("left aileron down + right up = roll right", x[0] - base[0] > 1, np.round(x - base, 2))
    x = tot(V0, al, s=(0, 0, de + .1, 0))[1]; ok("elevator down = nose down", x[1] - base[1] > 1, np.round(x - base, 2))
    x = tot(V0, al, s=(0, 0, de, .1))[1]; ok("rudder right = nose right", x[2] - base[2] < -.1, np.round(x - base, 2))
    one = slice(0, 1); e = np.linspace(-.5, .6, 4001); pk = [float(A.strips(one, np.array([math.cos(q)]), np.array([-math.sin(q)]), np.zeros(1))[3][0]) for q in e]
    lim = [q for q, x_ in zip(pk, e) if abs(x_ + A.zl[0]) < .45]
    ok("a wing strip really reaches cl_max and cl_min from CONFIG", abs(max(lim) - 1.3) < .05 and abs(min(lim) + .8) < .06, "peaks %.2f and %.2f" % (max(lim), min(lim)))
    half = range(0, A.nw, 2); se = [(round(float(A.r[i, 1]), 2), round(math.degrees(A.hi[i] - A.zl[i]), 1)) for i in half]; say("  stall centre (y, body angle of attack deg):", se)
    cls = [tot(V0, math.radians(q))[2] for q in (0, 4, 8, 10, 12, 16, 20, 30)]; say("  wing CL at 0,4,8,10,12,16,20,30 deg:", np.round(cls, 2)); ok("wing stalls", cls[-3] < max(cls) - .15)
    worst = 0
    for al_ in np.linspace(-math.pi, math.pi, 73):
        for be_ in (-1.2, 0, 1.2):
            q, _, _, _ = tot(10, al_, be_); v = 10 * np.array([math.cos(al_) * math.cos(be_), math.sin(be_), -math.sin(al_) * math.cos(be_)]); worst = max(worst, float(q @ v))
    ok("air never gives energy to the drone (any direction)", worst < 1e-6, "largest power %.3f W" % worst)

    say("== helpers"); rec = []
    def tel(): return c.tel
    log = []
    def sec(t):
        for _ in range(int(t * 60)):
            app.update()
            if c.tel: log.append((c.tel["alt"], c.tel["airspeed"], c.tel["roll"], c.tel["pitch"], c.tel["alpha"] or 0, c.tel["yaw"], c.tel["stall"]))
    def show(t): x = c.tel; say(f"  {t:<22} pos {np.round(c.last[0], 1)} air {x['airspeed']:.1f} climb {x['vz']:+.1f} R/P/Y {x['roll']:+.1f} {x['pitch']:+.1f} {x['yaw']:+.0f} AoA {x['alpha'] or 0:+.1f} thr {100 * x['throttle']:.0f}% push {x['push']:.1f} surf {np.round(x['surf'], 1)} lift motors {x['thrust'].sum():.1f} stall {x['stall']:.2f} | {x['mode']}")
    import omni.kit.ui_test as T_
    def click(txt):
        b = T_.find_all(f"Drone Control//Frame/**/Button[*].text=='{txt}'"); ok("button found: " + txt, len(b) == 1); run(b[0].click()); up(5)
    def center(): q = c.joy_area; return q.screen_position_x + q.computed_width / 2, q.screen_position_y + q.computed_height / 2
    def grab(dx, dy): x, y = center(); mouse(ME.MOVE, Vec2(x, y)); mouse(ME.LEFT_BUTTON_DOWN); mouse(ME.MOVE, Vec2(x + dx, y + dy))
    def drop(): mouse(ME.LEFT_BUTTON_UP); up(3)
    def shot(n):
        r = omni.kit.renderer_capture.acquire_renderer_capture_interface(); f = LOG + n
        if os.path.exists(f): os.remove(f)
        r.capture_next_frame_swapchain(f); up(5); r.wait_async_capture()
    BL = "/World/stl_drone/Geometry/base_link/"
    def quat(path):
        x, y, z, w = [float(v) for v in get_physx_interface().get_rigidbody_transformation(path)["rotation"]]
        return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    def joint_angles():   # real angles of the visible parts, measured from physics (not from my code)
        R = quat("/World/stl_drone/Geometry/base_link"); out = []
        for n, ax in (("aileron_left", (.015, -1, 0)), ("aileron_right", (-.015, -1, 0)), ("elevator", (0, -1, 0)), ("rudder", (-.012, 0, 1))):
            q = R.T @ quat(BL + n) @ Q0[n].T; v = np.array([q[2, 1] - q[1, 2], q[0, 2] - q[2, 0], q[1, 0] - q[0, 1]]) / 2
            out.append(math.degrees(math.asin(float(np.clip(v @ np.array(ax), -1, 1)))))
        return np.array(out)
    from pxr import UsdGeom
    Q0 = {}; xc = UsdGeom.XformCache(); bi = xc.GetLocalToWorldTransform(st.GetPrimAtPath(BL[:-1])).GetInverse()
    for n in ("aileron_left", "aileron_right", "elevator", "rudder"): Q0[n] = np.array(xc.GetLocalToWorldTransform(st.GetPrimAtPath(BL + n)) * bi)[:3, :3].T

    say("== LAUNCH (real button click, app stopped)"); c.lock(); up(30); click("LAUNCH AT CRUISE SPEED (TEST)"); up(25)
    ok("playing in PLANE mode", tl.is_playing() and c.flight_mode == "PLANE" and c.tel["mode"] == "PLANE"); show("just launched")
    a = c.last[0].copy(); ok("starts at 200 m at cruise speed", abs(a[2] - 200) < 1.5 and abs(c.tel["airspeed"] - V0) < .7 and abs(a[0] + 400) < 25)
    log.clear(); sec(12); show("hands off 12 s"); g = np.array(log)
    ok("flies straight and level, hands off", np.ptp(g[:, 0]) < 4 and abs(g[:, 1] - V0).max() < 1 and abs(g[:, 2]).max() < 2 and abs(c.last[0][1] - 5.4) < 5, "height range %.2f m, speed %.2f..%.2f, max roll %.2f, side move %.2f m" % (np.ptp(g[:, 0]), g[:, 1].min(), g[:, 1].max(), abs(g[:, 2]).max(), c.last[0][1] - 5.4))
    ok("lift motors are off, only wing + pusher", c.tel["thrust"].sum() < .01 and c.tel["push"] > 10, round(float(c.tel["push"]), 1))
    ok("matches the calculated trim", abs(c.tel["alpha"] - math.degrees(al)) < .5 and abs(c.tel["surf"][2] - math.degrees(de)) < 1, "AoA %.2f / %.2f, elevator %.2f / %.2f" % (c.tel["alpha"], math.degrees(al), c.tel["surf"][2], math.degrees(de)))
    shot("ui_stage2_level.png")

    def relaunch(): drop(); click("LAUNCH AT CRUISE SPEED (TEST)"); up(25); sec(1.5); log.clear()
    say("== bank and turn (joystick with the mouse)")
    for name, dx, sg in (("right", 58, 1), ("left", -58, -1)):
        relaunch(); y0 = c.tel["yaw"]; z0 = c.last[0][2]; grab(dx, 0); peak = np.zeros(4); worst = 0
        for i in range(36):
            app.update(); j = joint_angles(); peak = np.where(abs(j) > abs(peak), j, peak)
        sec(4.5); show(f"joystick {name} 5 s"); txt = c.joy_label.text; t = dict(c.tel); turned = (t["yaw"] - y0 + 180) % 360 - 180
        if name == "right": shot("ui_stage2_turn.png")
        be = math.degrees(math.asin((c.last[1].T @ c.vel)[1] / t["airspeed"]))
        ok(f"{name}: banks and turns {name}", sg * t["roll"] > 25 and sg * turned < -40, "roll %.0f, turned %.0f deg, sideslip %.1f deg, height change %.1f m" % (t["roll"], turned, be, c.last[0][2] - z0), repr(txt))
        ok("  ailerons visibly move in opposite directions", peak[0] * sg > 1 and peak[1] * sg < -1, "peak measured L R E Rud", np.round(peak, 1))
        ok("  sideslip below 5 deg", abs(be) < 5); drop(); sec(4); show("released"); ok("  wings level again", abs(c.tel["roll"]) < 3)
    say("== pitch")
    for name, dy, sg in (("up", -40, 1), ("down", 40, -1)):
        relaunch(); z0 = c.last[0][2]; e0 = joint_angles()[2]; p0 = c.tel["pitch"]; grab(0, dy); pk = 0
        for i in range(30): app.update(); q = joint_angles()[2] - e0; pk = q if abs(q) > abs(pk) else pk
        sec(1.5); t = dict(c.tel); show(f"joystick {name} 2 s"); dz = c.last[0][2] - z0; txt = c.joy_label.text; drop(); sec(5); show("released 5 s")
        ok(f"joystick {name} = nose {name}", sg * (t["pitch"] - p0) > 3 and sg * dz > 1, "pitch %.1f -> %.1f, height %+.1f m" % (p0, t["pitch"], dz), repr(txt)); ok("  elevator moves the right way (up = -)", sg * pk < -.5, round(float(pk), 2))
    say("== throttle (keys)")
    relaunch(); t0 = c.tel["throttle"]; v0 = c.tel["airspeed"]; key(K.PAGE_UP, True); up(10); lab = c.alt_label.text; sec(1.5); key(K.PAGE_UP, False); sec(6); show("PgUp"); ok("Page Up = more throttle", c.tel["throttle"] > .95 and c.tel["push"] > tr["thrust"] + 3 and (c.tel["airspeed"] > v0 + 1 or c.tel["vz"] > 1), lab, "thr %.2f -> %.2f" % (t0, c.tel["throttle"]))
    relaunch(); log.clear(); key(K.PAGE_DOWN, True); sec(4); key(K.PAGE_DOWN, False); sec(12); show("PgDn to 0% + 12 s"); g = np.array(log)
    ok("no throttle: glides down without stalling", c.tel["throttle"] < .01 and c.tel["vz"] < -.5 and g[:, 6].max() < .5 and abs(c.tel["roll"]) < 5, "min speed %.1f, max AoA %.1f, stall part %.2f" % (g[:, 1].min(), g[:, 4].max(), g[:, 6].max()))
    grab(0, -58); log.clear(); sec(6); show("joystick full up, no throttle"); g = np.array(log); ok("stall protection works (full nose up, no throttle)", g[:, 6].max() < .6 and abs(g[:, 2]).max() < 20, "max AoA %.1f, stall part %.2f, min speed %.1f, max roll %.1f" % (g[:, 4].max(), g[:, 6].max(), g[:, 1].min(), abs(g[:, 2]).max())); drop()
    say("== all together: turn + nose up + throttle"); relaunch(); grab(40, -30); key(K.PAGE_UP, True); sec(5); show("5 s"); ok("stays in control", c.tel["roll"] > 12 and c.tel["throttle"] > .9 and "CRASH" not in c.tel["mode"] and c.tel["stall"] < .5); key(K.PAGE_UP, False); drop(); sec(4)
    ang = joint_angles(); ok("visible surfaces = servo angles", np.abs(ang - c.tel["surf"]).max() < 1.0, "visible", np.round(ang, 1), "servo", np.round(c.tel["surf"], 1))
    say("== Stop: everything back to normal"); tl.stop(); up(30)
    w = UsdGeom.XformCache().GetLocalToWorldTransform(st.GetPrimAtPath(BL[:-1])).ExtractTranslation(); ses = st.GetSessionLayer()
    left = [str(q) for q in ("/World/stl_drone.xformOp:translate", "/World/stl_drone.xformOp:orient", BL[:-1] + ".physics:velocity") if ses.GetAttributeAtPath(q)]
    ok("drone is back at the start, mode HOVER", np.linalg.norm(np.array(w) - [-88.89, 5.38, 2]) < .02 and c.flight_mode == "HOVER" and not left, np.round(w, 2), left)
    root = ctx.get_stage().GetRootLayer(); ra = root.GetAttributeAtPath("/World/stl_drone.xformOp:translate").default
    ok("saved scene position not changed", abs(ra[2] - 2) < 1e-6 and "targetPosition" not in root.ExportToString(), ra)
    tl.play(); up(30); z = c.last[0].copy(); sec(4); show("Play = hover"); ok("hover works again, starts still", abs(c.last[0][2] - 2) < .1 and np.linalg.norm(c.vel) < .05 and c.tel["mode"] == "HOVER"); ok("surfaces are held in the middle", np.abs(joint_angles()).max() < .5, np.round(joint_angles(), 2))
    say("== launch while hovering (no Stop before)"); click("LAUNCH AT CRUISE SPEED (TEST)"); up(25); sec(2); show("launched"); ok("launch works during Play", c.tel["mode"] == "PLANE" and abs(c.tel["airspeed"] - V0) < 1 and c.last[0][2] > 195)
    tl.stop(); up(30); c.close(); up(5); ok("close() removes everything", all(x is None for x in (c.phys_sub, c.input_sub, c.stop_sub, c.filter_sub, c.win, c.joy_win)))
    say("\nRESULT:", "all passed" if not bad else f"FAILED: {bad}")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
