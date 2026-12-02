"""Stage 1 test: real hover physics. Full Isaac Sim UI without a window, on a copy of the scene."""
import os, shutil, math, asyncio, builtins
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
LOG = "/home/aybergen/drone_project/logs/"; TMP = "/home/aybergen/_stage1_test_tmp.usd"
res = open(LOG + "stage1_result.txt", "w")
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
    ok("re-run cleans up", all(x is None for x in (old.phys_sub, old.input_sub, old.filter_sub, old.win, old.joy_win, old.ctrl)))
    ok("drone is ready", c.ctrl is not None)
    M = c.motors; m = c.params["m"]; W = m * 9.81
    say("mass", round(m, 3), "CoM", np.round(c.params["com"], 4), "trim", np.round(M.trim, 2), "max", round(M.max, 1))
    say("inertia matrix", np.round(c.params["J"], 3).tolist())
    ok("trim thrusts carry the weight", abs(M.trim.sum() - W) < 1e-6 and M.trim[2] > M.trim[0])
    # mixer: limits, and roll/pitch have priority over yaw
    rng = np.random.default_rng(1); worst = 0
    for _ in range(3000):
        M.mix(rng.uniform(-50, 400), rng.normal(size=3) * [40, 40, 5]); worst = max(worst, (M.cmd - M.max).max(), (-M.cmd).max())
    ok("mixer stays in 0..max (3000 random commands)", worst < 1e-9); M.reset()

    rec = []; real = c.push
    def spy(f, q): rec.append((np.array(f, float), np.array(q, float))); real(f, q)
    c.push = spy
    tl = omni.timeline.get_timeline_interface(); tilt = [0.0]; zs = []
    def sec(s):
        for _ in range(int(s * 60)):
            app.update()
            if c.tel: tilt[0] = max(tilt[0], math.hypot(c.tel["roll"], c.tel["pitch"])); zs.append(c.tel["alt"])
    def show(t): x = c.tel; say(f"  {t:<24} pos {np.round(c.last[0], 2)} vel {np.round(c.vel, 2)} R/P/Y {x['roll']:+.1f} {x['pitch']:+.1f} {x['yaw']:+.1f} thrust {np.round(x['thrust'], 1)} max tilt {tilt[0]:.1f} | {x['mode']}"); tilt[0] = 0
    say("== hover"); tl.play(); up(10); zs.clear(); sec(6); show("hover 6 s")
    ok("holds height from the start", max(zs) - min(zs) < 0.15, "range %.3f m" % (max(zs) - min(zs)))
    ok("total thrust = weight", abs(c.tel["thrust"].sum() - W) < 1.0, round(float(c.tel["thrust"].sum()), 1), "weight", round(W, 1))
    rec.clear(); p0, R0, _ = c.last; up(1); n = c.last; step = rec[:4] if rec else []
    p, R = c.last[0], c.last[1]
    ok("4 forces at the 4 propellers, along local up", len(step) == 4 and all(np.linalg.norm(R.T @ (q - p) - r) < 0.01 and (R.T @ f)[2] > 0.999 * np.linalg.norm(f) for (f, q), r in zip(step, M.pos)), "points", [np.round(R.T @ (q - p), 3).tolist() for f, q in step])
    n = len([1 for f, q in rec if 1]); rest = rec[4:]; tot_f = np.linalg.norm(sum((f for f, _ in rest), np.zeros(3)))
    ok("no other lifting force (only yaw torque + tiny air forces)", tot_f < .05, "sum of all the others %.4f N" % tot_f)

    say("== propeller spin (measured from physics)")
    def ang(link):
        x, y, z, w = [float(v) for v in get_physx_interface().get_rigidbody_transformation("/World/stl_drone/Geometry/base_link/" + link)["rotation"]]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    links = ["prop_front_left", "prop_front_right", "prop_rear_left", "prop_rear_right"]; tot = np.zeros(4); a = np.array([ang(l) for l in links])
    for _ in range(60):
        app.update(); b = np.array([ang(l) for l in links]); tot += (b - a + math.pi) % (2 * math.pi) - math.pi; a = b
    rev = tot / (2 * math.pi); want = M.spin * M.thrust / M.max * 6.0
    ok("speed and direction match the thrust (rev/s, + = CCW)", np.abs(rev - want).max() < 0.3, "measured", np.round(rev, 2), "wanted", np.round(want, 2))

    say("== altitude"); z0 = c.last[0][2]; key(K.PAGE_UP, True); sec(3); show("PgUp 3 s"); key(K.PAGE_UP, False); sec(4); z1 = c.last[0][2]; sec(2); show("released 6 s")
    ok("climbs, then holds", z1 - z0 > 4 and abs(c.last[0][2] - z1) < 0.1, round(float(z1 - z0), 2))
    key(K.PAGE_DOWN, True); sec(1.5); key(K.PAGE_DOWN, False); sec(4); show("PgDn 1.5 s + 4 s"); ok("descends", c.last[0][2] < z1 - 1.5)

    def center(): q = c.joy_area; return q.screen_position_x + q.computed_width / 2, q.screen_position_y + q.computed_height / 2
    def grab(dx, dy): x, y = center(); mouse(ME.MOVE, Vec2(x, y)); mouse(ME.LEFT_BUTTON_DOWN); mouse(ME.MOVE, Vec2(x + dx, y + dy))
    def drop(): mouse(ME.LEFT_BUTTON_UP); up(5)
    say("== joystick (real simulated mouse), camera unlocked")
    for name, dx, dy, test in (("forward", 0, -58, lambda t, d: t["pitch"] < -15 and d[0] > 2), ("back", 0, 58, lambda t, d: t["pitch"] > 15 and d[0] < -2),
                               ("right", 58, 0, lambda t, d: t["roll"] > 15 and d[1] < -2), ("left", -58, 0, lambda t, d: t["roll"] < -15 and d[1] > 2)):
        a = c.last[0].copy(); grab(dx, dy); sec(1.3); t = dict(c.tel); sec(.7); d = c.last[0] - a; show(name + " 2 s"); txt = c.joy_label.text
        drop(); sec(7); ok(f"{name}: tilts and flies that way, then stops", test(t, d) and np.linalg.norm(c.vel) < .15, f"roll {t['roll']:+.1f} pitch {t['pitch']:+.1f}", np.round(d, 2), repr(txt)); tilt[0] = 0
    def drag_tilt():   # tilt needed to balance the drag at the current speed: calculated here, not by the controller
        R = c.last[1]; v = R.T @ c.vel; f = np.zeros(3)    # air forces of the body, rotors, wing and tail
        for q in c.models:
            if q is not c.motors and q is not c.pusher:
                for x, _ in q.wrench(v, np.zeros(3))[0]: f = f + R @ x
        return math.degrees(math.atan2(np.linalg.norm(f[:2]), W - f[2]))
    def total(): return math.hypot(c.tel["roll"], c.tel["pitch"])
    a = c.last[0].copy(); grab(0, -29); sec(9); want = c.joy_command()[0] * 10; show("half stick 9 s")
    ok("half stick = about 4.6 m/s, steady tilt", abs(c.vel[0] - want) < .25 and abs(total() - drag_tilt()) < .6, "speed %.2f, target %.2f, tilt %.1f, drag needs %.1f" % (c.vel[0], want, total(), drag_tilt())); drop(); sec(7)
    grab(0, 58); sec(4.5); drop(); sec(8); tilt[0] = 0   # fly back for more space
    say("  position before the full speed test", np.round(c.last[0], 1))
    say("== full speed + climb together"); z0 = c.last[0][2]; sp = []; tl_log = []; grab(0, -58)
    ok("no climb key is active", not (c.kb | c.keys), c.kb, c.keys, "X11 reading:", bool(c.x11.dpy))
    for i in range(20):
        sec(.5); sp.append(c.vel[0]); tl_log.append(total())
    show("full stick 10 s"); say("  speed every 0.5 s:", np.round(sp, 1).tolist()); say("  tilt  every 0.5 s:", np.round(tl_log, 1).tolist())
    v1 = np.linalg.norm(c.vel[:2]); dz = c.last[0][2] - z0; t1, need = total(), drag_tilt()
    ok("STAYS TILTED at top speed, tilt balances the drag", c.tel["pitch"] < -4 and abs(t1 - need) < .6, "tilt %.1f deg, drag needs %.1f deg" % (t1, need)); ok("overshoot below 0.5 m/s", max(sp) < 10.5, round(float(max(sp)), 2))
    key(K.PAGE_UP, True); z0 = c.last[0][2]; sec(2); show("+ PgUp 2 s"); z2 = c.last[0][2]
    r = omni.kit.renderer_capture.acquire_renderer_capture_interface(); f = LOG + "ui_stage1.png"
    if os.path.exists(f): os.remove(f)
    r.capture_next_frame_swapchain(f); up(5); r.wait_async_capture()
    key(K.PAGE_UP, False)
    ok("top speed is 10 m/s", abs(v1 - 10) < .3, round(float(v1), 2)); ok("height held while tilted", abs(dz) < 0.5, "change %.2f m" % dz); ok("PgUp works with the joystick", z2 - z0 > 2, round(float(z2 - z0), 2))
    a = c.last[0].copy(); v0 = np.linalg.norm(c.vel[:2]); drop(); sec(8); d = c.last[0].copy(); show("released 8 s"); sec(3)
    ok("brakes and holds position", np.linalg.norm(c.vel) < .1 and np.linalg.norm(c.last[0] - d) < .2, "from %.1f m/s in %.1f m" % (v0, np.linalg.norm((d - a)[:2])), "drift in 3 s %.3f m" % np.linalg.norm(c.last[0] - d)); tilt[0] = 0

    say("== long flights in every direction: the nose must stay steady, the motors must keep a reserve")
    side = [math.degrees(0)]; 
    for name, dx, dy, t_, sp_ in (("right", 58, 0, 7, 6.0), ("left", -58, 0, 7, 6.0), ("back", 0, 58, 8, 10.0), ("forward-right", 41, -41, 4, 8.48), ("back-left", -41, 41, 4, 8.48)):
        y0 = c.tel["yaw"]; hi = 0; lo = 99; dyaw = 0; grab(dx, dy)
        for _ in range(int(t_ * 60)):
            app.update(); hi = max(hi, c.tel["thrust"].max()); lo = min(lo, c.tel["thrust"].min()); dyaw = max(dyaw, abs((c.tel["yaw"] - y0 + 180) % 360 - 180))
        show(f"{name} {t_} s"); txt = c.joy_label.text; sp = np.linalg.norm(c.vel[:2]); t1, need = total(), drag_tilt(); a = c.last[0].copy(); drop(); sec(9); d = c.last[0].copy(); sec(2)
        ok(f"{name}: right speed, steady nose, motor reserve", abs(sp - sp_) < .8 and dyaw < 5 and hi < .93 * M.max and lo > .07 * M.max, "speed %.1f (target %.1f), nose moved %.1f deg, motors %.0f..%.0f%%, tilt %.1f, drag needs %.1f" % (sp, sp_, dyaw, 100 * lo / M.max, 100 * hi / M.max, t1, need), repr(txt))
        ok("  stops and holds", np.linalg.norm(c.vel) < .1 and np.linalg.norm(c.last[0] - d) < .2, "stopped in %.1f m" % np.linalg.norm((d - a)[:2]))
    tilt[0] = 0
    say("== yaw"); c.lock(); up(120); ui.Workspace.get_window("Viewport").focus(); up(10)
    for k, sg in ((K.Q, 1), (K.E, -1)):
        y0 = c.tel["yaw"]; p0 = c.last[0].copy(); key(k, True); sec(3); th = c.motors.thrust.copy(); key(k, False); y1 = c.tel["yaw"]; show(k.name + " 3 s"); sec(6); y2 = c.tel["yaw"]; sec(2)
        ok(f"{k.name} turns {'left' if sg > 0 else 'right'}, then holds", sg * (y1 - y0) > 15 and abs(c.tel["yaw"] - y2) < 1, "turned %.0f deg, final %.0f" % (y1 - y0, y2), "moved %.2f m" % np.linalg.norm(c.last[0] - p0))
    key(K.Q, True); sec(1); d = M.thrust - M.trim * (M.thrust.sum() / M.trim.sum()); key(K.Q, False); sec(6)
    ok("yaw comes from the motors: CW pair up, CCW pair down", d[0] > 1 and d[3] > 1 and d[1] < -1 and d[2] < -1, np.round(d, 1)); c.unlock(); up(5); tilt[0] = 0

    say("== land, stay, take off"); key(K.PAGE_DOWN, True); sec(14); show("PgDn 14 s"); L = c.tel["mode"]; th = c.tel["thrust"].sum(); key(K.PAGE_DOWN, False); sec(3); show("released")
    ok("lands, motors stop", "LANDED" in L and th < 5 and "LANDED" in c.tel["mode"] and c.last[0][2] < .4)
    key(K.PAGE_UP, True); sec(3); key(K.PAGE_UP, False); sec(4); show("take off"); ok("takes off again", c.last[0][2] > 2 and tilt[0] < 10 and np.linalg.norm(c.vel) < .15)
    say("== Stop / Play"); tl.stop(); up(30); ok("reset after Stop", c.last is None and c.tel is None and M.thrust.sum() == 0); say("  panel:", c.label.text)
    tl.play(); zs.clear(); sec(4); show("Play again"); ok("hovers again", abs(c.last[0][2] - 2) < .2 and max(zs) - min(zs) < .2); tl.stop(); up(20)
    root = ctx.get_stage().GetRootLayer().ExportToString(); ok("propeller drives are not in the scene file layer", "targetVelocity" not in root)

    say("== config: mass 12 kg"); ns2 = {}; exec(code.replace('"mass": 14.5', '"mass": 12.0'), ns2); up(30); c = builtins._drone_sim; M = c.motors; tl.play(); sec(5); show("12 kg hover")
    ok("12 kg works (physics mass too)", abs(c.tel["thrust"].sum() - 12 * 9.81) < 1 and abs(c.last[0][2] - 2) < .2, round(float(c.tel["thrust"].sum()), 1)); tl.stop(); up(20)
    exec(code, ns2); up(30); c = builtins._drone_sim; ok("back to 14.5 kg", c.ctrl is not None and abs(c.params["m"] - 14.5) < .01 and abs(c.params["J"][2, 2] - 3.6) < 1, round(c.params["m"], 3), np.round(np.diag(c.params["J"]), 3))
    c.close(); up(5); ok("close() removes everything", all(x is None for x in (c.phys_sub, c.input_sub, c.stop_sub, c.filter_sub, c.win, c.joy_win, c.x11.dpy)))
    say("\nRESULT:", "all passed" if not bad else f"FAILED: {bad}")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
