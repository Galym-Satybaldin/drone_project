#!/usr/bin/env python3
"""PLANE-MODE REALISM AUDIT (Stage 4.5). Flies standard flight-test manoeuvres in a headless Isaac Sim and writes a
report card (PASS / WARN / FAIL) against what a CUAV VT240-class aircraft should do.
The flight code (drone.py) is NOT changed: the audit only gives stick / throttle / surface commands.
Protections (stall protection, overspeed protection; STAGE 4.7 also stall prevention + Q-ASSIST) are OFF unless a test
says otherwise. The stick range is set by the tests (max_bank), so protections OFF does not change it.

Usage (normal terminal):
    python3 scripts/plane_audit.py            # fly everything (4 Isaac Sim processes) + report
    python3 scripts/plane_audit.py --report   # only rebuild the report from the saved data
Internal:  <ISAAC_SIM>/bin/python3 plane_audit.py --part A|B|C|D [DRONE_PY]

Output: logs/plane_audit/report.md, test1_trim.png ... test9_surfaces.png,
        data/frames_X.csv (every physics frame), data/facts_X.json
"""
import csv
import json
import math
import os
import subprocess
import sys
import time

import paths   # project paths from project.cfg

HOME = os.path.expanduser("~")
OUT = os.environ.get("AUDIT_OUT") or paths.log("plane_audit")
DATA = os.path.join(OUT, "data")
ISAAC_PY = paths.ISAAC_PY
DRONE_PY = paths.script("drone.py")
SCENE = paths.SCENE
PARTS = {"A": ("t1_trim_and_surfaces",), "B": ("t3_climb_glide", "t4_stall", "t8_energy"),
         "C": ("t5_turns", "t6_doublets"), "D": ("t7_natural_modes",)}
COLS = ("t", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "p", "q", "r", "airspeed", "alpha", "beta",
        "ail_l", "ail_r", "ele", "rud", "ail_l_cmd", "ail_r_cmd", "ele_cmd", "rud_cmd",
        "throttle", "power", "pusher_N", "stall", "cl", "energy_J", "work_J", "bank_cmd", "pitch_cmd")


# =====================================================================================
#  PART 1: flying (runs inside Isaac Sim)
# =====================================================================================
def run_part(part, src):
    import isaacsim
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True}, experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps",
                                                                    "isaacsim.exp.full.kit"))
    os.makedirs(DATA, exist_ok=True)
    log = open(os.path.join(DATA, f"part_{part}.log"), "w")
    tmp = paths.tmp_scene(f"audit_{part}")
    try:
        import builtins, contextlib, io, shutil
        import numpy as np
        import omni.timeline
        import omni.usd

        def up(n):
            for _ in range(n):
                app.update()
        up(30)
        shutil.copy(SCENE, tmp)
        omni.usd.get_context().open_stage(tmp)
        up(120)
        code = open(src).read()
        x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
        assert code.count(x) == 1
        code = code.replace(x, "                self.dpy = None\n")
        code = paths.redirect_flight_log(code, "/tmp/_audit_rec")
        ns = {}
        exec(code, ns)
        up(30)
        import horn_test_hook; horn_test_hook.load(app, builtins._drone_sim)     # HORN=off|on: sensor horn
        T = Tester(app, builtins._drone_sim, ns["_DRONE_SIM_CONFIG"], np, omni.timeline.get_timeline_interface(), log,
                   contextlib, io)
        for name in PARTS[part]:
            log.write(f"== {name}\n"); log.flush()
            t0 = time.time()
            getattr(T, name)()
            log.write(f"   done in {time.time() - t0:.0f} s wall time, sim time now {T.t:.0f} s\n"); log.flush()
        T.save(part)
        T.c.close(); up(5)
        log.write("DONE\n")
    except Exception:
        import traceback
        log.write(traceback.format_exc())
        try:
            T.save(part + "_failed")
        except Exception:
            pass
    finally:
        log.close()
        if os.path.exists(tmp):
            os.remove(tmp)
        app.close()


class Tester:
    """Test pilot. It sits around the PLANE controller: 'pre' changes the stick, 'post' may override throttle or
    surfaces (stick-fixed tests). Every physics frame is recorded."""

    def __init__(self, app, c, CFG, np, tl, log, contextlib, io):
        self.app, self.c, self.CFG, self.np, self.tl, self.log = app, c, CFG, np, tl, log
        self.cl, self.io = contextlib, io
        self.G = CFG["gravity"]
        self.rows, self.segs, self.facts = [], [], {}
        self.t, self.work, self.pw, self.seg = 0.0, 0.0, 0.0, "start"
        self.pre = self.post = None
        self.defaults = {k: CFG["plane_control"][k] for k in ("max_bank", "max_pitch")}

    # ---------------- plumbing
    def say(self, *a):
        self.log.write("   " + " ".join(map(str, a)) + "\n")
        self.log.flush()

    def hook(self):
        """Wrap the (new) controller and force models. Called after every prepare()."""
        np, c = self.np, self.c
        pl = c.controllers["PLANE"]
        self.pl, self.orig = pl, pl.update
        pl.update = self.upd
        for m in c.models:                       # power of all non-gravity forces -> energy check
            f = m.wrench

            def w(vb, om, f=f):
                forces, tq = f(vb, om)
                com = c.params["com"]
                self.pw += sum(float(F @ (vb + np.cross(om, np.asarray(q) - com))) for F, q in forces) + float(tq @ om)
                return forces, tq
            m.wrench = w

    def upd(self, st, pilot, dt):
        np, c = self.np, self.c
        self.work += self.pw * dt
        self.pw = 0.0
        neutral = dict(pilot, raw=(0.0, 0.0), climb=0, yaw=0)
        pilot = self.pre(st, neutral, dt) if self.pre else neutral
        self.orig(st, pilot, dt)
        if self.post:
            self.post(st, dt)
        self.t += dt
        R, v, om, p = st["R"], st["v"], st["om"], st["p"]
        vb = R.T @ v
        V = float(np.linalg.norm(vb))
        cz = float((p + R @ c.params["com"])[2])
        m, J = c.params["m"], np.asarray(c.params["J"])
        E = 0.5 * m * float(v @ v) + m * self.G * cz + 0.5 * float(om @ J @ om)
        ac = getattr(self.pl, "att_cmd", None) or (float("nan"), float("nan"))
        self.rows.append((self.t, *p[:2], cz, *v, math.degrees(math.atan2(R[2, 1], R[2, 2])),
                          math.degrees(math.asin(float(np.clip(R[2, 0], -1, 1)))), math.degrees(math.atan2(R[1, 0], R[0, 0])),
                          *om, V, math.degrees(math.atan2(-vb[2], vb[0])), math.degrees(math.asin(float(np.clip(vb[1] / max(V, 1), -1, 1)))),
                          *np.degrees(c.servos.angle), *np.degrees(c.servos.cmd), c.pusher.throttle, c.pusher.power,
                          c.pusher.thrust, c.aero.stall, c.aero.cl, E, self.work, *ac))
        self.segs.append(self.seg)

    def fly(self, sec, seg, pre=None, post=None, until=None):
        self.seg, self.pre, self.post = seg, pre, post
        end, n = self.t + sec, 0
        while self.t < end - 1e-9:
            self.app.update()
            n += 1
            if n > sec * 200 + 500:
                raise RuntimeError(f"simulation does not advance in {seg}")
            if self.rows and self.rows[-1][3] < 170.0:
                raise RuntimeError(f"too low in {seg}: {self.rows[-1][3]:.0f} m")
            if "CRASH" in self.pl.mode:
                raise RuntimeError(f"crash in {seg}")
            if until and until():
                break
        return self.t

    def launch(self, V):
        """Plane mode at V m/s, 200 m, trimmed by the drone's own trim calculation for V. Protections OFF."""
        np, c, CFG = self.np, self.c, self.CFG
        self.tl.stop()
        for _ in range(10):
            self.app.update()
        CFG["cruise_speed"] = float(V)
        CFG["launch"]["position"] = (-400.0, 5.4, 400.0)     # audit: 400 m, far above the buildings (148 m)
        for k, v in self.defaults.items():
            CFG["plane_control"][k] = v
        with self.cl.redirect_stdout(self.io.StringIO()):
            c.prepare()
        self.hook()
        self.protections(False)
        self.seg, self.pre, self.post = f"launch_{V}", None, None
        n0 = len(self.rows)
        c.launch()
        for _ in range(300):
            self.app.update()
            if len(self.rows) > n0 + 3:
                break
        else:
            raise RuntimeError("launch failed")
        tr = c.trim
        return dict(alpha=math.degrees(tr["alpha"]), elevator=math.degrees(tr["elevator"]), thrust=tr["thrust"],
                    throttle=100 * tr["throttle"], margin=tr["margin"])

    def protections(self, on):
        c, CFG = self.c, self.CFG
        pc = CFG["plane_control"]
        self.pl.max_alpha = math.radians(c.alpha_stall - pc["stall_margin"]) if on else math.radians(90.0)
        CFG["max_airspeed"] = 30.0 if on else 999.0
        if "protections" in CFG:                 # STAGE 4.7 master switch. max_bank_off 0: stick range = max_bank
            CFG["protections"].update(enabled=on, max_bank_off=0.0)

    def last(self, sec):
        np = self.np
        a = np.array(self.rows[-int(sec * 60):])
        return {k: float(np.mean(a[:, i])) for i, k in enumerate(COLS)}

    # ---------------- pilot pieces
    def air(self):
        return self.rows[-1][COLS.index("airspeed")] if self.rows else 0.0

    def autothrottle(self, vt, kp=0.08, ki=0.04):
        """Pusher throttle holds the airspeed vt (number or function of time)."""
        s = {"i": self.c.pusher.throttle}

        def post(st, dt):
            V = float(self.np.linalg.norm(st["R"].T @ st["v"]))
            e = (vt(self.t) if callable(vt) else vt) - V
            s["i"] = float(self.np.clip(s["i"] + ki * e * dt, 0, 1))
            self.c.pusher.throttle = float(self.np.clip(s["i"] + kp * e, 0, 1))
        return post

    def throttle(self, x):
        def post(st, dt):
            self.c.pusher.throttle = x
        return post

    def stick(self, sx, sy, yaw=0):
        """sx, sy may be numbers or functions of time."""
        def pre(st, pilot, dt):
            f = lambda a: a(self.t) if callable(a) else a
            return dict(pilot, raw=(f(sx), f(sy)), yaw=yaw)
        return pre

    def pitch_for_speed(self, vt, kp=0.10, ki=0.03):
        """Stick up/down holds the airspeed (too fast -> nose up), like a pilot flying a climb or a glide."""
        s = {"i": 0.0}

        def pre(st, pilot, dt):
            V = float(self.np.linalg.norm(st["R"].T @ st["v"]))
            e = V - vt
            s["i"] = float(self.np.clip(s["i"] + ki * e * dt, -0.8, 0.8))
            return dict(pilot, raw=(0.0, float(self.np.clip(kp * e + s["i"], -1, 1))))
        return pre

    def fixed(self, surf_deg, thr):
        """Stick fixed: surfaces and throttle held (the controller is bypassed)."""
        def post(st, dt):
            self.c.servos.cmd = self.np.radians(surf_deg)
            self.c.pusher.throttle = thr
        return post

    def wings_level(self, base, thr, lim=0.15):
        """Stick fixed in pitch (elevator, throttle, rudder held); only the ailerons keep the wings level.
        Standard flight-test way to see the phugoid without the spiral mixing in."""
        def post(st, dt):
            R, om = st["R"], st["om"]
            roll = math.atan2(R[2, 1], R[2, 2])
            a = float(self.np.clip(-0.6 * roll - 0.15 * om[0], -lim, lim))
            self.c.servos.cmd = self.np.radians(base) + self.np.array([a, -a, 0.0, 0.0])
            self.c.pusher.throttle = thr
        return post

    def both(self, *posts):
        def post(st, dt):
            for p in posts:
                p(st, dt)
        return post

    def trimmed(self, V, sec=12.0, seg=None):
        """Fly sec seconds with the normal controller (stick centred = altitude hold) + autothrottle."""
        self.pl.reset()
        self.fly(sec, seg or f"trim_{V}", post=self.autothrottle(V))
        a = self.np.array(self.rows[-180:])
        surf = [float(self.np.mean(a[:, COLS.index(k)])) for k in ("ail_l", "ail_r", "ele", "rud")]
        return self.np.array(surf), float(self.np.mean(a[:, COLS.index("throttle")]))

    def save(self, part):
        with open(os.path.join(DATA, f"frames_{part}.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("seg",) + COLS)
            for s, r in zip(self.segs, self.rows):
                w.writerow((s,) + tuple(f"{x:.6g}" for x in r))
        c = self.c
        self.facts.update(mass=c.params["m"], stall_model=c.v_stall, cl_max=c.cl_max, alpha_stall=c.alpha_stall,
                          J=self.np.asarray(c.params["J"]).tolist(), span=self.CFG["wing"]["span"],
                          area=self.CFG["wing"]["area"])
        json.dump(self.facts, open(os.path.join(DATA, f"facts_{part}.json"), "w"), indent=1)

    def model_moment(self, V, alpha_deg, surf_deg):
        """Aero model: torque about the centre of mass (body axes) for this airspeed, angle of attack, surfaces."""
        np, a = self.np, self.c.aero
        al = math.radians(alpha_deg)
        vb = np.array([V * math.cos(al), 0.0, -V * math.sin(al)])
        F, tq, _, _ = a.compute(vb, np.zeros(3), np.radians(surf_deg))
        return tq + np.cross(a.r - a.com, F).sum(0)

    # ================= the tests =================
    def t1_trim_and_surfaces(self):
        """Test 1 (trim at 16..30 m/s, flown and calculated) + test 9 (surface pulses at each speed)."""
        np = self.np
        self.facts["trim"], self.facts["surf_model"], self.facts["surf_flight"] = {}, {}, {}
        for V in (16, 18, 22, 26, 30):
            model = self.launch(V)
            self.pl.reset()
            self.fly(30, f"trim_{V}", post=self.autothrottle(V))
            flown = self.last(10)
            flown["thrust_N"] = flown["pusher_N"]
            self.facts["trim"][V] = dict(model=model, flown=flown)
            self.say(f"V {V}: model alpha {model['alpha']:.1f} ele {model['elevator']:.1f} thr {model['throttle']:.0f} | "
                     f"flown alpha {flown['alpha']:.1f} ele {flown['ele']:.1f} thr {100 * flown['throttle']:.0f} V {flown['airspeed']:.1f}")
            # ---- test 9: +5 deg step on each surface, stick fixed, 0.6 s, then the controller takes over again
            base = np.array([flown[k] for k in ("ail_l", "ail_r", "ele", "rud")])
            thr = flown["throttle"]
            mm = {}
            for name, d in (("aileron", (5, -5, 0, 0)), ("elevator", (0, 0, 5, 0)), ("rudder", (0, 0, 0, 5))):
                m0 = self.model_moment(V, flown["alpha"], base)
                m1 = self.model_moment(V, flown["alpha"], base + np.array(d))
                mm[name] = (m1 - m0).tolist()
                self.fly(1.0, f"hold_{name}_{V}", post=self.fixed(base, thr))
                self.fly(0.6, f"pulse_{name}_{V}", post=self.fixed(base + np.array(d), thr))
                self.pl.reset()
                self.fly(7, f"recover_{name}_{V}", post=self.autothrottle(V))
            self.facts["surf_model"][V] = mm
        # dense model curve for the V^2 check
        self.facts["surf_curve"] = {}
        for V in np.arange(10.0, 34.1, 2.0):
            mm = {}
            for name, d in (("aileron", (5, -5, 0, 0)), ("elevator", (0, 0, 5, 0)), ("rudder", (0, 0, 0, 5))):
                mm[name] = (self.model_moment(V, 3.0, np.array(d)) - self.model_moment(V, 3.0, np.zeros(4))).tolist()
            self.facts["surf_curve"][float(V)] = mm
        # level-flight polar from the drone's own trim (for test 2)
        pol = []
        for V in np.arange(15.0, 34.01, 0.5):
            self.CFG["cruise_speed"] = float(V)
            try:
                with self.cl.redirect_stdout(self.io.StringIO()):
                    self.c.prepare()
                tr = self.c.trim
                pol.append((float(V), tr["thrust"], math.degrees(tr["alpha"]), self.c.pusher.thrust_at(1.0, float(V))))
            except Exception:
                pass
        self.facts["polar"] = pol
        self.tl.stop()

    def t3_climb_glide(self):
        f = self.facts
        f["climb_model"] = self.launch(18)
        f["full_thrust_18"] = self.c.pusher.thrust_at(1.0, 18.0)
        self.trimmed(18, 10, "climb_trim")
        self.CFG["plane_control"]["max_pitch"] = 35.0
        self.fly(35, "climb_full", pre=self.pitch_for_speed(18), post=self.throttle(1.0))
        self.launch(18)
        self.trimmed(18, 10, "glide_trim")
        self.CFG["plane_control"]["max_pitch"] = 35.0
        self.fly(60, "glide", pre=self.pitch_for_speed(18), post=self.throttle(0.0))
        self.say("climb/glide done")

    def t4_stall(self):
        np, f = self.np, self.facts
        for prot in (False, True):
            tag = "prot" if prot else "noprot"
            self.launch(18)
            surf, _ = self.trimmed(18, 8, f"stall_{tag}_trim")
            self.facts["stall_trim_surf"] = surf.tolist()
            self.protections(prot)
            t0 = self.t
            decel = self.autothrottle(lambda t: max(8.0, 18.0 - (t - t0)))
            stalled = lambda: self.c.aero.stall > 0.3
            self.pl.reset()
            self.fly(25, f"stall_{tag}_slow", post=decel, until=None if prot else stalled)
            if prot:
                continue
            f["stall_frame_t"] = self.t
            self.fly(1.0, "stall_noprot_hold", post=decel)                 # 1 s pilot reaction: still pulling
            # standard recovery BY HAND (autopilot off): elevator forward, ailerons and rudder neutral, full power,
            # until the wing flies again (angle of attack < 7 deg and 17 m/s); then the autopilot levels off
            base = np.array(self.facts["stall_trim_surf"])
            col = lambda k: self.rows[-1][COLS.index(k)]
            # 1) unload: stick forward, ailerons neutral, full power, until the wing flies again
            self.fly(4, "stall_noprot_recover", post=self.fixed(base + np.array([0, 0, 5.0, 0]), 1.0),
                     until=lambda: col("alpha") < 7.0 and self.air() > 16.0)
            # 2) wings level with the ailerons, elevator at trim
            self.fly(6, "stall_noprot_recover", post=self.wings_level(base, 0.6, 0.35), until=lambda: abs(col("roll")) < 10.0)
            # 3) gentle pull out of the dive, wings kept level
            self.fly(10, "stall_noprot_recover", post=self.wings_level(base + np.array([0, 0, -3.0, 0]), 0.4, 0.35),
                     until=lambda: col("vz") > 0.0)
            self.protections(True)                                       # autopilot back, protection ON
            self.pl.reset()
            self.fly(15, "stall_noprot_after", post=self.autothrottle(18))
        self.say("stall done")

    def t8_energy(self):
        self.launch(26)
        self.trimmed(26, 8, "zoom_trim")
        self.CFG["plane_control"]["max_pitch"] = 30.0
        self.fly(20, "zoom_up", pre=self.stick(0, 0.6), post=self.throttle(0.0), until=lambda: self.air() < 16.0)
        self.fly(15, "zoom_down", pre=self.stick(0, -0.25), post=self.throttle(0.0), until=lambda: self.air() > 21.0)
        self.say("energy done")

    def t5_turns(self):
        f = self.facts
        for b, V in ((15, 18), (30, 18), (45, 22)):     # 45 deg at 18 m/s is AT the stall (44 deg): fly it at 22 m/s
            self.launch(V)
            self.CFG["plane_control"]["max_bank"] = 70.0
            self.trimmed(V, 6, f"turn{b}_trim")
            self.fly(30, f"turn{b}_hold", pre=self.stick(b / 70.0, 0), post=self.autothrottle(V))
            self.fly(8, f"turn{b}_out", post=self.autothrottle(V))
        self.launch(18)
        self.CFG["plane_control"]["max_bank"] = 70.0
        self.trimmed(18, 6, "turnstall_trim")
        self.fly(12, "turnstall_settle", pre=self.stick(30 / 70.0, 0), post=self.autothrottle(18))
        t0 = self.t
        ramp = self.stick(lambda t: min(70.0, 30.0 + 0.5 * (t - t0)) / 70.0, 0)
        self.fly(70, "turnstall_ramp", pre=ramp, post=self.autothrottle(18), until=lambda: self.c.aero.stall > 0.3)
        f["turnstall_t"] = self.t
        self.fly(1.0, "turnstall_hold", pre=ramp, post=self.autothrottle(18))
        self.CFG["plane_control"]["max_pitch"] = 30.0
        self.fly(8, "turnstall_recover", pre=self.stick(0, -0.3), post=self.throttle(1.0))
        self.say("turns done")

    def t6_doublets(self):
        self.launch(18)
        at = self.autothrottle(18)
        self.trimmed(18, 8, "dbl_trim")
        self.fly(3, "roll_step", pre=self.stick(20 / 35, 0), post=at)
        self.fly(3, "roll_reverse", pre=self.stick(-20 / 35, 0), post=at)
        self.fly(10, "roll_release", post=at)
        self.fly(3, "pitch_step", pre=self.stick(0, 0.5), post=at)
        self.fly(3, "pitch_reverse", pre=self.stick(0, -0.5), post=at)
        self.fly(12, "pitch_release", post=at)
        self.fly(1.5, "yaw_step", pre=self.stick(0, 0, yaw=1), post=at)
        self.fly(10, "yaw_release", post=at)
        self.say("doublets done")

    def t7_natural_modes(self):
        np = self.np
        self.launch(18)
        base, thr = self.trimmed(18, 15, "nm_trim1")
        self.facts["nm_base"] = dict(surf=base.tolist(), thr=thr)
        self.fly(0.15, "sp_pulse", post=self.fixed(base + np.array([0, 0, -4.0, 0]), thr))
        self.fly(6, "sp_free", post=self.fixed(base, thr))
        base, thr = self.trimmed(18, 12, "nm_trim2")
        self.fly(1.0, "ph_pulse", post=self.wings_level(base + np.array([0, 0, -1.5, 0]), thr))
        self.fly(90, "ph_free", post=self.wings_level(base, thr))
        self.launch(18)
        base, thr = self.trimmed(18, 15, "nm_trim3")
        self.fly(0.4, "dr_pulse_a", post=self.fixed(base + np.array([0, 0, 0, 10.0]), thr))
        self.fly(0.4, "dr_pulse_b", post=self.fixed(base + np.array([0, 0, 0, -10.0]), thr))
        self.fly(15, "dr_free", post=self.fixed(base, thr))
        base, thr = self.trimmed(18, 12, "nm_trim4")
        self.fly(3, "spiral_in", post=self.fixed(base + np.array([4.0, -4.0, 0, 0]), thr),
                 until=lambda: self.rows[-1][COLS.index("roll")] > 10.0)
        self.fly(40, "spiral_free", post=self.fixed(base, thr), until=lambda: abs(self.rows[-1][COLS.index("roll")]) > 45.0)
        self.say("natural modes done")


# =====================================================================================
#  PART 2: report (normal python, no Isaac Sim)
# =====================================================================================
def report():
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    G, RHO = 9.81, 1.225
    frames, facts = {}, {}
    for p in PARTS:
        fp = os.path.join(DATA, f"frames_{p}.csv")
        if not os.path.exists(fp):
            print("missing", fp)
            continue
        with open(fp, newline="") as f:
            rows = list(csv.reader(f))
        segs = np.array([r[0] for r in rows[1:]])
        num = np.array([[float(x) for x in r[1:]] for r in rows[1:]])
        frames[p] = (segs, {k: num[:, i] for i, k in enumerate(rows[0][1:])})
        facts.update(json.load(open(os.path.join(DATA, f"facts_{p}.json"))))
    m = facts["mass"]
    W = m * G
    S, b = facts["area"], facts["span"]
    vs_spec = 14.5 * math.sqrt(m / 13.0)

    def seg(part, *names):
        segs, d = frames[part]
        sel = np.isin(segs, names)
        return {k: v[sel] for k, v in d.items()}

    def segs_start(part, prefix):
        segs, d = frames[part]
        sel = np.char.startswith(segs.astype(str), prefix)
        return {k: v[sel] for k, v in d.items()}

    def verdict(x, ok, warn):
        """ok / warn = (lo, hi) ranges."""
        if x is None or not np.isfinite(x):
            return "FAIL"
        if ok[0] <= x <= ok[1]:
            return "PASS"
        if warn and warn[0] <= x <= warn[1]:
            return "WARN"
        return "FAIL"

    def worst(*v):
        return "FAIL" if "FAIL" in v else "WARN" if "WARN" in v else "PASS"

    card = []          # (test, item, measured, expected, verdict, plain sentence)

    def add(test, item, measured, expected, v, plain):
        card.append((test, item, measured, expected, v, plain))

    def save(fig, name):
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, name), dpi=90)
        plt.close(fig)

    def osc(t, x, tmax=None):
        """Fit x = A exp(-s t) cos(w t + ph) + c + d t (least squares over a grid of w, s).
        Returns period (s), damping ratio, fitted curve."""
        sel = np.ones(len(t), bool) if tmax is None else t <= tmax
        t, x = t[sel] - t[sel][0], x[sel]
        step = max(1, len(t) // 600)
        t, x = t[::step], x[::step]
        best = (np.inf, None)
        for w in np.geomspace(2 * math.pi / (t[-1] / 1.2), 2 * math.pi / 0.5, 300):
            for sg in np.linspace(0.0, 1.5 * w, 50):
                e = np.exp(-sg * t)
                B = np.c_[e * np.cos(w * t), e * np.sin(w * t), np.ones(len(t)), t]
                c = np.linalg.solve(B.T @ B + 1e-9 * np.eye(4), B.T @ x)
                r = float(np.sum((B @ c - x) ** 2))
                if r < best[0]:
                    best = (r, (w, sg, B @ c))
        w, sg, fit = best[1]
        return 2 * math.pi / w, sg / math.sqrt(sg * sg + w * w), (t, fit)

    # ------------------------------------------------------------------ TEST 1: trim
    tr = facts["trim"]
    Vs = sorted(float(v) for v in tr)
    get = lambda k, src: np.array([tr[str(int(v))][src][k] for v in Vs])
    fa, fe, ft = get("alpha", "flown"), get("ele", "flown"), 100 * get("throttle", "flown")
    ma, me, mt = get("alpha", "model"), get("elevator", "model"), get("throttle", "model")
    fig, axs = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, f_, m_, t_ in ((axs[0], ft, mt, "throttle (%)"), (axs[1], fe, me, "elevator (deg, + = trailing edge down)"),
                           (axs[2], fa, ma, "angle of attack (deg)")):
        ax.plot(Vs, f_, "o-", label="flown in the simulation (last 10 s)")
        ax.plot(Vs, m_, "s--", label="drone's trim calculation")
        ax.set_title(t_)
        ax.set_xlabel("airspeed (m/s)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    axs[1].axhspan(-3, 3, color="green", alpha=0.1)
    save(fig, "test1_trim.png")
    i18 = Vs.index(18.0)
    mono = bool(np.all(np.diff(fa) < 0))
    add("1 Trim", "elevator at 18 m/s cruise", f"{fe[i18]:+.1f} deg", "about 0 (within +-3)",
        verdict(abs(fe[i18]), (0, 3), (0, 5)), "Near cruise the tail needs almost no elevator, like a well-rigged real plane.")
    add("1 Trim", "elevator range 16-30 m/s", f"{fe.min():+.1f} .. {fe.max():+.1f} deg", "small, within +-6",
        verdict(max(abs(fe)), (0, 6), (0, 10)), "Across the whole speed range the elevator stays small.")
    add("1 Trim", "angle of attack vs speed", " / ".join(f"{a:.1f}" for a in fa) + " deg", "falls as speed rises",
        "PASS" if mono else "FAIL", "Slower flight needs a higher nose angle, as it should.")
    add("1 Trim", "throttle 16 / 18 / 30 m/s", f"{ft[0]:.0f} / {ft[i18]:.0f} / {ft[-1]:.0f} %", "cruise 50-70 %, 30 m/s near 100 %",
        worst(verdict(ft[i18], (50, 70), (40, 80)), verdict(ft[-1], (90, 100.5), (80, 100.5))),
        "Cruise uses about two thirds throttle and top speed needs (almost) full throttle.")
    dm = float(np.max(np.abs(fa - ma)))
    add("1 Trim", "flown vs calculated trim (alpha)", f"max diff {dm:.2f} deg", "< 0.5 deg",
        verdict(dm, (0, 0.5), (0, 1.5)), "The flying simulation agrees with the drone's own balance calculation.")

    # ------------------------------------------------------------------ TEST 2: L/D
    pol = np.array(facts["polar"])
    LD = W / pol[:, 1]
    k = int(np.argmax(LD))
    ld_flown = W / get("pusher_N", "flown")
    fig, ax = plt.subplots(figsize=(8, 4.6))
    ax.plot(pol[:, 0], LD, label="trim calculation (lift / drag = weight / thrust)")
    ax.plot(Vs, ld_flown, "o", label="flown (weight / pusher thrust)")
    ax.axhspan(10, 15, color="green", alpha=0.1, label="typical for this class: 10-15")
    ax.set_xlabel("airspeed (m/s)")
    ax.set_ylabel("lift / drag")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "test2_lift_drag.png")
    add("2 L/D", "max lift/drag", f"{LD[k]:.1f} at {pol[k, 0]:.1f} m/s", "10-15, near 18 m/s",
        worst(verdict(LD[k], (10, 15), (8, 18)), verdict(pol[k, 0], (16, 20.5), (15, 23))),
        "The plane is about as efficient as real small VTOL planes, and most efficient near 18 m/s.")
    add("2 L/D", "lift/drag at 30 m/s", f"{LD[np.argmin(abs(pol[:, 0] - 30))]:.1f}", "much lower than max (5-9)",
        verdict(LD[np.argmin(abs(pol[:, 0] - 30))], (5, 9), (4, 10)), "Flying fast costs a lot more power, as in reality.")

    # ------------------------------------------------------------------ TEST 3: climb + glide
    cl = seg("B", "climb_full")
    t = cl["t"] - cl["t"][0]
    s = t > 10
    climb = float(np.polyfit(t[s], cl["z"][s], 1)[0])
    Vc = float(np.mean(cl["airspeed"][s]))
    D18 = facts["climb_model"]["thrust"]
    climb_th = (facts["full_thrust_18"] - D18) * 18.0 / W
    gl = seg("B", "glide")
    tg = gl["t"] - gl["t"][0]
    s = tg > 15
    sink = -float(np.polyfit(tg[s], gl["z"][s], 1)[0])
    Vh = float(np.mean(np.hypot(gl["vx"][s], gl["vy"][s])))
    glide = Vh / sink
    fig, axs = plt.subplots(1, 2, figsize=(14, 4.6))
    axs[0].plot(t, cl["z"] - cl["z"][0], label=f"climb, full throttle: {climb:.1f} m/s")
    axs[0].plot(tg, gl["z"] - gl["z"][0], label=f"glide, power off: sink {sink:.2f} m/s, glide ratio {glide:.1f}")
    axs[0].set_ylabel("height change (m)")
    axs[1].plot(t, cl["airspeed"], label="climb airspeed")
    axs[1].plot(tg, gl["airspeed"], label="glide airspeed")
    axs[1].plot(t, cl["pitch"], "--", label="climb pitch (deg)")
    axs[1].plot(tg, gl["pitch"], "--", label="glide pitch (deg)")
    for ax in axs:
        ax.set_xlabel("time (s)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    save(fig, "test3_climb_glide.png")
    add("3 Climb", "max climb rate at 18 m/s, full throttle", f"{climb:.1f} m/s (pitch {np.mean(cl['pitch'][t > 10]):.0f} deg)",
        f"2-6 m/s for this class; physics {climb_th:.1f}",
        worst(verdict(climb, (2, 6), (1.5, 8)), verdict(climb / climb_th, (0.85, 1.15), (0.7, 1.3))),
        "Extra thrust lifts the plane at the rate that energy says it should.")
    add("3 Glide", "power-off glide at 18 m/s", f"sink {sink:.2f} m/s, glide ratio {glide:.1f}", f"glide ratio ~ L/D ({W / D18:.1f}), 8-14",
        worst(verdict(glide, (8, 14), (6, 16)), verdict(glide / (W / D18), (0.85, 1.15), (0.7, 1.3))),
        "Without power the plane glides about 12 m forward for every metre it drops; but the stopped pusher adds no drag in the model.")

    # ------------------------------------------------------------------ TEST 4: stall
    sl = seg("B", "stall_noprot_slow")
    hold = seg("B", "stall_noprot_hold")
    rec = seg("B", "stall_noprot_recover", "stall_noprot_after")
    # load factor from the motion (what an accelerometer reads), then the standard 1-g stall speed V / sqrt(n)
    def load_factor(d):
        k = 15
        ker = np.ones(k) / k
        acc = [np.gradient(np.convolve(d[c], ker, "same"), d["t"]) for c in ("vx", "vy", "vz")]
        f = np.c_[acc[0], acc[1], acc[2] + G]
        ph_, th, ps = np.radians(d["roll"]), np.radians(d["pitch"]), np.radians(d["yaw"])
        zb = np.c_[-np.cos(ph_) * np.sin(th), -np.sin(ph_), np.cos(ph_) * np.cos(th)]
        zw = np.c_[np.cos(ps) * zb[:, 0] - np.sin(ps) * zb[:, 1], np.sin(ps) * zb[:, 0] + np.cos(ps) * zb[:, 1], zb[:, 2]]
        return np.einsum("ij,ij->i", f, zw) / G
    both_ = {k_: np.concatenate([sl[k_], hold[k_]]) for k_ in sl}
    nz = load_factor(both_)
    ipk = int(np.argmax(both_["cl"]))
    v_pk, n_pk = float(both_["airspeed"][ipk]), float(nz[ipk])
    vstall = v_pk / math.sqrt(max(n_pk, 0.3))
    a = {k: np.concatenate([sl[k], hold[k], rec[k]]) for k in sl}
    ts = a["t"] - sl["t"][-1]
    z_st = float(sl["z"][-1])
    zmin = float(np.min(rec["z"])) if len(rec["z"]) else z_st
    lost = z_st - zmin
    decel_rate = -float(np.polyfit(sl["t"][-300:], sl["airspeed"][-300:], 1)[0])
    pitch_drop = float(np.min(hold["pitch"]) - sl["pitch"][-1]) if len(hold["pitch"]) else float("nan")
    roll_dev = float(np.max(np.abs(np.concatenate([hold["roll"], rec["roll"][:120]]))))
    clmax_seen = float(np.max(a["cl"]))
    pr = seg("B", "stall_prot_slow")
    fig, axs = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    tp = pr["t"] - pr["t"][0] - (sl["t"][-1] - sl["t"][0])
    for ax, k_, lab in zip(axs, ("airspeed", "alpha", "z", "pitch"), ("airspeed (m/s)", "angle of attack (deg)",
                                                                      "height (m)", "pitch / roll (deg)")):
        ax.plot(ts, a[k_], label="protection OFF")
        ax.plot(tp, pr[k_], alpha=0.7, label="protection ON")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
        ax.axvline(0, color="r", lw=0.8)
    axs[3].plot(ts, a["roll"], label="roll, protection OFF")
    axs[0].axhline(vs_spec, color="k", ls="--", label=f"VT240 stall {vs_spec:.1f} m/s")
    axs[1].axhline(facts["alpha_stall"], color="k", ls="--", label="wing stall angle")
    axs[0].legend(fontsize=8)
    axs[1].legend(fontsize=8)
    axs[3].legend(fontsize=8)
    axs[3].set_xlabel("time from the stall warning (s): slow-down at about 1 m/s per second, height held by the autopilot")
    save(fig, "test4_stall.png")
    add("4 Stall", "stall speed (slowing 1 m/s/s, wings level)",
        f"1-g stall {vstall:.1f} m/s (max lift at {v_pk:.1f} m/s, load {n_pk:.2f} g, wing CL {clmax_seen:.2f})",
        f"~{vs_spec:.1f} m/s", verdict(vstall, (vs_spec - 0.8, vs_spec + 0.8), (vs_spec - 1.5, vs_spec + 1.5)),
        "The wing stops lifting at the speed the real VT240 does.")
    add("4 Stall", "what the nose does at the stall", f"pitch change {pitch_drop:+.1f} deg in 1 s",
        "nose drops by itself (a few deg)", verdict(-pitch_drop, (2, 30), (0.5, 40)),
        "A real plane drops its nose at the stall; here it " + ("does." if pitch_drop < -2 else "hardly does."))
    add("4 Stall", "wing drop at the stall (autopilot still holding wings level)", f"{roll_dev:.0f} deg",
        "< 20 deg for a docile trainer-like wing; > 60 deg = violent", verdict(roll_dev, (0, 20), (0, 60)),
        "One wing stalls first and the plane rolls hard; the autopilot's aileron on that wing makes it worse.")
    add("4 Stall", "height lost in recovery (by hand: stick forward, full power)", f"{lost:.1f} m", "5-30 m",
        verdict(lost, (5, 30), (2, 50)), "Recovering from a stall costs some height, like in a real plane.")
    add("4 Stall", "same slow-down with stall protection ON", f"min speed {np.min(pr['airspeed']):.1f} m/s, "
        f"max stall {np.max(pr['stall']):.2f}, height {np.min(pr['z']) - pr['z'][0]:+.1f} m", "no stall (< 0.3)",
        "PASS" if np.max(pr["stall"]) < 0.3 else "FAIL", "With protection on, the autopilot does not let the wing stall.")

    # ------------------------------------------------------------------ TEST 5: turns
    fig, axs = plt.subplots(1, 3, figsize=(17, 5))
    rows5 = []
    for bk in (15, 30, 45):
        d = seg("C", f"turn{bk}_hold")
        ent = d["t"] - d["t"][0] < 4
        beta_in = float(np.max(np.abs(d["beta"][ent])))
        rud_sat = float(np.mean(np.abs(d["rud"][ent]) > 24) * 4)
        t = d["t"] - d["t"][0]
        s = t > 12
        x, y = d["x"][s], d["y"][s]
        A = np.c_[2 * x, 2 * y, np.ones(len(x))]
        cx, cy, c0 = np.linalg.lstsq(A, x * x + y * y, rcond=None)[0]
        r = math.sqrt(c0 + cx * cx + cy * cy)
        hd = np.unwrap(np.arctan2(d["vy"][s], d["vx"][s]))
        rate = abs(math.degrees(np.polyfit(t[s], hd, 1)[0]))
        phi, V = float(np.mean(np.abs(d["roll"][s]))), float(np.mean(d["airspeed"][s]))
        r_th = V * V / (G * math.tan(math.radians(phi)))
        rate_th = math.degrees(G * math.tan(math.radians(phi)) / V)
        dz = float(np.max(np.abs(d["z"] - d["z"][0])))
        rows5.append((bk, phi, V, r, r_th, rate, rate_th, dz, float(np.mean(d["throttle"][s])) * 100))
        axs[0].plot(d["x"] - d["x"][0], d["y"] - d["y"][0], label=f"{bk} deg: r {r:.0f} m (theory {r_th:.0f})")
        axs[1].plot(t, d["z"] - d["z"][0], label=f"{bk} deg")
        axs[2].plot(t, d["roll"], label=f"{bk} deg")
        add("5 Turns", f"{bk} deg bank at {V:.0f} m/s: radius / turn rate", f"{r:.0f} m / {rate:.1f} deg/s (bank {phi:.0f}, {V:.1f} m/s)",
            f"theory {r_th:.0f} m / {rate_th:.1f} deg/s",
            worst(verdict(r / r_th, (0.93, 1.07), (0.85, 1.15)), verdict(rate / rate_th, (0.93, 1.07), (0.85, 1.15))),
            "The turn is exactly as tight as the textbook formula says for that bank and speed.")
        add("5 Turns", f"{bk} deg bank: height kept", f"worst {dz:.1f} m, throttle {rows5[-1][-1]:.0f} %", "< 5 m",
            verdict(dz, (0, 5), (0, 10)), "The autopilot holds height in the turn by pulling a bit more and adding power.")
        add("5 Turns", f"{bk} deg bank: sideslip while rolling in", f"max {beta_in:.1f} deg, rudder at full stop {rud_sat:.1f} s",
            "< 3 deg (coordinated), rudder not slamming", worst(verdict(beta_in, (0, 3), (0, 5)), verdict(rud_sat, (0, 0.05), (0, 0.3))),
            "When it rolls into a turn the nose should follow smoothly; a big sideways skid means poor coordination.")
    axs[0].set_aspect("equal")
    axs[0].set_title("ground track (m)")
    axs[1].set_title("height change (m)")
    axs[2].set_title("bank (deg)")
    for ax in axs:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    save(fig, "test5_turns.png")
    ts_ = seg("C", "turnstall_ramp")
    on = np.where(ts_["stall"] > 0.05)[0]
    k_on = int(on[0]) if len(on) else len(ts_["t"]) - 1
    phi_st, V_st = float(abs(ts_["roll"][k_on])), float(ts_["airspeed"][k_on])
    exp_phi = math.degrees(math.acos(min(1.0, (facts["stall_model"] / V_st) ** 2)))
    exp_spec = math.degrees(math.acos(min(1.0, (vs_spec / 18.0) ** 2)))
    fig, ax = plt.subplots(figsize=(10, 4.5))
    d = seg("C", "turnstall_settle", "turnstall_ramp", "turnstall_hold", "turnstall_recover")
    tt = d["t"] - ts_["t"][k_on]
    ax.plot(tt, np.abs(d["roll"]), label="bank (deg)")
    ax.plot(tt, d["airspeed"], label="airspeed (m/s)")
    ax.plot(tt, 10 * d["stall"], label="stalled part of the wing x10")
    ax.plot(tt, d["z"] - d["z"][0], label="height change (m)")
    ax.axhline(exp_spec, color="k", ls="--", lw=0.8, label=f"expected stall bank at 18 m/s: {exp_spec:.0f} deg")
    ax.axvline(0, color="r", lw=0.8)
    ax.set_xlabel("time from the first wing stall (s); bank tightens 0.5 deg/s from 30 deg at 18 m/s")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "test5_turn_stall.png")
    add("5 Turns", "stall in a tightening turn (first wing stall)", f"at {phi_st:.0f} deg bank, {V_st:.1f} m/s",
        f"{exp_phi:.0f} deg at that speed ({exp_spec:.0f} deg at 18 m/s)",
        verdict(abs(phi_st - exp_phi), (0, 4), (0, 8)),
        "In a steep turn the wing must lift more, so it stalls at a higher speed, at the bank angle theory predicts.")

    # ------------------------------------------------------------------ TEST 6: doublets (controller, what the pilot feels)
    def step_metrics(d, key, target, t0, tend):
        t = d["t"] - t0
        x = d[key]
        x0 = x[0]
        span_ = target - x0
        y = (x - x0) / span_
        sel = (t >= 0) & (t <= tend)
        t10 = t[sel][np.argmax(y[sel] > 0.1)] if np.any(y[sel] > 0.1) else float("nan")
        t90 = t[sel][np.argmax(y[sel] > 0.9)] if np.any(y[sel] > 0.9) else float("nan")
        over = 100 * (np.max(y[sel]) - 1.0)
        return t90 - t10, over

    def settle(t, x, tol):
        bad = np.where(np.abs(x) > tol)[0]
        return float(t[bad[-1]] - t[0]) if len(bad) else 0.0

    fig, axs = plt.subplots(3, 1, figsize=(12, 11))
    rs = seg("C", "roll_step")
    rr = seg("C", "roll_step", "roll_reverse", "roll_release")
    rise, over = step_metrics(rs, "roll", 20.0, rs["t"][0], 3.0)
    rl = seg("C", "roll_release")
    st_roll = settle(rl["t"], rl["roll"], 2.0)
    t = rr["t"] - rr["t"][0]
    axs[0].plot(t, rr["roll"], label="bank (deg)")
    axs[0].plot(t, rr["bank_cmd"], "--", label="autopilot target")
    axs[0].plot(t, rr["p"] * 57.3 / 5, ":", label="roll rate / 5 (deg/s)")
    axs[0].set_title(f"ROLL: stick to 20 deg bank, reverse, release. Rise {rise:.2f} s, overshoot {over:.0f} %, settles in {st_roll:.1f} s")
    ps = seg("C", "pitch_step")
    pp = seg("C", "pitch_step", "pitch_reverse", "pitch_release")
    tgt = float(ps["pitch_cmd"][-1])
    prise, pover = step_metrics(ps, "pitch", tgt, ps["t"][0], 3.0)
    pl_ = seg("C", "pitch_release")
    st_pitch = settle(pl_["t"], pl_["pitch"] - np.mean(pl_["pitch"][-120:]), 1.0)
    t = pp["t"] - pp["t"][0]
    axs[1].plot(t, pp["pitch"], label="pitch (deg)")
    axs[1].plot(t, pp["pitch_cmd"], "--", label="autopilot target")
    axs[1].plot(t, pp["z"] - pp["z"][0], label="height change (m)")
    axs[1].plot(t, pp["alpha"], ":", label="angle of attack (deg)")
    axs[1].set_title(f"PITCH: stick up, down, release. Rise {prise:.2f} s, overshoot {pover:.0f} %, settles in {st_pitch:.1f} s")
    yy = seg("C", "yaw_step", "yaw_release")
    yr = seg("C", "yaw_release")
    st_yaw = settle(yr["t"], yr["beta"], 1.0)
    _, zeta_y, _ = osc(yr["t"], yr["beta"])
    t = yy["t"] - yy["t"][0]
    axs[2].plot(t, yy["beta"], label="sideslip (deg)")
    axs[2].plot(t, yy["r"] * 57.3, label="yaw rate (deg/s)")
    axs[2].plot(t, yy["rud"], "--", label="rudder (deg)")
    axs[2].plot(t, yy["roll"], ":", label="bank (deg)")
    axs[2].set_title(f"YAW: rudder key 1.5 s, release. Sideslip back under 1 deg in {st_yaw:.1f} s")
    for ax in axs:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
        ax.set_xlabel("time (s)")
    save(fig, "test6_doublets.png")
    add("6 Steps", "roll step 0 -> 20 deg", f"rise {rise:.2f} s, overshoot {over:.0f} %, settles {st_roll:.1f} s",
        "rise 0.4-2 s, overshoot < 15 %, settle < 5 s",
        worst(verdict(rise, (0.4, 2.0), (0.25, 3.0)), verdict(over, (-5, 15), (-10, 30)), verdict(st_roll, (0, 5), (0, 8))),
        "Rolling into a bank is smooth: no instant snap and no wobble.")
    add("6 Steps", "pitch step +6 deg", f"rise {prise:.2f} s, overshoot {pover:.0f} %, settles {st_pitch:.1f} s",
        "rise 0.3-2 s, overshoot < 20 %, settle < 6 s",
        worst(verdict(prise, (0.3, 2.0), (0.2, 3.0)), verdict(pover, (-10, 20), (-15, 35)), verdict(st_pitch, (0, 6), (0, 10))),
        "The nose follows the stick smoothly and returns to level flight when released.")
    add("6 Steps", "yaw (rudder) pulse", f"max sideslip {np.max(np.abs(yy['beta'])):.1f} deg, back < 1 deg in {st_yaw:.1f} s",
        "settles < 5 s, few wobbles", verdict(st_yaw, (0, 5), (0, 10)),
        "After a rudder kick the nose swings back and the side-slip dies out.")

    # ------------------------------------------------------------------ TEST 7: natural modes (stick fixed)
    V0 = 18.0
    T_ph_th = math.pi * math.sqrt(2) * V0 / G
    zeta_ph_th = 1 / (math.sqrt(2) * (W / D18))
    fig, axs = plt.subplots(2, 2, figsize=(16, 9))
    sp = seg("D", "sp_pulse", "sp_free")
    t = sp["t"] - sp["t"][0]
    q = sp["q"] * 57.3
    after = t > 0.15 + 0.05
    peak = np.max(np.abs(q))
    dead = np.where(np.abs(q) > 0.1 * peak)[0]
    t_sp = float(t[dead[-1]] - 0.15) if len(dead) else 0.0
    axs[0, 0].plot(t, q, label="pitch rate (deg/s)")
    axs[0, 0].plot(t, sp["alpha"] - sp["alpha"][0], label="angle of attack change (deg)")
    axs[0, 0].plot(t, sp["ele"] - sp["ele"][0], "--", label="elevator pulse (deg)")
    axs[0, 0].set_xlim(0, 4)
    axs[0, 0].set_title(f"SHORT PERIOD (fast nose bob): dies out to 10 % in {t_sp:.2f} s")
    ph = seg("D", "ph_free")
    t = ph["t"] - ph["t"][0]
    T_ph, z_ph, (tf, ff) = osc(t, ph["airspeed"], 60.0)
    axs[0, 1].plot(t, ph["airspeed"], label="airspeed (m/s)")
    axs[0, 1].plot(tf, ff, "k--", lw=1, label="fitted damped wave")
    axs[0, 1].plot(t, ph["z"] - ph["z"][0] + 18, label="height change + 18 (m)")
    axs[0, 1].set_xlim(0, 70)
    axs[0, 1].set_title(f"PHUGOID (slow speed/height wave): period {T_ph:.1f} s (theory {T_ph_th:.1f}), damping {z_ph:.3f} (theory {zeta_ph_th:.3f})")
    dr = seg("D", "dr_free")
    t = dr["t"] - dr["t"][0]
    T_dr, z_dr, (tf, ff) = osc(t, dr["beta"], 8.0)
    st_dr = settle(t, dr["beta"] - np.mean(dr["beta"][-120:]), 0.5)
    dd = seg("D", "dr_pulse_a", "dr_pulse_b", "dr_free")
    td = dd["t"] - dr["t"][0]
    axs[1, 0].plot(td, dd["beta"], label="sideslip (deg)")
    axs[1, 0].plot(td, dd["r"] * 57.3, label="yaw rate (deg/s)")
    axs[1, 0].plot(td, dd["roll"], ":", label="bank (deg)")
    axs[1, 0].plot(td, dd["rud"] - dd["rud"][0], "--", label="rudder doublet (deg)")
    axs[1, 0].plot(tf, ff, "k--", lw=1, label="fitted damped wave (sideslip)")
    axs[1, 0].set_xlim(-1, 10)
    axs[1, 0].set_title(f"DUTCH ROLL (side-to-side wobble): period {T_dr:.2f} s, damping {z_dr:.2f}, gone in {st_dr:.1f} s")
    spl = seg("D", "spiral_free")
    t = spl["t"] - spl["t"][0]
    # bank doubling (or halving) time: exponential fit of |bank| after the first 5 s (roll-in wobble gone),
    # or the direct time to double if the bank grows fast
    s5 = t > 5.0
    b0 = abs(float(spl["roll"][s5][0]))
    lam = float(np.polyfit(t[s5], np.log(np.maximum(np.abs(spl["roll"][s5]), 0.05)), 1)[0])
    t2 = math.log(2) / abs(lam) if lam != 0 else float("inf")
    grow = np.where(s5 & (np.abs(spl["roll"]) >= 2 * b0))[0]
    if len(grow):
        t2 = min(t2, float(t[grow[0]] - 5.0))
    axs[1, 1].plot(t, spl["roll"], label="bank (deg)")
    axs[1, 1].plot(t, spl["z"] - spl["z"][0], label="height change (m)")
    axs[1, 1].set_title("SPIRAL: stick fixed after a 10 deg bank. " +
                        (f"bank doubles in {t2:.1f} s (spiral dive)" if lam > 0 else f"bank halves in {t2:.0f} s (levels itself)"))
    for ax in axs.flat:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        ax.set_xlabel("time (s)")
    fig.suptitle("Natural motions with the stick FIXED (autopilot off), after a small disturbance, 18 m/s")
    save(fig, "test7_natural_modes.png")
    add("7 Modes", "short period", f"gone in {t_sp:.2f} s", "dies out in ~1-2 s", verdict(t_sp, (0.2, 2.0), (0.1, 3.0)),
        "A quick nose bob after a bump fades away in about a second, like a real plane.")
    add("7 Modes", "phugoid period", f"{T_ph:.1f} s",
        f"8-40 s (simple theory pi*sqrt(2)*V/g = {T_ph_th:.0f} s at 18 m/s; real planes 15-40 s)",
        verdict(T_ph, (8, 40), (6, 60)), "After a bump the plane slowly swaps speed and height in a long, slow wave.")
    add("7 Modes", "phugoid damping", f"damping ratio {z_ph:.2f} (wave about gone after {1 / max(z_ph, 1e-3) / (2 * math.pi / T_ph):.0f} s)",
        f"light: 0.02-0.2 (simple theory {zeta_ph_th:.2f})", verdict(z_ph, (0.02, 0.2), (0.0, 0.35)),
        "In a real plane this slow wave lasts several cycles; " + ("here too." if z_ph <= 0.2 else "here it dies after about one, too fast."))
    add("7 Modes", "dutch roll", f"period {T_dr:.1f} s, damping ratio {z_dr:.2f}, gone in {st_dr:.1f} s",
        "period 1-4 s, damping > 0.08, gone in < 8 s",
        worst(verdict(T_dr, (1, 4), (0.7, 6)), verdict(z_dr, (0.08, 2), (0.02, 2)), verdict(st_dr, (0, 8), (0, 15))),
        "A side-to-side wobble fades away by itself.")
    add("7 Modes", "spiral (stick fixed, from a 10 deg bank)", ("bank doubles in " if lam > 0 else "bank halves in ")
        + f"{t2:.1f} s ({b0:.0f} -> {2 * b0 if lam > 0 else b0 / 2:.0f} deg)",
        "stable, or doubles slower than 12-20 s (MIL-F-8785C)", "PASS" if lam <= 0 or t2 > 20 else "WARN" if t2 > 12 else "FAIL",
        "Left alone in a small bank the plane " + ("slowly tightens the turn, like most real planes." if lam > 0
                                                  else "rolls back level by itself (dihedral effect).") if lam <= 0 or t2 > 12 else
        "Left alone in a small bank the plane quickly rolls steeper and dives (spiral dive): much faster than real planes.")

    # ------------------------------------------------------------------ TEST 8: energy
    z8 = seg("B", "zoom_up", "zoom_down")
    t = z8["t"] - z8["t"][0]
    E = (z8["energy_J"] - z8["energy_J"][0]) / m
    Wk = (z8["work_J"] - z8["work_J"][0]) / m
    err = float(np.max(np.abs(E - Wk)) / max(1e-6, np.max(np.abs(Wk))))
    up_ = seg("B", "zoom_up")
    v1, v2 = float(up_["airspeed"][0]), float(up_["airspeed"][-1])
    gain = float(np.max(up_["z"]) - up_["z"][0])
    ideal = (v1 * v1 - v2 * v2) / (2 * G)
    # expected drag loss: path length x drag/weight from the level-flight polar (1 g; the pull-up adds a bit)
    dd_ = np.interp(up_["airspeed"], pol[:, 0], pol[:, 1]) / W
    loss_est = float(np.sum(dd_ * up_["airspeed"] * np.gradient(up_["t"])))
    gain_est = ideal - loss_est
    gl_e = (gl["energy_J"] - gl["energy_J"][0]) / m
    gl_w = (gl["work_J"] - gl["work_J"][0]) / m
    err_g = float(np.max(np.abs(gl_e - gl_w)) / max(1e-6, np.max(np.abs(gl_w))))
    fig, axs = plt.subplots(1, 2, figsize=(15, 4.8))
    axs[0].plot(t, 0.5 * z8["airspeed"] ** 2 / G, label="speed as height: V^2/2g (m)")
    axs[0].plot(t, z8["z"] - z8["z"][0], label="height gained (m)")
    axs[0].plot(t, E / G, lw=2, label="total energy change / g (m)")
    axs[0].plot(t, Wk / G, "--", lw=2, label="work of drag & all forces / g (m)")
    axs[0].set_title(f"ZOOM CLIMB, power off: {v1:.0f} -> {v2:.0f} m/s gave {gain:.1f} m (no-drag ideal {ideal:.1f} m)")
    axs[1].plot(gl["t"] - gl["t"][0], gl_e / G, lw=2, label="total energy change / g (m)")
    axs[1].plot(gl["t"] - gl["t"][0], gl_w / G, "--", lw=2, label="work of drag / g (m)")
    axs[1].set_title("POWER-OFF GLIDE: energy lost = drag work")
    for ax in axs:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        ax.set_xlabel("time (s)")
    save(fig, "test8_energy.png")
    add("8 Energy", "zoom climb (power off)", f"{gain:.1f} m ({100 * gain / ideal:.0f} % of the no-drag {ideal:.1f} m)",
        f"about {gain_est:.1f} m (drag from the polar over the path; pull-up drag makes it a bit less)",
        verdict(gain / gain_est, (0.8, 1.1), (0.65, 1.2)), "Trading speed for height works, minus the drag loss a real light plane has.")
    add("8 Energy", "energy bookkeeping", f"mismatch {100 * err:.1f} % (zoom), {100 * err_g:.1f} % (glide)",
        "< 5 %: no energy appears or vanishes", worst(verdict(err, (0, 0.05), (0, 0.15)), verdict(err_g, (0, 0.05), (0, 0.15))),
        "All energy lost is explained by the drag forces: the physics engine does not add or hide energy.")

    # ------------------------------------------------------------------ TEST 9: control surfaces
    sm, sc = facts["surf_model"], facts["surf_curve"]
    axis = {"aileron": (0, +1, "roll right"), "elevator": (1, +1, "nose down"), "rudder": (2, -1, "nose right")}
    fig, axs = plt.subplots(1, 2, figsize=(15, 4.8))
    vv = np.array(sorted(float(v) for v in sc))
    expo = {}
    for name, (i, sgn, _) in axis.items():
        mo = np.array([sgn * sc[str(v) if str(v) in sc else repr(v)][name][i] for v in vv])
        expo[name] = float(np.polyfit(np.log(vv), np.log(np.abs(mo)), 1)[0])
        axs[0].loglog(vv, np.abs(mo), "o-", label=f"{name}: grows as V^{expo[name]:.2f}")
    axs[0].loglog(vv, np.abs(mo)[0] * (vv / vv[0]) ** 2, "k:", label="V^2 reference")
    axs[0].set_title("torque from a 5 deg surface step (aero model) vs airspeed")
    axs[0].set_xlabel("airspeed (m/s)")
    axs[0].set_ylabel("torque (N m)")
    sign_ok, accs = True, {}
    for name, (i, sgn, txt) in axis.items():
        acc = []
        for V in Vs:
            d = seg("A", f"pulse_{name}_{int(V)}")
            h = seg("A", f"hold_{name}_{int(V)}")
            w = np.c_[d["p"], d["q"], d["r"]][:, i]
            w0 = float(np.mean(np.c_[h["p"], h["q"], h["r"]][-30:, i]))
            tt = d["t"] - d["t"][0]
            s = tt <= 0.25
            acc.append(sgn * float(np.polyfit(tt[s], w[s] - w0, 2)[1]) if s.sum() > 4 else float("nan"))
            acc[-1] = sgn * float((w[np.argmin(abs(tt - 0.25))] - w0) / 0.25)
        accs[name] = acc
        sign_ok &= all(a > 0 for a in acc)
        axs[1].plot(Vs, np.degrees(acc), "o-", label=f"{name} (+ = {txt})")
    axs[1].set_title("flight: mean angular acceleration in the first 0.25 s of a +5 deg step (deg/s^2)")
    axs[1].set_xlabel("airspeed (m/s)")
    axs[1].axhline(0, color="k", lw=0.6)
    for ax in axs:
        ax.grid(alpha=0.3, which="both")
        ax.legend(fontsize=8)
    save(fig, "test9_surfaces.png")
    add("9 Surfaces", "each surface moves the plane the right way", "aileron+ = roll right, elevator+ = nose down, rudder+ = nose right"
        if sign_ok else "WRONG SIGN somewhere", "all correct at 16-30 m/s", "PASS" if sign_ok else "FAIL",
        "Each control surface turns the plane in the correct direction at every speed.")
    add("9 Surfaces", "surface force vs airspeed", ", ".join(f"{k} V^{v:.2f}" for k, v in expo.items()), "~ V^2 (1.8-2.2)",
        worst(*[verdict(v, (1.8, 2.2), (1.6, 2.4)) for v in expo.values()]),
        "Twice the speed gives four times the control force, like real air.")
    r_acc = {k: v[-1] / v[0] for k, v in accs.items()}
    add("9 Surfaces", "flight response 30 vs 16 m/s", ", ".join(f"{k} x{v:.1f}" for k, v in r_acc.items()),
        f"~ (30/16)^2 = {(30 / 16) ** 2:.1f}, less with servo lag and damping (2-4)",
        worst(*[verdict(v, (2.0, 4.0), (1.5, 5.0)) for v in r_acc.values()]),
        "In flight the same stick movement kicks harder at high speed.")

    # ------------------------------------------------------------------ report.md
    lines = ["# Plane-mode realism audit (CUAV VT240-class, 14.5 kg)", "",
             f"Simulation: Isaac Sim 6.2, drone.py as committed. Protections OFF unless a line says otherwise. "
             f"Calm air, perfect sensors. VT240 stall at 14.5 kg = 14.5 x sqrt(14.5/13) = {vs_spec:.1f} m/s.", "",
             f"**Score: {sum(c[4] == 'PASS' for c in card)} PASS, {sum(c[4] == 'WARN' for c in card)} WARN, "
             f"{sum(c[4] == 'FAIL' for c in card)} FAIL** (out of {len(card)} checks)", "",
             "| test | check | BEFORE (Stage 4.6) | AFTER | expected | verdict before -> after | in plain words |",
             "|---|---|---|---|---|---|---|"]
    bp = os.path.join(DATA, "before_card.json")
    before = json.load(open(bp)) if os.path.exists(bp) else []
    import re
    norm = lambda it: re.sub(r" at \d+ m/s", "", it)
    bkey = {(b_[0], norm(b_[1])): b_ for b_ in before}
    used = set()
    for i_, c in enumerate(card):
        key = (c[0], norm(c[1]))
        b_ = bkey.get(key)
        if b_ is None and i_ < len(before) and before[i_][0] == c[0] and id(before[i_]) not in used:
            b_ = before[i_]
        if b_ is not None:
            used.add(id(b_))
        bm, bv = (b_[2], b_[4]) if b_ else ("(new check)", "-")
        lines.append(f"| {c[0]} | {c[1]} | {bm} | {c[2]} | {c[3]} | {bv} -> **{c[4]}** | {c[5]} |")
    if before:
        nb = {v: sum(b_[4] == v for b_ in before) for v in ("PASS", "WARN", "FAIL")}
        lines.insert(4, f"BEFORE (Stage 4.6): {nb['PASS']} PASS, {nb['WARN']} WARN, {nb['FAIL']} FAIL. "
                        "Pictures of the BEFORE graphs: [before/](before/)")
    lines += ["", "Graphs: " + ", ".join(f"[{n}]({n})" for n in sorted(os.listdir(OUT)) if n.endswith(".png")), ""]
    top = os.path.join(OUT, "top5.md")
    if os.path.exists(top):
        lines += [open(top).read()]
    open(os.path.join(OUT, "report.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines[:len(card) + 8]))
    json.dump(card, open(os.path.join(DATA, "card.json"), "w"), indent=1)


def run_all(src):
    """Runs the parts as separate Isaac Sim processes. AUDIT_PARALLEL = how many at the same time
    (default: all 4 at once, as before; 2 = less GPU memory, about twice as long)."""
    os.makedirs(DATA, exist_ok=True)
    width = max(1, int(os.environ.get("AUDIT_PARALLEL", len(PARTS))))
    todo, procs = list(PARTS), {}
    while todo or procs:
        while todo and len(procs) < width:
            p = todo.pop(0)
            procs[p] = subprocess.Popen([ISAAC_PY, os.path.abspath(__file__), "--part", p, src],
                                        stdout=open(os.path.join(DATA, f"isaac_{p}.out"), "w"), stderr=subprocess.STDOUT)
        for p, pr in list(procs.items()):
            if pr.poll() is not None:
                del procs[p]
                print(f"part {p}: exit {pr.returncode}; " + open(os.path.join(DATA, f"part_{p}.log")).read().strip().splitlines()[-1])
        time.sleep(2)
    report()


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "--part":
        run_part(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else DRONE_PY)
    elif len(sys.argv) > 1 and sys.argv[1] == "--report":
        report()
    else:
        run_all(sys.argv[1] if len(sys.argv) > 1 else DRONE_PY)
