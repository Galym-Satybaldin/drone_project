"""Stage 4.7 test: protections OFF vs ON (bank limit + stall prevention, TECS throttle, Q-ASSIST).
Two scripted flights, each flown twice (protections OFF, then ON), starting at cruise 18 m/s, 400 m high:
  1) HARD TURN:    joystick full right for 25 s, then centred.
  2) FORCED STALL: joystick full back (nose up) and the pusher cut to 0 for 25 s, then joystick centred and the
                   pusher back to the autopilot (TECS).
Usage (Isaac Sim python, no window):  <ISAAC_SIM>/bin/python3 scripts/test_protections.py
Writes into logs/protections/: frames.csv (every physics frame), result.txt, hard_turn.png, forced_stall.png
"""
import os, sys, shutil, math, builtins, csv
import paths   # project paths from project.cfg
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("protections") + "/"
TMP = paths.tmp_scene("protections")
os.makedirs(OUT, exist_ok=True)
res = open(OUT + "result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
COLS = ("t", "test", "prot", "segment", "status", "z", "airspeed", "roll", "pitch", "alpha", "bank_cmd", "bank_limit",
        "assist", "throttle", "lift_N", "stall", "v_dem")
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")      # never read the real keyboard
    code = paths.redirect_flight_log(code, "/tmp/_prot_rec")
    ns = {}
    exec(code, ns); up(60); c = builtins._drone_sim
    import horn_test_hook; horn_test_hook.load(app, c)       # HORN=off|on: sensor horn (not set = no horn)
    CFG = ns["_DRONE_SIM_CONFIG"]
    CFG["launch"]["position"] = (-400.0, 5.4, 400.0)          # high above the buildings (148 m): room to fall
    tl = omni.timeline.get_timeline_interface()
    frames = []

    def run(test, prot, plan):
        """plan = [(seconds, segment, joystick (x, y), pusher cut)]. Stops early on a crash or below 30 m."""
        CFG["protections"]["enabled"] = prot
        c.launch()
        for _ in range(400):
            app.update()
            if c.tel is not None and c.flight_mode == "PLANE" and c.last is not None:
                break
        else:
            raise RuntimeError("launch failed")
        cut = {"on": False}
        pu = c.pusher
        orig = pu.update
        def upd(dt):                                       # the 'pilot' closes the throttle (or the motor fails)
            if cut["on"]:
                pu.throttle = 0.0
            orig(dt)
        pu.update = upd
        t0, crashed = len(frames), None
        try:
            for sec, seg, joy, pcut in plan:
                c.set_joy(*joy)
                cut["on"] = pcut
                for _ in range(int(round(sec * 60))):
                    app.update()
                    tl_ = c.tel
                    if tl_ is None:
                        continue
                    pl = c.controllers["PLANE"]
                    frames.append(((len(frames) - t0) / 60.0, test, int(prot), seg, tl_["mode"].replace(",", ";"),
                                   float(c.last[0][2]), tl_["airspeed"], tl_["roll"], tl_["pitch"],
                                   tl_["alpha"] if tl_["alpha"] is not None else float("nan"),
                                   math.degrees(pl.bank), tl_["bank_limit"] if tl_["bank_limit"] is not None else float("nan"),
                                   int(tl_["assist"]), 100 * tl_["throttle"], float(tl_["thrust"].sum()), float(tl_["stall"]),
                                   tl_["v_dem"] if tl_["v_dem"] is not None else float("nan")))
                    if "CRASH" in tl_["mode"] or float(c.last[0][2]) < 30.0:
                        crashed = f"{seg} at {frames[-1][0]:.1f} s"
                        break
                if crashed:
                    break
        finally:
            pu.update = orig
            c.set_joy(0, 0)
            tl.stop(); up(20)
        return frames[t0:], crashed

    def summary(test, prot, fr, crashed):
        a = {k: np.array([f[i] for f in fr], dtype=float) for i, k in enumerate(COLS) if k not in ("test", "segment", "status")}
        z0 = a["z"][0]
        s = (f"  {test:12s} protections {'ON ' if prot else 'OFF'}: "
             f"{'CRASHED (' + crashed + ')' if crashed else 'flew to the end'}; height lost {z0 - np.min(a['z']):5.1f} m, "
             f"end height {a['z'][-1] - z0:+6.1f} m; max bank {np.max(np.abs(a['roll'])):4.0f} deg; "
             f"speed {np.min(a['airspeed']):4.1f}..{np.max(a['airspeed']):4.1f} m/s; max stall {np.max(a['stall']):.2f}; "
             f"Q-ASSIST {np.sum(a['assist']) / 60.0:4.1f} s; end mode {fr[-1][4]}")
        say(s)
        return a

    TURN = [(8, "level", (0, 0), False), (25, "full_right", (1, 0), False), (15, "centred", (0, 0), False)]
    STALL = [(8, "level", (0, 0), False), (25, "pull_power_off", (0, 1), True), (30, "release_power_on", (0, 0), False)]
    results = {}
    for test, plan in (("hard_turn", TURN), ("forced_stall", STALL)):
        say(f"== {test}")
        for prot in (False, True):
            fr, crashed = run(test, prot, plan)
            results[(test, prot)] = (summary(test, prot, fr, crashed), crashed, fr)
    CFG["protections"]["enabled"] = True

    with open(OUT + "frames.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(COLS); w.writerows(frames)

    # ---------------- checks
    bad = []
    def ok(name, cond):
        say(("OK   " if cond else "FAIL ") + name)
        if not cond: bad.append(name)
    t_on, t_off = results[("hard_turn", True)][0], results[("hard_turn", False)][0]
    s_on, s_off = results[("forced_stall", True)][0], results[("forced_stall", False)][0]
    ok("hard turn ON: no crash, no stall (< 0.3)", results[("hard_turn", True)][1] is None and np.max(t_on["stall"]) < 0.3)
    ok("hard turn ON: bank never over 36 deg", np.max(np.abs(t_on["roll"])) < 36.0)
    ok("hard turn ON: height kept within 15 m", np.max(np.abs(t_on["z"] - t_on["z"][0])) < 15.0)
    turn = t_on["t"] > 8 + 10                                       # after the first 10 s of the turn
    ok("hard turn ON: TECS adds throttle in the turn (speed within 2 m/s of 18)",
       # +2 throttle points (was +3 until the sensor horn): a heavier, draggier plane cruises at a higher throttle
       # (71 % instead of 67 %), and there the same extra thrust needs fewer points (thrust grows ~ throttle squared).
       # The real goal is the speed: kept within 2 m/s of 18 (next line).
       np.mean(t_on["throttle"][turn & (t_on["t"] < 33)]) > np.mean(t_on["throttle"][t_on["t"] < 8]) + 2
       and np.min(t_on["airspeed"][t_on["t"] > 10]) > 16.0)
    ok("hard turn OFF: the plane stalls or loses more than 30 m (to compare)",
       np.max(t_off["stall"]) > 0.3 or (t_off["z"][0] - np.min(t_off["z"])) > 30.0 or results[("hard_turn", False)][1])
    ok("forced stall ON: no crash, wing stall stays < 0.3", results[("forced_stall", True)][1] is None and np.max(s_on["stall"]) < 0.3)
    ok("forced stall ON: Q-ASSIST came on", np.sum(s_on["assist"]) > 60)
    ok("forced stall ON: height lost < 20 m", s_on["z"][0] - np.min(s_on["z"]) < 20.0)
    ok("forced stall ON: back to plane flight at the end (Q-ASSIST off, > 17 m/s)",
       s_on["assist"][-1] == 0 and s_on["airspeed"][-1] > 17.0 and results[("forced_stall", True)][2][-1][4] == "PLANE")
    ok("forced stall OFF: the wing stalls (to compare)", np.max(s_off["stall"]) > 0.3)

    # ---------------- graphs
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    for test, title in (("hard_turn", "HARD TURN: joystick full right for 25 s (from t = 8 s), then centred"),
                        ("forced_stall", "FORCED STALL: joystick full back + pusher cut for 25 s (from t = 8 s), then released")):
        fig, axs = plt.subplots(6, 1, figsize=(12, 15), sharex=True)
        for prot, col in ((False, "tab:red"), (True, "tab:green")):
            a, crashed, _ = results[(test, prot)]
            lab = f"protections {'ON' if prot else 'OFF'}" + (" (CRASH)" if crashed else "")
            axs[0].plot(a["t"], a["z"] - a["z"][0], col, label=lab)
            axs[1].plot(a["t"], a["airspeed"], col, label=lab)
            axs[2].plot(a["t"], a["roll"], col, label=f"bank, {lab}")
            if prot:
                axs[2].plot(a["t"], a["bank_limit"], "k--", lw=0.8, label="bank limit (ON)")
                axs[2].plot(a["t"], -a["bank_limit"], "k--", lw=0.8)
            axs[3].plot(a["t"], a["alpha"], col, label=lab)
            axs[4].plot(a["t"], a["lift_N"], col, label=f"lift motors total, {lab}")
            axs[5].plot(a["t"], a["throttle"], col, label=f"pusher throttle, {lab}")
            if prot and np.any(a["assist"] > 0):
                for ax in axs:
                    ax.fill_between(a["t"], 0, 1, where=a["assist"] > 0, color="orange", alpha=0.15,
                                    transform=ax.get_xaxis_transform(), label="Q-ASSIST on" if ax is axs[0] else None)
        axs[1].axhline(c.v_stall, color="k", ls=":", lw=0.8, label=f"1-g stall {c.v_stall:.1f} m/s")
        axs[1].axhline(CFG["protections"]["q_assist"]["speed"], color="orange", ls=":", lw=0.8, label="Q-ASSIST speed")
        axs[3].axhline(c.alpha_stall, color="k", ls=":", lw=0.8, label=f"wing stall angle {c.alpha_stall:.1f} deg")
        for ax, yl in zip(axs, ("height change (m)", "airspeed (m/s)", "bank (deg)", "angle of attack (deg)",
                                "lift motors (N)", "throttle (%)")):
            ax.set_ylabel(yl); ax.grid(alpha=0.3); ax.legend(fontsize=7, loc="best")
        axs[2].set_ylim(-100, 100); axs[3].set_ylim(-10, 30)
        axs[-1].set_xlabel("time (s)")
        fig.suptitle(title)
        fig.tight_layout()
        fig.savefig(OUT + f"{test}.png", dpi=90)
        plt.close(fig)
    say("graphs:", OUT + "hard_turn.png", OUT + "forced_stall.png")
    say("RESULT: all passed" if not bad else f"RESULT: {len(bad)} FAILED")
    c.close(); up(5)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
