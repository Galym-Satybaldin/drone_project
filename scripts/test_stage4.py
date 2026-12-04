"""Stage 4 step 1 test: flight data logging. Full Isaac Sim UI without a window, on a copy of the scene.
Logs go to a test folder, not to the real logs folder."""
import os, shutil, math, asyncio, builtins, time, csv, glob, subprocess
import paths   # project paths from project.cfg
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
LOG = paths.LOGS + "/"; TMP = paths.tmp_scene("stage4_test")
TDIR = paths.log("_test_stage4") + "/"
res = open(LOG + "stage4_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
bad = []
def ok(name, cond, *info):
    say(("OK   " if cond else "FAIL ") + name, *info)
    if not cond: bad.append(name)
def read(path):
    with open(path, newline="") as f: return list(csv.DictReader(f))
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd, omni.ui as ui
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("omni.kit.ui_test", True)
    def up(n): [app.update() for _ in range(n)]
    up(60)
    import omni.kit.ui_test as T_
    def run(co):
        f = asyncio.ensure_future(co)
        for _ in range(500):
            if f.done(): break
            app.update()
        return f.result()
    shutil.rmtree(TDIR, ignore_errors=True)
    shutil.copy(paths.SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read(); ns = {}
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, TDIR[:-1])
    exec(code, ns); up(60); c = builtins._drone_sim
    import horn_test_hook; horn_test_hook.load(app, c)       # HORN=off|on: sensor horn (not set = no horn)
    tl = omni.timeline.get_timeline_interface()
    def sec(t): up(int(t * 60))
    def click(txt):
        b = T_.find_all(f"Drone Control//Frame/**/Button[*].text=='{txt}'"); ok("button found: " + txt, len(b) == 1); run(b[0].click()); up(5)
    files = lambda: sorted(glob.glob(TDIR + "flight_*.csv"))

    say("== before Play")
    ok("REC label exists and is grey", c.rec_label is not None and c.rec_label.text.startswith("REC: starts with Play"), repr(c.rec_label.text))
    ok("no log file yet", not files())

    say("== Play in HOVER for 5 s")
    tl.play(); sec(5)
    f = files()
    ok("one log file was made", len(f) == 1, f)
    ok("REC label shows recording", c.rec.on and "REC" in c.rec_label.text and c.rec_label.text.startswith("[REC]"), repr(c.rec_label.text))
    tl.stop(); up(20)
    ok("Stop closes the file", not c.rec.on)
    rows = read(f[0]); t = np.array([float(r["time_s"]) for r in rows])
    say(f"  {len(rows)} rows, time {t[0]:.2f} .. {t[-1]:.2f} s")
    ok("all columns are there", list(rows[0].keys()) == list(c.rec.COLUMNS))
    dts = np.diff(t)
    ok("20 rows per second", abs(np.median(dts) - 0.05) < 0.002 and abs(len(rows) / max(t[-1], 1e-9) - 20) < 1.0, f"median step {np.median(dts):.4f} s")
    ok("mode is HOVER, transition 0%", all(r["mode"] == "HOVER" and float(r["transition_pct"]) == 0 for r in rows))
    alt = np.array([float(r["altitude_m"]) for r in rows]); thr = np.array([[float(r[f"thrust_{m}_N"]) for m in ("FL", "FR", "RL", "RR")] for r in rows])
    ok("hover values make sense (height ~2 m, motors carry the weight)", abs(alt[-1] - 2) < 0.2 and abs(thr[-1].sum() - c.params["m"] * 9.81) < 3, f"alt {alt[-1]:.2f}, thrust sum {thr[-1].sum():.1f} N, weight {c.params['m'] * 9.81:.1f} N")
    ok("label says where the last log is", os.path.basename(f[0]) in c.rec_label.text, repr(c.rec_label.text))

    say("== TRANSITION: take off, climb, transition to PLANE")
    t0 = time.time(); click("TRANSITION")
    for _ in range(150):
        sec(1)
        if c.flight_mode == "PLANE" and c.rec.t > 3: break
    sec(5); say(f"  flight {c.rec.t:.1f} s sim time in {time.time() - t0:.0f} s real time, mode {c.flight_mode}")
    tl.stop(); up(20)
    f = files(); ok("a second, new file for the second Play", len(f) == 2, f)
    rows = read(f[-1])
    modes = [r["mode"] for r in rows]; tr = np.array([float(r["transition_pct"]) for r in rows])
    phases = sorted(set(r["transition_phase"] for r in rows if r["transition_phase"]))
    say(f"  {len(rows)} rows, modes seen {sorted(set(modes))}, TRANSITION phases {phases}")
    ok("log shows TRANSITION then PLANE", "TRANSITION" in modes and modes[-1] == "PLANE" and modes.index("PLANE") > modes.index("TRANSITION"))
    ok("TRANSITION phases logged", {"CLIMB", "FORWARD"} <= set(phases), phases)
    ok("transition % goes from ~0 to 100", tr[:20].max() < 10 and tr[-1] == 100, f"start max {tr[:20].max():.1f}, end {tr[-1]:.1f}")
    a = [r for r in rows if r["mode"] == "PLANE"][-1]
    ok("plane values make sense", float(a["airspeed_mps"]) > 15 and float(a["pusher_thrust_N"]) > 1 and float(a["pusher_throttle_pct"]) > 5 and float(a["altitude_m"]) > 100, {k: a[k] for k in ("airspeed_mps", "pusher_throttle_pct", "pusher_thrust_N", "altitude_m", "elevator_deg")})
    ok("no broken rows (all have the same number of fields)", all(None not in r and len(r) == len(c.rec.COLUMNS) for r in rows))

    say("== speed: does logging slow the physics step?")
    tl.play(); sec(2)
    st = dict(p=c.last[0], v=c.vel, R=c.last[1], om=np.zeros(3), yaw=0.0, hit=False)
    N = 20000; tel = c.tel; p = c.last[0]
    c.rec.next = 1e9                     # the time check only (what 2 of 3 steps do)
    t1 = time.perf_counter(); [c.rec.add(1 / 60, "TRANSITION", "FORWARD", 50.0, tel, p) for _ in range(N)]; skip = (time.perf_counter() - t1) / N
    c.rec.next = 0.0; c.rec.c = dict(c.rec.c, rate_hz=1e12)   # every call writes a row
    t1 = time.perf_counter(); [c.rec.add(1 / 60, "TRANSITION", "FORWARD", 50.0, tel, p) for _ in range(N)]; write = (time.perf_counter() - t1) / N
    c.rec.c = dict(c.rec.c, rate_hz=20.0)
    step = []
    for _ in range(300):
        t1 = time.perf_counter(); c.step(1 / 60); step.append(time.perf_counter() - t1)
    step = float(np.median(step)); per_step = (2 * skip + write) / 3
    say(f"  physics step (all drone code) {1e3 * step:.3f} ms, logging {1e6 * skip:.1f} us (no row) / {1e6 * write:.1f} us (row) -> {1e6 * per_step:.1f} us per step on average")
    ok("logging costs less than 2% of the drone code and under 0.1 ms per step", per_step < 0.02 * step and per_step < 1e-4)
    tl.stop(); up(20)

    say("== plot_flight.py in a normal terminal (system python3, no Isaac Sim)")
    env = {k: v for k, v in os.environ.items() if not k.startswith(("PYTHON", "LD_", "CARB", "EXP_", "ISAAC", "OMNI"))}
    r = subprocess.run(["/usr/bin/python3", paths.script("plot_flight.py"), f[-1]], capture_output=True, text=True, env=env, timeout=120)
    say("  " + (r.stdout + r.stderr).strip().replace("\n", "\n  "))
    pngs = [f[-1][:-4] + f"_{n}.png" for n in ("altitude", "speed", "attitude", "motors", "mode")]
    ok("5 PNG graphs saved next to the CSV", r.returncode == 0 and all(os.path.getsize(q) > 20000 for q in pngs if os.path.exists(q)) and all(map(os.path.exists, pngs)))

    c.close(); up(5); ok("close() removes everything", c.rec_label is None and not c.rec.on and c.win is None)
    say("\nRESULT:", "all passed" if not bad else f"FAILED: {bad}")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
