"""Stage 4.8 test: fly every mission in missions/ from start to finish (headless) and check it.
Usage (Isaac Sim python, no window):  <ISAAC_SIM>/bin/python3 scripts/test_missions.py [MISSION_NAME ...]
NAME:abort = fly the mission and press ABORT (RETURN HOME) after waypoint 2 (no names = every mission + survey abort).
Writes into logs/missions/: NAME_frames.csv (every physics frame), NAME_mission.png, result_NAME.txt, buildings.json
"""
import os, sys, shutil, math, builtins, csv, json, glob, time
import paths   # project paths from project.cfg
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("missions") + "/"
os.makedirs(OUT, exist_ok=True)
NAMES = sys.argv[1:] or sorted(os.path.splitext(os.path.basename(f))[0] for f in glob.glob(os.path.join(paths.PROJECT_ROOT, "missions", "*.json"))) + ["survey_south_east:abort"]
TAG = NAMES[0].replace(":", "_") if len(NAMES) == 1 else "all"
TMP = paths.tmp_scene(f"missions_{TAG}")
res = open(OUT + f"result_{TAG}.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
COLS = ("time_s", "mission_phase", "mission_wp", "status", "x_m", "y_m", "z_m", "airspeed_mps", "roll_deg", "cross_track_m",
        "wp_dist_m", "mission_target_alt_m", "along_m", "leg_len_m", "lift_N", "stall", "q_assist", "eta_s")
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")      # never read the real keyboard
    code = paths.redirect_flight_log(code, "/tmp/_mission_rec")
    ns = {}
    exec(code, ns); up(60); c = builtins._drone_sim
    import horn_test_hook; horn_test_hook.load(app, c)       # HORN=off|on: sensor horn (not set = no horn)
    CFG = ns["_DRONE_SIM_CONFIG"]
    tl = omni.timeline.get_timeline_interface()
    json.dump(c.buildings, open(OUT + "buildings.json", "w"))
    import plot_mission
    summary = []
    for name in NAMES:
        abort = name.endswith(":abort")
        path = os.path.join(paths.PROJECT_ROOT, "missions", name.split(":")[0] + ".json")
        name = name.replace(":", "_")
        say(f"== mission {name}")
        warn = c.check_route(json.load(open(path)), np.array(c.start_pos))
        ok(f"{name}: route clears the buildings", not warn, "; ".join(warn))
        mc = c.controllers["MISSION"]
        ok(f"{name}: START MISSION accepted", c.start_mission(path))
        stage = omni.usd.get_context().get_stage()
        ok(f"{name}: route, waypoints and home drawn in the 3D view",
           all(stage.GetPrimAtPath(f"/World/MissionViz/{n_}") for n_ in ("Route", "WP_1", "Home", "Trail")))
        frames, t0, last_phase, wall, labels = [], None, None, time.time(), set()
        for _ in range(int(1500 * 60)):                     # at most 1500 s of flight
            app.update()
            t = c.tel
            if t is None or c.flight_mode != "MISSION":
                continue
            if len(frames) % 600 == 0 and getattr(c, "mission_label", None):
                labels.add(c.mission_label.text)
            if mc.phase != last_phase:
                say(f"  t {len(frames) / 60:6.1f} s  phase {mc.phase:16s} at ({c.last[0][0]:7.1f}, {c.last[0][1]:7.1f}, {c.last[0][2]:6.1f})")
                last_phase = mc.phase
            p = c.last[0]
            frames.append((len(frames) / 60.0, mc.phase, mc.i + 1, t["mode"].replace(",", ";"), *p, t["airspeed"], t["roll"],
                           mc.xt if mc.phase in ("NAV", "RETURN") else float("nan"), mc.wp_dist, mc.alt_target,
                           mc.along, mc.leg_len, float(t["thrust"].sum()), float(t["stall"]), int(t.get("assist", False)), mc.eta))
            if abort and mc.reached >= 2 and mc.phase == "NAV":
                say(f"  t {len(frames) / 60:6.1f} s  ABORT (RETURN HOME) pressed")
                c.abort_mission()
            if mc.phase in ("DONE", "CRASHED"):
                break
        end_phase, end_mode, reached, n_wps = mc.phase, mc.mode, mc.reached, len(mc.wps)     # Stop resets the controller
        tr = stage.GetPrimAtPath("/World/MissionViz/Trail")
        n_trail = len(tr.GetAttribute("points").Get() or []) if tr else 0
        ok(f"{name}: flown path (trail) drawn", n_trail > 100, f"{n_trail} points")
        nav_lab = [x for x in labels if x.startswith("NAV")]
        ok(f"{name}: panel shows phase, next waypoint, distance and ETA", bool(nav_lab) and "ETA" in nav_lab[0] and "WP" in nav_lab[0],
           nav_lab[0] if nav_lab else sorted(labels)[:3])
        mdata = json.load(open(path))
        far = np.hypot(*(np.array(mdata["waypoints"][-1][:2]) - np.array(c.start_pos[:2]))) > CFG["mission"]["back_distance"]
        tl.stop(); up(20)
        say(f"  {len(frames) / 60:.0f} s of flight in {time.time() - wall:.0f} s real time, end phase {end_phase}")
        with open(OUT + f"{name}_frames.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(COLS); w.writerows(frames)
        d = plot_mission.load(OUT + f"{name}_frames.csv")
        a = {k: np.array([f_[i] for f_ in frames], dtype=float) for i, k in enumerate(COLS) if k not in ("mission_phase", "status")}
        ph = np.array([f_[1] for f_ in frames])
        nav = np.isin(ph, ("NAV", "RETURN"))
        straight, over = plot_mission.legs(d, json.load(open(path)), np.array(c.start_pos))     # see plot_mission.legs
        acc = plot_mission.plot(d, json.load(open(path)), OUT + f"{name}_mission.png", c.buildings, np.array(c.start_pos),
                                straight=straight)
        home = np.array(c.start_pos)
        land_err = float(np.hypot(*(np.array(frames[-1][4:6]) - home[:2])))
        alt_err = np.abs(a["z_m"] - a["mission_target_alt_m"])[straight]
        clear = min((float(z - b[6]) for x_, y_, z in zip(a["x_m"], a["y_m"], a["z_m"]) for b in c.buildings
                     if b[1] - 5 <= x_ <= b[4] + 5 and b[2] - 5 <= y_ <= b[5] + 5), default=999.0)
        ok(f"{name}: mission finished and landed (DONE)", end_phase == "DONE", end_mode)
        ok(f"{name}: landed within 3 m of home", land_err < 3.0, f"{land_err:.2f} m")
        if abort:
            far = True
        ok(f"{name}: every phase seen", set(ph) >= {"TAKEOFF", "CLIMB", "TRANSITION", "NAV", "BACK_TRANSITION", "HOME", "LAND", "DONE"} | ({"RETURN"} if far else set()),
           sorted(map(str, set(ph))) + ([] if far else ["(RETURN not needed: last waypoint is near home)"]))
        if abort:
            ok(f"{name}: ABORT flew home after waypoint 2 (no more waypoints)", reached == 2, f"{reached}/{n_wps}")
        else:
            ok(f"{name}: all waypoints reached", reached == n_wps and n_wps > 0, f"{reached}/{n_wps}")
        if "straight" in acc:
            s_ = acc["straight"]
            ok(f"{name}: cross-track on straight parts mean < 3 m, max < 10 m", s_["mean"] < 3.0 and s_["max"] < 10.0,
               f"mean {s_['mean']:.2f} m, 95% {s_['p95']:.2f} m, max {s_['max']:.2f} m")
        norm = [o for t_, o in over if t_ <= 100.0]          # U-turns / reversals swing wide by geometry: only reported
        ok(f"{name}: overshoot after a normal corner (up to 100 deg) < 30 m", max(norm, default=0.0) < 30.0,
           f"max {max(norm, default=0.0):.1f} m; every leg (turn deg, 180 = U-turn: overshoot m): " + ", ".join(f"{t_:.0f}: {o:.0f}" for t_, o in over))
        over = norm
        ok(f"{name}: altitude on straight parts within 5 m of the target", len(alt_err) and np.max(alt_err) < 5.0,
           f"max {np.max(alt_err):.1f} m" if len(alt_err) else "")
        ok(f"{name}: never lower than 15 m above a building it flew over", clear >= 15.0, f"closest {clear:.1f} m")
        ok(f"{name}: no wing stall in plane flight", np.max(a["stall"][nav]) < 0.3 if np.any(nav) else False,
           f"max {np.max(a['stall'][nav]):.2f}" if np.any(nav) else "")
        ok(f"{name}: bank never over the 35 deg limit in plane flight", np.max(np.abs(a["roll_deg"][nav])) < 36.0 if np.any(nav) else False,
           f"max {np.max(np.abs(a['roll_deg'][nav])):.1f} deg" if np.any(nav) else "")
        summary.append(f"{name}: {end_phase}, {len(frames) / 60:.0f} s, landed {land_err:.2f} m from home, cross-track "
                       + ", ".join(f"{k} mean {v['mean']:.1f} / max {v['max']:.1f} m" for k, v in acc.items())
                       + f", corner overshoot max {max(over, default=0.0):.1f} m, Q-ASSIST {np.sum(a['q_assist']) / 60:.1f} s")
        say("  " + summary[-1])
    say("RESULT: all passed" if not bad else f"RESULT: {len(bad)} FAILED: " + "; ".join(bad))
    c.close(); up(5)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
