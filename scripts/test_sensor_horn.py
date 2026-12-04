"""Sensor horn test (headless): mass, centre of mass, stall speed, Q-assist margin, sensors ON/OFF, ROS 2 topics, FPS.
Usage (Isaac Sim python, no window):  <ISAAC_SIM>/bin/python3 scripts/test_sensor_horn.py
Needs the system ROS 2 Jazzy (/opt/ros/jazzy) for the ROS 2 part: it listens from OUTSIDE Isaac Sim, like RViz.
Writes into logs/sensor_horn/: result.txt, numbers.json, front.png, back.png, cloud_top.png, ros2_*/ (raw data)
"""
import os, sys, shutil, math, builtins, json, time, subprocess
import paths   # project paths from project.cfg
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("sensor_horn") + "/"
os.makedirs(OUT, exist_ok=True)
TMP = paths.tmp_scene("sensor_horn")
res = open(OUT + "result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
NUM = {}
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")      # never read the real keyboard
    code = paths.redirect_flight_log(code, "/tmp/_horn_rec")
    ns = {}
    exec(code, ns); up(60); c = builtins._drone_sim
    CFG = ns["_DRONE_SIM_CONFIG"]
    tl = omni.timeline.get_timeline_interface()
    stage = omni.usd.get_context().get_stage()

    def numbers(tag):
        p, tr, pl = c.params, c.trim, c.controllers["PLANE"]
        xq = float(c.aero.r[:c.aero.nw, 0] @ c.aero.area[:c.aero.nw]) / CFG["wing"]["area"]
        d = dict(mass_kg=round(float(p["m"]), 3), com_m=[round(float(v), 4) for v in p["com"]],
                 inertia_diag=[round(float(v), 3) for v in np.diag(p["J"])],
                 com_behind_quarter_chord_cm=round(100 * (xq - float(p["com"][0])), 2),
                 static_margin_pct=round(100 * float(tr["margin"]), 2),
                 stall_mps=round(float(c.v_stall), 2), cl_max=round(float(c.cl_max), 3),
                 cruise_alpha_deg=round(math.degrees(tr["alpha"]), 2), cruise_elevator_deg=round(math.degrees(tr["elevator"]), 2),
                 cruise_thrust_N=round(float(tr["thrust"]), 2), cruise_throttle_pct=round(100 * float(tr["throttle"]), 1),
                 lift_to_drag=round(float(p["m"]) * 9.81 / float(tr["thrust"]), 2),
                 transition_blend_start_mps=round(float(pl.v_blend), 2), transition_full_plane_mps=round(float(pl.v_full), 2),
                 q_assist_mps=CFG["protections"]["q_assist"]["speed"],
                 hover_thrust_per_motor_N=[round(float(f), 2) for f in c.motors.trim])
        d["q_assist_margin_mps"] = round(d["q_assist_mps"] - d["stall_mps"], 2)
        d["q_assist_over_stall"] = round(d["q_assist_mps"] / d["stall_mps"], 3)
        NUM[tag] = d
        say(f"  {tag}: " + json.dumps(d))
        return d

    say("== 1. drone without the horn")
    a = numbers("no_horn")
    ok("drone ready without horn", c.ctrl is not None)

    say("== 2. load the sensor horn (sensors OFF)")
    path = paths.script("modules/sensor_horn.py")
    hns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
    exec(compile(open(path).read(), path, "exec"), hns); up(30)
    h = builtins._sensor_horn
    HORN = hns["HORN"]
    b = numbers("with_horn")
    parts = h.parts()
    m_h = sum(p_[1] for p_ in parts)
    say("  horn parts: " + "; ".join(f"{n} {m:.3f} kg at {np.round(x_, 3).tolist()} drag {list(d_)} m2" for n, m, x_, d_, _ in parts))
    ok("horn mass 0.615 kg (mast 0.15 + lidar 0.265 + camera 0.20)", abs(m_h - 0.615) < 1e-6, f"{m_h:.3f}")
    ok("drone total mass = 14.5 + horn", abs(b["mass_kg"] - (14.5 + m_h)) < 0.005, b["mass_kg"])
    com_expect = (np.array(a["com_m"]) * a["mass_kg"] + sum(p_[1] * np.asarray(p_[2]) for p_ in parts)) / (a["mass_kg"] + m_h)
    ok("centre of mass = weighted mean of drone + horn parts", np.abs(np.array(b["com_m"]) - com_expect).max() < 2e-3,
       f"{b['com_m']} vs {np.round(com_expect, 4).tolist()}")
    ok("centre of mass moves forward and up", b["com_m"][0] > a["com_m"][0] and b["com_m"][2] > a["com_m"][2])
    ok("stall speed goes up a little (more mass), by sqrt(m ratio)",
       abs(b["stall_mps"] / a["stall_mps"] - math.sqrt(b["mass_kg"] / a["mass_kg"])) < 0.01, f"{a['stall_mps']} -> {b['stall_mps']} m/s")
    ok("Q-assist 16 m/s still above the new stall speed", b["q_assist_margin_mps"] > 0, f"margin {b['q_assist_margin_mps']} m/s, "
       f"Q-assist / stall = {b['q_assist_over_stall']}")
    ok("still stable (static margin > 0)", b["static_margin_pct"] > 0, b["static_margin_pct"])
    ok("cruise needs more thrust (horn drag + weight)", b["cruise_thrust_N"] > a["cruise_thrust_N"], f"{a['cruise_thrust_N']} -> {b['cruise_thrust_N']} N")
    root = stage.GetRootLayer()
    ok("horn is on the session layer only (never saved into the scene)",
       stage.GetPrimAtPath("/World/stl_drone/Geometry/base_link/SensorHorn").IsValid()
       and not root.GetPrimAtPath("/World/stl_drone/Geometry/base_link/SensorHorn")
       and not root.GetPrimAtPath("/World/stl_drone/Geometry/base_link").HasInfo("physics:mass") if root.GetPrimAtPath("/World/stl_drone/Geometry/base_link") else True)
    lid = stage.GetPrimAtPath(h.lidar_path)
    ok("Mid-360 lidar prim is there (OmniLidar, petal pattern 10 Hz, 20,000 rays per 0.1 s)",
       lid.GetTypeName() == "OmniLidar" and lid.GetAttribute("omni:sensor:Core:numberOfEmitters").Get() == 20000
       and lid.GetAttribute("omni:sensor:Core:scanRateBaseHz").Get() == 10)
    ok("sensors OFF at start: no render products", not h.on and not h.rps)

    def fps(seconds):
        n, t0 = 0, time.time()
        while time.time() - t0 < seconds:
            app.update(); n += 1
        return n / (time.time() - t0)

    def ros_listen(seconds, tag):
        d = OUT + f"ros2_{tag}"
        env = {"HOME": os.environ.get("HOME", "/tmp"), "PATH": "/usr/bin:/bin", "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "0")}
        cmd = f"source /opt/ros/jazzy/setup.bash && python3 {paths.script('ros2_horn_check.py')} {seconds} {d}"
        return subprocess.Popen(["bash", "-c", cmd], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), d

    def ros_result(proc, d):
        while proc.poll() is None:
            app.update()
        out = proc.stdout.read()
        try:
            return json.load(open(d + "/ros2_check.json"))
        except Exception:
            say("  ROS 2 listener output: " + out[-1500:])
            return {}

    say("== 3. Play, hover: viewport speed with sensors OFF, then ON")
    tl.play(); up(240)
    f_off = fps(10)
    z_off = float(c.last[0][2]) if c.last else None
    say(f"  sensors OFF: {f_off:.1f} frames per second (headless, viewport rendering), height {z_off}")
    h.set_sensors(True); up(120)
    ok("sensors ON: 3 render products (lidar + 2 lenses)", h.on and len(h.rps) == 3, len(h.rps))
    proc, d = ros_listen(12, "hover")
    f_on = fps(13)
    r = ros_result(proc, d)
    say(f"  sensors ON:  {f_on:.1f} frames per second ({100 * f_on / f_off:.0f}% of OFF)")
    NUM["fps"] = dict(off=round(f_off, 1), on_hover=round(f_on, 1))
    NUM["ros2_hover"] = r
    say("  ROS 2 (hover): " + json.dumps(r))
    lid_r = r.get("/livox/lidar", {})
    ok("/livox/lidar: 10 Hz in simulation time", 9.5 <= lid_r.get("sim_rate_hz", 0) <= 10.5, lid_r)
    ok("lidar frame is livox_frame", r.get("lidar_frame") == "livox_frame", r.get("lidar_frame"))
    ok("lidar fields x y z (float32)", [f_[0] for f_ in r.get("lidar_fields") or []][:3] == ["x", "y", "z"], r.get("lidar_fields"))
    for lens in ("front", "back"):
        t_ = f"/insta360/{lens}/image_raw"
        ok(f"{t_}: {HORN['camera']['size_px']} px rgb8, about {HORN['camera']['rate_hz']:g} Hz in simulation time",
           r.get("images", {}).get(lens, [0])[0] == HORN["camera"]["size_px"]
           and abs(r.get(t_, {}).get("sim_rate_hz", 0) - HORN["camera"]["rate_hz"]) < 1.0, r.get(t_))
    ok("/tf has world->base_link and base_link->sensors",
       {("world", "base_link"), ("base_link", "livox_frame"), ("base_link", "insta360_front"), ("base_link", "insta360_back")}
       <= {tuple(p_) for p_ in r.get("tf_pairs", [])}, r.get("tf_pairs"))
    ok("/clock arrives", r.get("/clock", {}).get("messages", 0) > 10, r.get("/clock"))
    say("  points per scan for each lidar mount (hover at 2 m; the city ground is the only thing near)")
    pts = {"upright": lid_r.get("points_median")}
    for m_ in ("tilted", "upside_down"):
        h.set_mount(m_); up(30)
        proc, d = ros_listen(6, "hover_" + m_)
        r_ = ros_result(proc, d)
        pts[m_] = r_.get("lidar_points_per_message", {}).get("median", 0)
    h.set_mount("upright"); up(30)
    pts["upright"] = r.get("lidar_points_per_message", {}).get("median", 0)
    NUM["points_per_scan_hover"] = pts
    say("  " + json.dumps(pts))
    ok("upright on top: a few points (ground ring 18-20 m away at -7 deg + own wing/props)", pts["upright"] > 20, pts["upright"])
    ok("upside down: sees the ground below (thousands of points per scan)", pts["upside_down"] > 5000, pts["upside_down"])
    ok("tilted: more ground than upright", pts["tilted"] > pts["upright"], pts["tilted"])
    z_on = float(c.last[0][2])
    ok("hover still steady with sensors ON", z_off is not None and abs(z_on - z_off) < 0.3, f"height {z_off:.2f} -> {z_on:.2f} m")

    say("== 4. TRANSITION to plane flight with sensors ON")
    c.set_mode("TRANSITION")
    t0 = time.time()
    for _ in range(150):
        up(60)
        if c.flight_mode == "PLANE":
            break
    up(300)
    ok("reached PLANE with sensors ON", c.flight_mode == "PLANE", c.flight_mode)
    proc, d = ros_listen(10, "plane")
    f_pl = fps(11)
    r2 = ros_result(proc, d)
    NUM["fps"]["on_plane"] = round(f_pl, 1)
    NUM["ros2_plane"] = r2
    tel = c.tel or {}
    say(f"  plane: {f_pl:.1f} frames per second, airspeed {tel.get('airspeed', float('nan')):.1f} m/s, height {float(c.last[0][2]):.0f} m")
    say("  ROS 2 (plane): " + json.dumps({k: r2.get(k) for k in ("/livox/lidar", "/insta360/front/image_raw", "lidar_points_per_message")}))
    ok("lidar still 10 Hz (simulation time) in plane flight", 9.5 <= r2.get("/livox/lidar", {}).get("sim_rate_hz", 0) <= 10.5, r2.get("/livox/lidar"))
    NUM["points_per_scan_plane_upright"] = r2.get("lidar_points_per_message", {}).get("median", 0)

    say("== 5. lidar mount drop-down")
    for m_ in ("tilted", "upside_down", "upright"):
        h.set_mount(m_); up(5)
        rot = stage.GetPrimAtPath("/World/stl_drone/Geometry/base_link/SensorHorn/lidar_mount").GetAttribute("xformOp:rotateXYZ").Get()
        ok(f"mount {m_}", tuple(round(float(v), 1) for v in rot) == tuple(round(float(v), 1) for v in
           {"tilted": (0, HORN["lidar"]["tilt_deg"], 0), "upside_down": (180, 0, 0), "upright": (0, 0, 0)}[m_]), tuple(rot))

    say("== 6. sensors OFF again")
    h.set_sensors(False); up(30)
    ok("sensors OFF: render products and ROS graph removed", not h.rps and not h.writers and not stage.GetPrimAtPath("/SensorHornROS2"))
    f_off2 = fps(8)
    NUM["fps"]["off_again_plane"] = round(f_off2, 1)
    say(f"  plane, sensors OFF again: {f_off2:.1f} frames per second")
    tl.stop(); up(30)

    say("== 7. pictures")
    from PIL import Image
    for k in ("front", "back"):
        for dd in ("ros2_plane", "ros2_hover"):
            fp = OUT + f"{dd}/{k}.npy"
            if os.path.exists(fp):
                im = np.load(fp)
                Image.fromarray(im[:, :, :3]).save(OUT + f"{k}_{dd.split('_')[1]}.png"); break
    for dd in ("ros2_hover", "ros2_hover_tilted", "ros2_hover_upside_down", "ros2_plane"):
        fp = OUT + f"{dd}/cloud.npy"
        if os.path.exists(fp):
            P = np.load(fp); P = P[np.isfinite(P).all(1) & (np.linalg.norm(P, axis=1) > 0.05)]
            W, S = 800, 800 / 140.0                     # top view, 140 m wide, lidar in the middle
            img = np.zeros((W, W, 3), np.uint8)
            u = (W / 2 + P[:, 1] * -S).astype(int); v = (W / 2 - P[:, 0] * S).astype(int)
            k_ = (u >= 0) & (u < W) & (v >= 0) & (v < W)
            zc = np.clip((P[k_, 2] + 10) / 40, 0, 1)
            img[v[k_], u[k_]] = np.stack([255 * zc, 255 * (1 - abs(zc - 0.5) * 2), 255 * (1 - zc)], 1).astype(np.uint8)
            Image.fromarray(img).save(OUT + f"cloud_top_{dd[5:]}.png")
            say(f"  {dd}: cloud {len(P)} points, x {P[:, 0].min():.1f}..{P[:, 0].max():.1f}, z {P[:, 2].min():.1f}..{P[:, 2].max():.1f} m")
    json.dump(NUM, open(OUT + "numbers.json", "w"), indent=1)
except Exception:
    import traceback; say("ERROR " + traceback.format_exc()); bad.append("exception")
finally:
    say("RESULT:", "ALL PASSED" if not bad else f"{len(bad)} FAILED: {bad}")
    res.close()
    app.close()
