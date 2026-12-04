"""zal2 map test (headless): the drone hovers in the scanned hall with the sensor horn, SENSORS ON.
Checks: the scene opens (city off, hall mesh with collider), the drone starts at the safe spot and hovers steadily
without touching anything, the Mid-360 sees the walls (ROS 2, from outside Isaac Sim), and saves:
logs/zal2/screenshot.png (viewport), front.png / back.png (fisheye), lidar_top.png + lidar_scan.ply (one scan, world axes),
lidar_mounts.json (points per scan for each lidar mount), result.txt
Usage:  <ISAAC_SIM>/bin/python3 scripts/test_zal2.py
"""
import os, sys, shutil, math, builtins, json, time, subprocess
import paths
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("zal2") + "/"
os.makedirs(OUT, exist_ok=True)
SCENE = paths.map_scene("zal2")
TMP = os.path.join(os.path.dirname(SCENE), "_zal2_test_tmp.usda")      # next to the scene: its relative links work
MAP = json.load(open(os.path.join(os.path.dirname(SCENE), "map.json")))
res = open(OUT + "result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    from pxr import Usd, UsdGeom, UsdPhysics
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(SCENE, TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    stage = ctx.get_stage()
    ok("city is off", not stage.GetPrimAtPath("/World/City").IsActive())
    mesh = stage.GetPrimAtPath("/World/Zal2/mesh")
    ok("hall mesh with collider", mesh.IsValid() and mesh.HasAPI(UsdPhysics.CollisionAPI),
       f"{len(UsdGeom.Mesh(mesh).GetFaceVertexCountsAttr().Get())} triangles")
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, "/tmp/_zal2_rec")
    ns = {}
    exec(code, ns); up(60); c = builtins._drone_sim
    ok("drone ready", c.ctrl is not None)
    ok("drone starts at the safe spot", np.allclose(c.start_pos, MAP["spawn_base_link_m"], atol=0.05) or
       np.linalg.norm(np.array(c.start_pos) - MAP["spawn_base_link_m"]) < 0.1, f"{np.round(c.start_pos, 3)}")
    path = paths.script("modules/sensor_horn.py")
    hns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
    exec(compile(open(path).read(), path, "exec"), hns); up(30)
    h = builtins._sensor_horn
    tl = omni.timeline.get_timeline_interface()

    def ros_listen(seconds, tag):
        d = OUT + f"ros2_{tag}"
        env = {"HOME": os.environ.get("HOME", "/tmp"), "PATH": "/usr/bin:/bin", "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "0")}
        cmd = f"source /opt/ros/jazzy/setup.bash && python3 {paths.script('ros2_horn_check.py')} {seconds} {d}"
        return subprocess.Popen(["bash", "-c", cmd], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), d

    def ros_result(proc, d):
        while proc.poll() is None:
            app.update()
        try:
            return json.load(open(d + "/ros2_check.json"))
        except Exception:
            say("  ROS 2 listener: " + proc.stdout.read()[-800:])
            return {}

    say("== Play: hover in the hall, SENSORS ON")
    tl.play(); up(120)
    h.set_sensors(True); up(120)
    p0 = np.array(c.last[0]); t0 = time.time()
    track = []
    proc, d = ros_listen(12, "hover")
    while proc.poll() is None:
        app.update()
        if c.last is not None:
            track.append(np.array(c.last[0]))
    r = ros_result(proc, d)
    up(600)                                         # 10 s more of hover
    track += [np.array(c.last[0])]
    T = np.array(track)
    drift = float(np.max(np.linalg.norm(T[:, :2] - p0[:2], axis=1)))
    ok("hover steady in the hall (moved < 0.3 m, height 2 m +- 0.2)", drift < 0.3 and abs(float(c.last[0][2]) - 2.0) < 0.2,
       f"drift {drift:.3f} m, height {float(c.last[0][2]):.2f} m")
    ok("no crash", not str(c.info).startswith("Error") and "CRASH" not in str(getattr(c.ctrl, "mode", "")).upper(), c.info)
    lid = r.get("/livox/lidar", {})
    ok("lidar 10 Hz (simulation time)", 9.5 <= lid.get("sim_rate_hz", 0) <= 10.5, lid)
    n_up = r.get("lidar_points_per_message", {}).get("median", 0)
    ok("lidar sees the walls: most of the 20,000 rays per scan hit the hall (upright mount)", n_up > 15000, n_up)
    if os.path.exists(d + "/cloud.npy"):
        P = np.load(d + "/cloud.npy"); P = P[np.isfinite(P).all(1) & (np.linalg.norm(P, axis=1) > 0.05)]
        rng = np.linalg.norm(P, axis=1)
        say(f"  scan: {len(P)} points, range median {np.median(rng):.2f} m, 95% {np.percentile(rng, 95):.2f} m, max {rng.max():.2f} m")
        ok("all points inside the hall (range < 12 m)", np.percentile(rng, 99) < 12.0, f"{np.percentile(rng, 99):.2f} m")
        # into world axes (the drone hovers level, heading as at the start): livox_frame -> world
        lp = stage.GetPrimAtPath(h.lidar_path)
        M = np.array(UsdGeom.Xformable(lp).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        W = (np.c_[P, np.ones(len(P))] @ M)[:, :3]
        with open(OUT + "lidar_scan.ply", "w") as f:
            f.write(f"ply\nformat ascii 1.0\nelement vertex {len(W)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n")
            np.savetxt(f, W, fmt="%.4f")
        from PIL import Image
        S, lo = 60, np.array([-8.0, -5.0])
        img = np.zeros((int(10 * S), int(13 * S), 3), np.uint8)
        u = ((W[:, 0] - lo[0]) * S).astype(int); v = (img.shape[0] - 1 - (W[:, 1] - lo[1]) * S).astype(int)
        k = (u >= 0) & (u < img.shape[1]) & (v >= 0) & (v < img.shape[0])
        zc = np.clip(W[k, 2] / 3.5, 0, 1)
        img[v[k], u[k]] = np.stack([255 * zc, 200 * (1 - abs(zc - 0.5) * 2) + 55, 255 * (1 - zc)], 1).astype(np.uint8)
        dp = ((np.array(c.last[0][:2]) - lo) * S).astype(int)
        img[max(img.shape[0] - 1 - dp[1] - 4, 0):img.shape[0] - dp[1] + 4, max(dp[0] - 4, 0):dp[0] + 4] = (255, 60, 60)
        Image.fromarray(img).save(OUT + "lidar_top.png")
    for k in ("front", "back"):
        fp = d + f"/{k}.npy"
        if os.path.exists(fp):
            from PIL import Image
            Image.fromarray(np.load(fp)[:, :, :3]).save(OUT + f"{k}.png")
    mounts = {"upright": n_up}
    for m_ in ("tilted", "upside_down"):
        h.set_mount(m_); up(30)
        proc, d2 = ros_listen(5, "hover_" + m_)
        mounts[m_] = ros_result(proc, d2).get("lidar_points_per_message", {}).get("median", 0)
    h.set_mount("upright"); up(10)
    json.dump(mounts, open(OUT + "lidar_mounts.json", "w"))
    say("  points per scan by mount: " + json.dumps(mounts))

    say("== screenshot")
    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
    c.unlock() if hasattr(c, "unlock") else None
    p = np.array(c.last[0])
    eye = p + np.array([-2.4, 0.9, 0.7])                # inside the hall, behind the drone (the -x side has the most room)
    c.set_camera(eye, p)
    up(30)
    shot = OUT + "screenshot.png"
    capture_viewport_to_file(get_active_viewport(), shot)
    up(60)
    ok("screenshot saved", os.path.exists(shot), shot)
    h.set_sensors(False); up(10)
    tl.stop(); up(30)
except Exception:
    import traceback; say("ERROR " + traceback.format_exc()); bad.append("exception")
finally:
    say("RESULT:", "ALL PASSED" if not bad else f"{len(bad)} FAILED: {bad}")
    res.close()
    try:
        os.remove(TMP)
    except OSError:
        pass
    app.close()
