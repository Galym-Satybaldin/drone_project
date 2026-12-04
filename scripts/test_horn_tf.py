"""Sensor horn /tf test (headless): the frames the horn publishes on ROS 2 /tf are right, and Isaac Sim prints
no "[PoseTree] ... getObjectType eInvalid" warnings.
Usage:  ROS_DOMAIN_ID=25 <ISAAC_SIM>/bin/python3 scripts/test_horn_tf.py     (needs /opt/ros/jazzy)
Checks (listening from OUTSIDE Isaac Sim, like RViz):
- pairs world->base_link, base_link->livox_frame, base_link->insta360_front, base_link->insta360_back
- world->base_link = the drone's position from physics
- each lens: ROS camera (optical) frame: z looks forward (front) / backward (back), y points down, x to the right,
  at the lens centre (17 mm in front of / behind the camera centre)
- livox_frame: at the lidar, upright (no rotation); after set_mount('upside_down') turned 180 deg around x
Writes logs/sensor_horn/tf_result.txt and logs/sensor_horn/ros2_tf/ros2_check.json
"""
import os, sys, shutil, builtins, json, subprocess
import paths
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
OUT = paths.log("sensor_horn") + "/"
os.makedirs(OUT, exist_ok=True)
TMP = paths.tmp_scene("horn_tf")
res = open(OUT + "tf_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush(); print("[TEST]", *a, flush=True)
bad = []
def ok(name, cond, extra=""):
    say(("OK   " if cond else "FAIL ") + name, extra)
    if not cond: bad.append(name)
try:
    import numpy as np, carb.settings, omni.timeline, omni.usd
    from scipy.spatial.transform import Rotation
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); omni.usd.get_context().open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, "/tmp/_horn_tf_rec")
    exec(code, {}); up(60); c = builtins._drone_sim
    path = paths.script("modules/sensor_horn.py")
    mns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
    exec(compile(open(path).read(), path, "exec"), mns); up(20)
    h, LENS_OFFSET = builtins._sensor_horn, mns["LENS_OFFSET"]
    log_file = carb.settings.get_settings().get("/log/file")
    log_start = os.path.getsize(log_file) if log_file and os.path.exists(log_file) else None
    tl = omni.timeline.get_timeline_interface()
    tl.play(); up(180)
    h.set_sensors(True); up(120)
    d = OUT + "ros2_tf"
    env = {"HOME": os.environ.get("HOME", "/tmp"), "PATH": "/usr/bin:/bin", "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "0")}
    proc = subprocess.Popen(["bash", "-c", f"source /opt/ros/jazzy/setup.bash && python3 {paths.script('ros2_horn_check.py')} 8 {d}"],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    while proc.poll() is None:
        app.update()
    pos = np.array(c.last[0])
    r = json.load(open(d + "/ros2_check.json"))
    tf = r.get("tf_last", {})
    say("tf pairs:", r.get("tf_pairs"))
    for k, v in tf.items():
        say(f"  {k}: xyz {np.round(v['xyz'], 4).tolist()}  quat xyzw {np.round(v['xyzw'], 4).tolist()}")
    need = ["world->base_link", "base_link->livox_frame", "base_link->insta360_front", "base_link->insta360_back"]
    ok("all 4 frames on /tf", all(k in tf for k in need), sorted(tf))

    if "world->base_link" in tf:
        e = float(np.linalg.norm(np.array(tf["world->base_link"]["xyz"]) - pos))
        ok("world->base_link = the drone's position (within 5 cm)", e < 0.05, f"{e * 100:.1f} cm, drone at {np.round(pos, 3).tolist()}")

    lens = np.array(h.L["lens"], float)
    for name, sign in (("insta360_front", 1.0), ("insta360_back", -1.0)):
        t = tf.get(f"base_link->{name}")
        if t is None:
            continue
        Rm = Rotation.from_quat(t["xyzw"]).as_matrix()       # columns = optical x, y, z axes in base_link
        xo, yo, zo = Rm[:, 0], Rm[:, 1], Rm[:, 2]
        want_z, want_y = np.array([sign, 0, 0]), np.array([0, 0, -1.0])
        want_x = np.cross(want_y, want_z)                  # right in the image
        ang = lambda a, b: float(np.degrees(np.arccos(np.clip(a @ b, -1, 1))))
        ok(f"{name}: looks {'forward (+x)' if sign > 0 else 'backward (-x)'} (optical z)", ang(zo, want_z) < 1, f"{ang(zo, want_z):.2f} deg")
        ok(f"{name}: image down = down (optical y = -z)", ang(yo, want_y) < 1, f"{ang(yo, want_y):.2f} deg")
        ok(f"{name}: image right (optical x)", ang(xo, want_x) < 1, f"{ang(xo, want_x):.2f} deg, x = {np.round(xo, 3).tolist()}")
        want_p = lens + np.array([sign * LENS_OFFSET, 0, 0])
        e = float(np.linalg.norm(np.array(t["xyz"]) - want_p))
        ok(f"{name}: at the lens centre (within 2 mm)", e < 0.002, f"{e * 1000:.1f} mm, want {np.round(want_p, 4).tolist()}")

    t = tf.get("base_link->livox_frame")
    if t is not None:
        a = float(np.degrees(Rotation.from_quat(t["xyzw"]).magnitude()))
        ok("livox_frame: upright (mount 'upright': no rotation)", h.mount != "upright" or a < 0.5, f"{a:.2f} deg, mount {h.mount}")
        e = float(np.linalg.norm(np.array(t["xyz"]) - np.array(h.L["lidar_centre"])))
        ok("livox_frame: at the lidar (within 3 cm of the lidar body centre)", e < 0.03, f"{e * 100:.1f} cm")

    if log_start is not None:
        txt = open(log_file, errors="ignore").read()[log_start:]
        n = txt.count("[PoseTree]")
        ok("no [PoseTree] warnings while the sensors run", n == 0, f"{n} lines")
    else:
        say("log file not found: PoseTree check skipped")
    # change the lidar mount while the sensors are ON: the livox_frame on /tf must turn with it
    h.set_mount("upside_down"); up(60)
    proc = subprocess.Popen(["bash", "-c", f"source /opt/ros/jazzy/setup.bash && python3 {paths.script('ros2_horn_check.py')} 4 {d}_upside_down"],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    while proc.poll() is None:
        app.update()
    t2 = json.load(open(d + "_upside_down/ros2_check.json")).get("tf_last", {}).get("base_link->livox_frame")
    if t2 is None:
        ok("livox_frame after mount upside_down", False, "not on /tf")
    else:
        rv = Rotation.from_quat(t2["xyzw"]).as_rotvec()
        ok("livox_frame after mount upside_down: turned 180 deg around x", abs(np.degrees(np.linalg.norm(rv)) - 180) < 0.5
           and abs(abs(rv[0]) / np.linalg.norm(rv) - 1) < 1e-3, f"rotvec {np.round(np.degrees(rv), 2).tolist()} deg")
    h.set_mount("upright"); up(20)
    h.set_sensors(False); tl.stop(); up(20)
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
