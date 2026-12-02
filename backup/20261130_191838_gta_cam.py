import builtins, carb, carb.input, omni.appwindow, omni.usd, omni.physx, omni.timeline
import omni.ui as ui
from pxr import Usd, UsdGeom, Gf
from omni.kit.viewport.utility import get_active_viewport

DRONE  = "/World/stl_drone"
BODY   = DRONE + "/Geometry/base_link"
CAM    = "/World/GtaCam"
DIST   = 8.0    # horizontal distance from the drone (m)
HEIGHT = 3.0    # height above the drone's LOWEST point (m)
LOOK_UP = 0.5   # look slightly above the drone centre
SENS   = 300.0  # mouse sensitivity (degrees per screen width)
SMOOTH = 0.25   # follow smoothness in flight

# ---------- remove ALL old camera systems ----------
for name in ["_fc", "_gta"]:
    o = getattr(builtins, name, None)
    if o:
        try: o["inp"].unsubscribe_to_mouse_events(o["mouse"], o["msub"])
        except Exception: pass
        try: o["win"].destroy()
        except Exception: pass
        setattr(builtins, name, None)
try: st["sub"] = None          # old follow_cam physics subscription
except Exception: pass
stage = omni.usd.get_context().get_stage()
for p in ["/World/FollowCam", CAM]:
    if stage.GetPrimAtPath(p): stage.RemovePrim(p)
w = stage.GetRootLayer().GetPrimAtPath("/World")
if w and "Drone" in w.nameChildren:
    del w.nameChildren["Drone"]

# ---------- camera logic ----------
physx = omni.physx.get_physx_interface()
tl = omni.timeline.get_timeline_interface()
C = {"on": False, "yaw": 0.0, "drag": False, "last": 0.0, "eye": None,
     "bottom": 0.0, "op": None, "psub": None}

def body_pose():
    t = physx.get_rigidbody_transformation(BODY)
    if t and t.get("ret_val", False):
        p = Gf.Vec3d(*[float(t["position"][i]) for i in range(3)])
        r = t["rotation"]
        if abs(r[0]) > 0.99 and abs(r[3]) < 0.5:
            q = Gf.Quatd(r[0], Gf.Vec3d(r[1], r[2], r[3]))
        else:
            q = Gf.Quatd(r[3], Gf.Vec3d(r[0], r[1], r[2]))
        f = Gf.Rotation(q.GetNormalized()).TransformDir(Gf.Vec3d(1, 0, 0))
    else:
        m = UsdGeom.Xformable(stage.GetPrimAtPath(BODY)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        p, f = m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(1, 0, 0))
    f = Gf.Vec3d(f[0], f[1], 0)
    if f.GetLength() < 1e-3: f = Gf.Vec3d(1, 0, 0)
    return p, f.GetNormalized()

def measure_bottom():
    # how far the drone's lowest point is below its body centre
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    rng = cache.ComputeWorldBound(stage.GetPrimAtPath(DRONE)).ComputeAlignedRange()
    m = UsdGeom.Xformable(stage.GetPrimAtPath(BODY)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    C["bottom"] = rng.GetMin()[2] - m.ExtractTranslation()[2]

def place(*a):
    if not C["on"] or C["op"] is None: return
    try:
        p, f = body_pose()
        d = Gf.Rotation(Gf.Vec3d(0, 0, 1), C["yaw"]).TransformDir(f)
        want = Gf.Vec3d(p[0] - d[0] * DIST, p[1] - d[1] * DIST, p[2] + C["bottom"] + HEIGHT)
        if C["eye"] is None or not tl.is_playing():
            C["eye"] = want
        else:
            C["eye"] = C["eye"] + (want - C["eye"]) * SMOOTH
        look = Gf.Vec3d(p[0], p[1], p[2] + LOOK_UP)
        C["op"].Set(Gf.Matrix4d().SetLookAt(C["eye"], look, Gf.Vec3d(0, 0, 1)).GetInverse())
    except Exception as ex:
        print("Camera:", ex)

# right mouse drag = swing camera around the drone
def on_mouse(e, *a):
    T = carb.input.MouseEventType
    if e.type == T.RIGHT_BUTTON_DOWN:
        C["drag"], C["last"] = True, e.normalized_coords.x
    elif e.type == T.RIGHT_BUTTON_UP:
        C["drag"] = False
    elif e.type == T.MOVE and C["drag"] and C["on"]:
        x = e.normalized_coords.x
        C["yaw"] -= (x - C["last"]) * SENS
        C["last"] = x
        C["eye"] = None
        place()
    return True

inp = carb.input.acquire_input_interface()
mouse = omni.appwindow.get_default_app_window().get_mouse()
msub = inp.subscribe_to_mouse_events(mouse, on_mouse)

def cam_on():
    if not stage.GetPrimAtPath(BODY):
        print("Drone not found:", BODY); return
    measure_bottom()
    cam = UsdGeom.Camera.Define(stage, CAM)
    cam.CreateFocalLengthAttr(18)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 100000))
    C["op"] = UsdGeom.Xformable(cam).MakeMatrixXform()
    C["on"], C["eye"] = True, None
    place()
    C["psub"] = physx.subscribe_physics_step_events(place)
    get_active_viewport().camera_path = CAM
    btn.text = "CAMERA: ON  (click = off)"

def cam_off():
    C["on"], C["psub"] = False, None
    get_active_viewport().camera_path = "/OmniverseKit_Persp"
    btn.text = "CAMERA: OFF (click = on)"

def toggle(): cam_off() if C["on"] else cam_on()
def turn(deg):
    C["yaw"] = (C["yaw"] + deg) % 360; C["eye"] = None; place()
def behind():
    C["yaw"] = 0.0; C["eye"] = None; place()

win = ui.Window("Drone camera", width=320, height=130, position_x=80, position_y=140)
try: win.flags = ui.WINDOW_FLAGS_NO_DOCKING
except Exception: pass
with win.frame:
    with ui.VStack(spacing=5):
        btn = ui.Button("CAMERA: OFF (click = on)", height=55, clicked_fn=toggle)
        with ui.HStack(spacing=5):
            ui.Button("◀ 45°", height=35, clicked_fn=lambda: turn(45))
            ui.Button("BEHIND", height=35, clicked_fn=behind)
            ui.Button("45° ▶", height=35, clicked_fn=lambda: turn(-45))

builtins._gta = {"inp": inp, "mouse": mouse, "msub": msub, "win": win}
print("GTA camera ready")
