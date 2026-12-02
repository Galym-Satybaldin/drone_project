import builtins, omni.usd, omni.physx
import omni.ui as ui
from pxr import Usd, UsdGeom, Gf
from omni.kit.viewport.utility import get_active_viewport

TARGET = "/World/stl_drone/Geometry/base_link"
CAM    = "/World/FollowCam"
DIST   = 7.0    # metres behind the drone
HEIGHT = 3.0    # metres above the drone
AHEAD  = 6.0    # look this far in front of the drone
SMOOTH = 0.2    # 0.05 = soft, 1.0 = rigid

old = getattr(builtins, "_fc", None)
if old:
    try: old["sub"] = None; old["win"].destroy()
    except Exception: pass
builtins._fc = None

physx = omni.physx.get_physx_interface()
st = {"eye": None, "yaw": 0, "sub": None, "op": None}

def stage(): return omni.usd.get_context().get_stage()

def pose():
    t = physx.get_rigidbody_transformation(TARGET)
    if t and t.get("ret_val", False):
        p = Gf.Vec3d(*[float(t["position"][i]) for i in range(3)])
        r = t["rotation"]
        if abs(r[0]) > 0.99 and abs(r[3]) < 0.5:
            q = Gf.Quatd(r[0], Gf.Vec3d(r[1], r[2], r[3]))
        else:
            q = Gf.Quatd(r[3], Gf.Vec3d(r[0], r[1], r[2]))
        f = Gf.Rotation(q.GetNormalized()).TransformDir(Gf.Vec3d(1, 0, 0))
        return p, f
    m = UsdGeom.Xformable(stage().GetPrimAtPath(TARGET)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(1, 0, 0))

def place(*a):
    try:
        p, f = pose()
        f = Gf.Vec3d(f[0], f[1], 0)
        if f.GetLength() < 1e-3: f = Gf.Vec3d(1, 0, 0)
        f = Gf.Rotation(Gf.Vec3d(0, 0, 1), st["yaw"]).TransformDir(f.GetNormalized())
        want = p - f * DIST + Gf.Vec3d(0, 0, HEIGHT)
        st["eye"] = want if st["eye"] is None else st["eye"] + (want - st["eye"]) * SMOOTH
        look = p + f * AHEAD
        st["op"].Set(Gf.Matrix4d().SetLookAt(st["eye"], look, Gf.Vec3d(0, 0, 1)).GetInverse())
    except Exception as ex:
        print("Camera:", ex)

def cam_on():
    s = stage()
    if not s.GetPrimAtPath(TARGET):
        print("Drone not found - open drone_city.usd first"); return
    if s.GetPrimAtPath(CAM): s.RemovePrim(CAM)
    cam = UsdGeom.Camera.Define(s, CAM)
    cam.CreateFocalLengthAttr(18)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 100000))
    st["op"] = UsdGeom.Xformable(cam).MakeMatrixXform()
    st["eye"] = None
    place()
    st["sub"] = physx.subscribe_physics_step_events(place)
    get_active_viewport().camera_path = CAM
    btn.text = "CAMERA: ON  (click to turn off)"

def cam_off():
    st["sub"] = None
    get_active_viewport().camera_path = "/OmniverseKit_Persp"
    btn.text = "CAMERA: OFF (click to turn on)"

def toggle():
    cam_off() if st["sub"] else cam_on()

def turn():
    st["yaw"] = (st["yaw"] + 90) % 360
    st["eye"] = None
    if st["op"]: place()

win = ui.Window("Drone camera", width=300, height=120)
with win.frame:
    with ui.VStack(spacing=5):
        btn = ui.Button("CAMERA: OFF (click to turn on)", height=55, clicked_fn=toggle)
        ui.Button("Rotate camera 90°", height=35, clicked_fn=turn)

builtins._fc = {"win": win, "sub": None}
print("Camera panel ready")
