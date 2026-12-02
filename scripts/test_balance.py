"""Подвешивает дрон за петельки (шарнир с осью Y, без управления) и измеряет тангаж. Файлы не меняет."""
import os, sys, shutil, tempfile
import paths   # project paths from project.cfg
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.timeline, omni.usd
from omni.physx import get_physx_interface
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
res = open(paths.log("balance%s.txt") % os.environ.get("TAG", ""), "w")
try:
    P = (-0.0383, 0.0, 0.094); H = 10.0; B = "/World/stl_drone/Geometry/base_link"
    tmp = tempfile.mkdtemp(); f = paths.tmp_scene("balance"); shutil.copy(paths.SCENE_VTOL, f)
    c = omni.usd.get_context(); c.open_stage(f)
    for _ in range(20): app.update()
    st = c.get_stage()
    start = float(os.environ.get("START", "0"))          # начальный тангаж, градусы
    q = Gf.Rotation(Gf.Vec3d(0, 1, 0), start); piv = Gf.Vec3d(P[0], P[1], P[2])
    x = UsdGeom.Xformable(st.GetPrimAtPath("/World/stl_drone")); x.ClearXformOpOrder()
    x.AddTransformOp().Set(Gf.Matrix4d().SetTranslate(-piv) * Gf.Matrix4d().SetRotate(q) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(P[0], P[1], H)))
    j = UsdPhysics.RevoluteJoint.Define(st, "/World/hang"); j.CreateAxisAttr("Y"); j.CreateBody1Rel().SetTargets([B])
    j.CreateLocalPos0Attr(Gf.Vec3f(P[0], P[1], H)); j.CreateLocalRot0Attr(Gf.Quatf(1)); j.CreateLocalPos1Attr(Gf.Vec3f(*P)); j.CreateLocalRot1Attr(Gf.Quatf(1))
    j.CreateExcludeFromArticulationAttr(True)
    PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(B)).CreateAngularDampingAttr(1.0)   # только чтобы раскачка затухла
    for _ in range(5): app.update()
    omni.timeline.get_timeline_interface().play()
    def state():
        t = get_physx_interface().get_rigidbody_transformation(B); X, Y, Z, W = [float(v) for v in t["rotation"]]
        R = np.array([[1-2*(Y*Y+Z*Z), 2*(X*Y-Z*W), 2*(X*Z+Y*W)], [2*(X*Y+Z*W), 1-2*(X*X+Z*Z), 2*(Y*Z-X*W)], [2*(X*Z-Y*W), 2*(Y*Z+X*W), 1-2*(X*X+Y*Y)]])
        pv = R @ np.array(P) + np.array([float(v) for v in t["position"]])
        return np.degrees(np.arctan2(-R[2, 0], R[0, 0])), np.degrees(np.arcsin(np.clip(R[2, 1], -1, 1))), np.linalg.norm(pv - [P[0], P[1], H])
    hist = []
    for k in range(60*40):
        app.update(); hist.append(state())
        if k in (0, 59, 299, 599, 1199, 2399): res.write(f"  t={(k+1)/60:5.1f}с тангаж {hist[-1][0]:7.2f}° (+ нос вниз) крен {hist[-1][1]:5.2f}° сдвиг точки подвеса {hist[-1][2]*1000:.2f} мм\n")
    t = np.array(hist[-300:]); res.write(f"  ИТОГ (последние 5с): тангаж {t[:,0].mean():.2f}° (мин {t[:,0].min():.2f}, макс {t[:,0].max():.2f})\n")
    omni.timeline.get_timeline_interface().stop(); shutil.rmtree(tmp, ignore_errors=True)
except Exception:
    import traceback; res.write(traceback.format_exc())
finally:
    res.close(); app.close()
