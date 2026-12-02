"""Ставит центр масс ВСЕГО дрона (м, система base_link: X вперёд, Y влево, Z вверх).
Запускать ПОСЛЕ set_mass.py:  usdpy.sh set_com.py X Y Z"""
import os, re, shutil, sys, time
import paths   # project paths from project.cfg
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics
T = np.array([float(v) for v in sys.argv[1:4]])
R = paths.DRONE_DESCRIPTION + "/"
ASSET, URDF, BUILD = R+"urdf/stl_drone/stl_drone.usda", R+"urdf/stl_drone.urdf", R+"scripts/build_urdf.py"
ts = time.strftime("%Y%m%d_%H%M%S")
for f in (ASSET, URDF, BUILD): shutil.copy2(f, f"{paths.BACKUP}/{ts}_{f.split('/')[-1]}")
st = Usd.Stage.Open(ASSET); B = st.GetPrimAtPath("/stl_drone/Geometry/base_link")
inv = UsdGeom.Xformable(B).ComputeLocalToWorldTransform(0).GetInverse()
mo, so = 0.0, np.zeros(3)
for p in Usd.PrimRange(B):
    if p == B or not p.HasAPI(UsdPhysics.RigidBodyAPI): continue
    a = UsdPhysics.MassAPI(p); m = a.GetMassAttr().Get()
    M = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0) * inv
    so += m * np.array(M.Transform(Gf.Vec3d(a.GetCenterOfMassAttr().Get()))); mo += m
a = UsdPhysics.MassAPI(B); mb = a.GetMassAttr().Get(); old = np.array(a.GetCenterOfMassAttr().Get())
print("общий ЦМ был:  ", np.round((mb*old + so)/(mb+mo), 5))
c = (T*(mb+mo) - so) / mb
a.GetCenterOfMassAttr().Set(Gf.Vec3f(*map(float, c))); st.GetRootLayer().Save()
print("общий ЦМ стал: ", np.round((mb*c + so)/(mb+mo), 5), "| ЦМ корпуса:", np.round(c, 5), "| масса", round(mb+mo, 4))
txt = " ".join(f"{v:.6f}" for v in c)
s = open(URDF).read(); i = s.index('<link name="base_link">'); j = s.index("</inertial>", i)
open(URDF, "w").write(s[:i] + re.sub(r'(<origin xyz=")[^"]+', lambda m: m.group(1)+txt, s[i:j], count=1) + s[j:])
s = open(BUILD).read(); n = re.subn(r"inert\(bm, \[[^\]]+\], Ib\)", "inert(bm, [" + ", ".join(f"{v:.6f}" for v in c) + "], Ib)", s)
assert n[1] == 1; s = n[0].replace("# COM is ASSUMED at the base origin XY (centre of lift rotors), 40 mm above the pusher line.",
    "# Base COM set so that the 14.5 kg drone balances at the wing latches (X=-0.0383 m); Z is ASSUMED.")
open(BUILD, "w").write(s)
