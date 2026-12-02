"""Задаёт ОБЩУЮ массу дрона (кг). Меняется масса корпуса, его инерция масштабируется пропорционально.
Центр масс не меняет. Запуск: ~/drone_project/scripts/usdpy.sh ~/drone_project/scripts/set_mass.py 14.5"""
import re, shutil, sys, time
from pxr import Sdf, Usd, UsdPhysics
TOTAL = float(sys.argv[1])
R = "/home/aybergen/Downloads/stl_drone_description/"
ASSET, PHYS, URDF = R+"urdf/stl_drone/stl_drone.usda", R+"urdf/stl_drone/payloads/Physics/physics.usda", R+"urdf/stl_drone.urdf"
ts = time.strftime("%Y%m%d_%H%M%S")
for f in (ASSET, URDF): shutil.copy2(f, f"/home/aybergen/drone_project/backup/{ts}_{f.split('/')[-1]}")
B = "/stl_drone/Geometry/base_link"
src = Sdf.Layer.FindOrOpen(PHYS)                       # исходные значения импорта
g = lambda n: src.GetAttributeAtPath(f"{B}.{n}").default
st = Usd.Stage.Open(ASSET)
other = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get() for p in st.Traverse()
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and str(p.GetPath()) != B)
base = TOTAL - other; assert base > 0
k = base / g("physics:mass"); p = st.GetPrimAtPath(B)
p.GetAttribute("physics:mass").Set(base)
p.GetAttribute("physics:diagonalInertia").Set(g("physics:diagonalInertia") * k)
p.GetAttribute("newton:inertia").Set([x * k for x in g("newton:inertia")])
st.GetRootLayer().Save()

s = open(URDF).read(); i = s.index('<link name="base_link">'); j = s.index("</inertial>", i); blk = s[i:j]
ku = base / float(re.search(r'<mass value="([^"]+)"', blk).group(1))
new = re.sub(r'(<mass value=")[^"]+', lambda m: m.group(1) + f"{base:.4f}", blk)
new = re.sub(r'(i[xyz]{2}=")([^"]+)', lambda m: m.group(1) + f"{float(m.group(2))*ku:.6e}", new)
open(URDF, "w").write(s[:i] + new + s[j:])
print(f"корпус {base:.4f} + подвижные части {other:.4f} = {base+other:.4f} кг; инерция корпуса x{k:.4f}; копии: backup/{ts}_*")
