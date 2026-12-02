"""1) Делает дрон свободно летающим: root_joint неактивен, вариант Physics=physx по умолчанию.
   2) Собирает НОВУЮ сцену drone_city_vtol.usd. drone_city.usd не меняется.
Запуск: ~/drone_project/scripts/usdpy.sh ~/drone_project/scripts/fix_drone.py"""
import os, shutil, sys, time
from pxr import Gf, Sdf, Usd, UsdGeom
ASSET = "/home/aybergen/Downloads/stl_drone_description/urdf/stl_drone/stl_drone.usda"
SRC, DST = "/home/aybergen/drone_city.usd", "/home/aybergen/drone_project/drone_city_vtol.usd"
BK = "/home/aybergen/drone_project/backup"; ts = time.strftime("%Y%m%d_%H%M%S")
if os.path.exists(DST): sys.exit(f"{DST} уже существует - не перезаписываю")
for f in (ASSET, SRC): shutil.copy2(f, f"{BK}/{ts}_{os.path.basename(f)}")
print("Резервные копии:", BK, ts)

st = Usd.Stage.Open(ASSET)
d = st.GetDefaultPrim()
d.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
st.OverridePrim("/stl_drone/Physics/root_joint").SetActive(False)
st.GetRootLayer().Save()

shutil.copy2(SRC, DST)
st = Usd.Stage.Open(DST); L = st.GetRootLayer()
print("customLayerData.cameraSettings:", L.customLayerData.get("cameraSettings", {}).get("boundCamera"))
st.GetPrimAtPath("/World/Drone").SetActive(False)          # старый дрон из кубов
p = st.DefinePrim("/World/stl_drone", "Xform"); p.GetReferences().AddReference(ASSET)
x = UsdGeom.Xformable(p); x.ClearXformOpOrder(); x.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.30))
# камера старого дрона выключена вместе с ним -> вид Perspective рядом с новым
cld = L.customLayerData; cs = dict(cld.get("cameraSettings", {})); cs["boundCamera"] = "/OmniverseKit_Persp"
cs["Perspective"] = {"position": Gf.Vec3d(-6, -4, 3.5), "target": Gf.Vec3d(0, 0, 1)}
cld["cameraSettings"] = cs; L.customLayerData = cld
for q in list(L.rootPrims):
    if q.name == "Render":
        rp = st.GetPrimAtPath("/Render/OmniverseKit/HydraTextures/omni_kit_widget_viewport_ViewportTexture_0")
        if rp: rp.GetRelationship("camera").SetTargets([Sdf.Path("/OmniverseKit_Persp")])
L.Save()
print("Создана сцена:", DST)
