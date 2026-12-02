"""Чинит drone_city.usd (с резервной копией): физика дрона, мусор от старых скриптов, асфальт.
Запуск (Isaac Sim закрыт или сцена в нём не сохраняется): usdpy.sh fix_city.py"""
import os, shutil, time
import paths   # project paths from project.cfg
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
S = paths.SCENE
MDL = "./nvidia_asphalt/Asphalt.mdl"                           # путь относительно сцены
TILE, SIZE = 4.0, 1000.0                                       # м на один повтор текстуры, размер земли
bk = f"{paths.BACKUP}/{time.strftime('%Y%m%d_%H%M%S')}_drone_city.usd"
shutil.copy2(S, bk); print("копия:", bk)
L = Sdf.Layer.FindOrOpen(S)

# 1. физика: отменить RemoveAPI, убрать сохранённые во время Play состояния суставов
b = L.GetPrimAtPath("/World/stl_drone/Geometry/base_link")
if b and b.HasInfo("apiSchemas"):
    op = b.GetInfo("apiSchemas"); bad = [x for x in op.deletedItems if "Articulation" in x]
    if bad:
        new = Sdf.TokenListOp(); new.prependedItems, new.appendedItems = op.prependedItems, op.appendedItems
        new.deletedItems = [x for x in op.deletedItems if x not in bad]
        if new.prependedItems or new.appendedItems or new.deletedItems: b.SetInfo("apiSchemas", new)
        else: b.ClearInfo("apiSchemas")
        print("отменён RemoveAPI:", bad)
n = 0
js = L.GetPrimAtPath("/World/stl_drone/Physics")
for j in (js.nameChildren if js else []):
    for p in [p for p in j.properties if p.name.startswith("state:")]:
        j.RemoveProperty(p); n += 1
print("удалено сохранённых состояний суставов:", n)

# 2. остатки старых скриптов
w = L.GetPrimAtPath("/World")
for name in ("Drone", "FollowCam", "GtaCam"):
    if name in w.nameChildren: del w.nameChildren[name]; print("удалено: /World/" + name)

# 3. асфальт: видимая поверхность с развёрткой; куб Ground остаётся только для столкновений
st = Usd.Stage.Open(L)
g = UsdGeom.Cube.Get(st, "/World/City/Ground"); g.CreateVisibilityAttr().Set("invisible")
m = UsdGeom.Mesh.Define(st, "/World/City/GroundSurface"); h = SIZE / 2; k = SIZE / TILE
m.CreatePointsAttr([(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0)])
m.CreateFaceVertexCountsAttr([4]); m.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
m.CreateNormalsAttr([(0, 0, 1)] * 4); m.SetNormalsInterpolation("vertex")
m.CreateSubdivisionSchemeAttr("none"); m.CreateExtentAttr([(-h, -h, 0), (h, h, 0)])
UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, "vertex").Set(
    [Gf.Vec2f(0, 0), Gf.Vec2f(k, 0), Gf.Vec2f(k, k), Gf.Vec2f(0, k)])
UsdGeom.Scope.Define(st, "/World/Looks")
mat = UsdShade.Material.Define(st, "/World/Looks/Asphalt")
sh = UsdShade.Shader.Define(st, "/World/Looks/Asphalt/Shader")
sh.SetSourceAsset(Sdf.AssetPath(MDL), "mdl"); sh.SetSourceAssetSubIdentifier("Asphalt", "mdl")
# темнее и матовее стандартного: при ярком солнце сцены асфальт выглядел белым
sh.CreateInput("albedo_brightness", Sdf.ValueTypeNames.Float).Set(0.15)
sh.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.1)
out = sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
for f in (mat.CreateSurfaceOutput, mat.CreateDisplacementOutput, mat.CreateVolumeOutput): f("mdl").ConnectToSource(out)
UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
L.Save()
b = st.GetPrimAtPath("/World/stl_drone/Geometry/base_link"); print("схемы base_link:", list(b.GetAppliedSchemas()))
print("масса корпуса:", b.GetAttribute("physics:mass").Get(), "| повторов асфальта:", k, "x", k, "| mdl:", os.path.exists(os.path.join(os.path.dirname(S), MDL)))
