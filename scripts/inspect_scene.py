"""Чтение сцены без запуска Isaac Sim (ничего не меняет)."""
import sys
import paths   # project paths from project.cfg
from pxr import Usd, UsdPhysics, Sdf, UsdGeom
path = sys.argv[1] if len(sys.argv) > 1 else paths.SCENE
L = Sdf.Layer.FindOrOpen(path)
print("=== слой:", path, "defaultPrim:", L.defaultPrim, "subLayers:", list(L.subLayerPaths))
def walk(spec, d=0):
    n = spec.name
    if n.startswith("Building_") and n not in ("Building_0", "Building_1"): return
    info = {k: spec.GetInfo(k) for k in ("references", "payload", "apiSchemas", "variantSelection", "active", "instanceable") if spec.HasInfo(k)}
    print("  " * d + f"{spec.specifier.name if hasattr(spec.specifier,'name') else spec.specifier} {spec.typeName} {spec.path} {info if info else ''}")
    for p in spec.properties:
        if not n.startswith("Building_"):
            v = list(p.targetPathList.GetAddedOrExplicitItems()) if isinstance(p, Sdf.RelationshipSpec) else p.default
            s = str(v); print("  " * d + f"    .{p.name} = {s[:110]}")
    for c in spec.nameChildren: walk(c, d + 1)
for r in L.rootPrims: walk(r)
st = Usd.Stage.Open(path)
print("\n=== собранная сцена: metersPerUnit", UsdGeom.GetStageMetersPerUnit(st), "up", UsdGeom.GetStageUpAxis(st))
for p in st.Traverse():
    if p.IsA(UsdPhysics.Scene): print("PhysicsScene", p.GetPath(), {a.GetName(): a.Get() for a in p.GetAuthoredAttributes()})
    if p.HasAPI(UsdPhysics.ArticulationRootAPI): print("ArticulationRoot", p.GetPath())
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        rb = UsdPhysics.RigidBodyAPI(p)
        print("RigidBody", p.GetPath(), "enabled", rb.GetRigidBodyEnabledAttr().Get(), "kinematic", rb.GetKinematicEnabledAttr().Get(), "simOwner", rb.GetSimulationOwnerRel().GetTargets())
    if p.IsA(UsdPhysics.Joint):
        j = UsdPhysics.Joint(p); print("Joint", p.GetTypeName(), p.GetPath(), "enabled", j.GetJointEnabledAttr().Get(), j.GetBody0Rel().GetTargets(), "->", j.GetBody1Rel().GetTargets())
    if p.HasVariantSets():
        for n in p.GetVariantSets().GetNames(): print("VariantSet", p.GetPath(), n, "=", p.GetVariantSets().GetVariantSelection(n), p.GetVariantSets().GetVariantSet(n).GetVariantNames())
