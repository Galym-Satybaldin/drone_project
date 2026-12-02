"""Headless-диагностика: почему дрон не двигается. Исходные файлы НЕ меняет (работает с временными копиями).
Запуск:  ~/isaacsim62/bin/python ~/drone_project/scripts/diagnose_drone.py
Каждый вариант: 1 с свободного падения, затем 1 с силы 200 Н вверх (вес ~118 Н)."""
import os, shutil, sys, tempfile, traceback
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import carb, numpy as np, omni.timeline, omni.usd
from omni.physx import get_physx_interface, get_physx_simulation_interface
from pxr import Gf, PhysicsSchemaTools, Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils

SCENE = "/home/aybergen/drone_city.usd"
ASSET = os.environ.get("DRONE_ASSET", "/home/aybergen/Downloads/stl_drone_description/urdf/stl_drone/stl_drone.usda")
D, BASE, ROOTJ = "/World/stl_drone", "/World/stl_drone/Geometry/base_link", "/World/stl_drone/Physics/root_joint"
Z0, F_UP = 30.0, 200.0
tmp = tempfile.mkdtemp(prefix="drone_diag_")
out = open("/home/aybergen/drone_project/logs/diagnose_result" + os.environ.get("TAG", "") + ".txt", "w")
def say(*a):
    s = " ".join(str(x) for x in a); out.write(s + "\n"); out.flush(); print("[DIAG]", s, flush=True)

def run(name, variant, articulation=True, joint="keep"):
    path = os.path.join(tmp, name.split()[0] + ".usd"); shutil.copy(SCENE, path)
    ctx = omni.usd.get_context(); ctx.open_stage(path)
    for _ in range(10): app.update()
    st = ctx.get_stage()
    with Usd.EditContext(st, st.GetRootLayer()):
        old = st.GetPrimAtPath("/World/Drone")
        if old: old.SetActive(False)
        p = st.DefinePrim(D, "Xform"); p.GetReferences().AddReference(ASSET)
        if variant: p.GetVariantSets().GetVariantSet("Physics").SetVariantSelection(variant)
        x = UsdGeom.Xformable(p); x.ClearXformOpOrder(); x.AddTranslateOp().Set(Gf.Vec3d(0, 0, Z0))
        b, j = st.GetPrimAtPath(BASE), st.GetPrimAtPath(ROOTJ)
        if not articulation: b.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        if j:
            if joint == "disabled": UsdPhysics.Joint(j).CreateJointEnabledAttr().Set(False)
            if joint == "inactive": j.SetActive(False)
        c = UsdGeom.Cube.Define(st, "/World/TestCube"); c.CreateSizeAttr(0.5)
        c.AddTranslateOp().Set(Gf.Vec3d(0, 6, Z0))
        UsdPhysics.RigidBodyAPI.Apply(c.GetPrim()); UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    for _ in range(5): app.update()
    b = st.GetPrimAtPath(BASE)
    sel = st.GetPrimAtPath(D).GetVariantSets().GetVariantSelection("Physics")
    say("   схемы base_link:", list(b.GetAppliedSchemas()))
    info = f"вариант='{sel}' RigidBody={b.HasAPI(UsdPhysics.RigidBodyAPI)} ArtRoot={b.HasAPI(UsdPhysics.ArticulationRootAPI)}"
    from isaacsim.core.experimental.prims import RigidPrim
    tl = omni.timeline.get_timeline_interface(); tl.play()
    for _ in range(2): app.update()
    sid = UsdUtils.StageCache.Get().GetId(st).ToLongInt(); bid = PhysicsSchemaTools.sdfPathToInt(BASE)
    rb, err = None, ""
    try:
        if b.HasAPI(UsdPhysics.RigidBodyAPI): rb = RigidPrim(BASE)
    except Exception as e: err = f"tensor: {type(e).__name__}: {e}"
    def zc(): return get_physx_interface().get_rigidbody_transformation("/World/TestCube")["position"][2]
    def zd():
        if rb is not None:
            try: return float(rb.get_world_poses()[0].numpy()[0][2])
            except Exception as e: return f"ошибка {e}"
        return "нет тела"
    push = [False]
    def step(dt):
        if push[0] and rb is not None:
            t = get_physx_interface().get_rigidbody_transformation(BASE)
            pos = rb.get_world_poses()[0].numpy()[0]
            get_physx_simulation_interface().apply_force_at_pos(sid, bid, carb.Float3(0, 0, F_UP), carb.Float3(*[float(v) for v in pos]), "Force")
    sub = get_physx_interface().subscribe_physics_step_events(step)
    a, ca = zd(), zc()
    def usdz(): return float(omni.usd.get_world_transform_matrix(b).ExtractTranslation()[2])
    def oldz():
        t = get_physx_interface().get_rigidbody_transformation(BASE)
        return float(t["position"][2]) if t.get("ret_val") else None
    say("   шаг | куб | дрон: tensor | physx | USD")
    for k in range(60):
        if k % 15 == 0: say("  ", k, "|", round(zc(), 3), "|", zd(), "|", oldz(), "|", round(usdz(), 3))
        app.update()
    say("   60 |", round(zc(), 3), "|", zd(), "|", oldz(), "|", round(usdz(), 3))
    z1, c1 = zd(), zc(); old_api = get_physx_interface().get_rigidbody_transformation(BASE).get("ret_val")
    v1 = float(rb.get_velocities()[0].numpy()[0][2]) if rb is not None else None
    push[0] = True
    for _ in range(60): app.update()
    z2 = zd(); v2 = float(rb.get_velocities()[0].numpy()[0][2]) if rb is not None else None
    sub = None; tl.stop()
    for _ in range(3): app.update()
    f = lambda v: f"{v:.3f}" if isinstance(v, float) else str(v)
    fell = isinstance(z1, float) and isinstance(a, float) and a - z1 > .5
    force = v1 is not None and (v2 - v1) > 1.0
    say(f"\n## {name}\n   {info}\n   куб:  z {f(ca)} -> {f(c1)}\n   дрон: z {f(a)} -> {f(z1)} (падение) -> {f(z2)} (сила); vz {v1} -> {v2}"
        f"\n   get_rigidbody_transformation ret_val={old_api} {err}\n   ИТОГ: гравитация={'ДА' if fell else 'НЕТ'}, сила={'ДА' if force else 'НЕТ'}")

try:
    st0 = Usd.Stage.Open(SCENE)
    say("Есть ли /World/stl_drone в сохранённой сцене:", bool(st0.GetPrimAtPath(D)))
    near = sorted((round(float(np.hypot(*p.GetAttribute("xformOp:translate").Get()[:2])), 1), p.GetName())
                  for p in st0.GetPrimAtPath("/World/City").GetChildren() if p.GetName().startswith("Building"))[:3]
    say("Ближайшие к центру здания (м):", near)
    del st0
    from isaacsim.core.simulation_manager import SimulationManager
    say("Движок физики:", SimulationManager.get_active_physics_engine())
    cases = [("A вариант не выбран, как есть", None, True, "keep"),
             ("B physx, как есть", "physx", True, "keep"),
             ("C physx, без ArticulationRootAPI (как в заметках)", "physx", False, "keep"),
             ("D physx, с артикуляцией, root_joint jointEnabled=false", "physx", True, "disabled"),
             ("E physx, с артикуляцией, root_joint неактивен", "physx", True, "inactive"),
             ("F physx, без артикуляции, root_joint неактивен", "physx", False, "inactive")]
    if os.environ.get("CASES"): cases = [c for c in cases if c[0][0] in os.environ["CASES"]]
    for c in cases:
        try: run(*c)
        except Exception: say(f"\n## {c[0]}: СБОЙ\n", traceback.format_exc())
finally:
    out.close(); shutil.rmtree(tmp, ignore_errors=True); app.close()
