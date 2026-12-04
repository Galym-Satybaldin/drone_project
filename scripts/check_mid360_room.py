"""Mid-360 check in a closed 8 x 6 x 3 m box room (headless): every ray must hit a wall, so a full scan has
about 20,000 points (200,000 points/s at 10 Hz). Compares two ways of reading the lidar:
  A) full-scan buffer IsaacCreateRTXLidarScanBuffer, and the per-frame point cloud (NoAccumulator)
  B) the 6.2 generic model output (GMO) of the lidar, as 123tthh/Livox_MID360_IsaacSim reads it
Usage:  <ISAAC_SIM>/bin/python3 scripts/check_mid360_room.py
"""
import json, os, sys
import paths
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
try:
    import numpy as np, omni.usd, omni.timeline
    import omni.replicator.core as rep
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics
    ctx = omni.usd.get_context(); ctx.new_stage(); st = ctx.get_stage()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
    st.SetDefaultPrim(UsdGeom.Xform.Define(st, "/World").GetPrim())
    UsdPhysics.Scene.Define(st, "/World/PhysicsScene")
    sx, sy, sz, w = 8.0, 6.0, 3.0, 0.1
    for name, (pos, size) in {"floor": ((0, 0, -w / 2), (sx, sy, w)), "ceiling": ((0, 0, sz + w / 2), (sx, sy, w)),
                              "xp": ((sx / 2 + w / 2, 0, sz / 2), (w, sy, sz)), "xn": ((-sx / 2 - w / 2, 0, sz / 2), (w, sy, sz)),
                              "yp": ((0, sy / 2 + w / 2, sz / 2), (sx, w, sz)), "yn": ((0, -sy / 2 - w / 2, sz / 2), (sx, w, sz))}.items():
        c = UsdGeom.Cube.Define(st, f"/World/Room/{name}"); c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(Gf.Vec3d(*pos)); c.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdLux.DistantLight.Define(st, "/World/Light").CreateIntensityAttr(1000.0)
    h = UsdGeom.Xform.Define(st, "/World/MID360")
    h.GetPrim().GetReferences().AddReference(os.path.join(paths.PROJECT_ROOT, "assets/third_party/livox_mid360/petal_scan/standalone/Livox_MID360_Petal_Scan.usd"))
    h.AddTranslateOp().Set(Gf.Vec3d(0.4, -0.3, 1.0))
    for _ in range(10): app.update()
    lidar = "/World/MID360/torso_link/mid360_link/mid360_native_approx"
    st.GetPrimAtPath("/World/MID360/torso_link/mid360_imu").SetActive(False)
    rp = rep.create.render_product(lidar, [1, 1])
    annA = rep.AnnotatorRegistry.get_annotator("IsaacCreateRTXLidarScanBuffer")
    annA.attach([rp])
    annF = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloudNoAccumulator")
    annF.attach([rp])
    from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data
    tl = omni.timeline.get_timeline_interface(); tl.play()
    a_counts, b_counts, b_last = [], [], None
    for i in range(300):
        app.update()
        d = annA.get_data()
        pts = d.get("data") if isinstance(d, dict) else d
        if pts is not None and len(pts):
            a_counts.append(len(pts))
        f = annF.get_data(); fp = f.get("data") if isinstance(f, dict) else f
        if fp is not None and len(fp): b_last = (b_last or []) + [len(fp)]
    print("CHECK A (writer annotator) per frame: n", len(a_counts), "median", np.median(a_counts) if a_counts else 0,
          "max", max(a_counts, default=0), flush=True)
    print("CHECK F (per frame) median", np.median(b_last) if b_last else 0, "n", len(b_last or []), flush=True)
    print("CHECK A keys", list(d.keys()) if isinstance(d, dict) else type(d), flush=True)
    if isinstance(d, dict) and "info" in d: print("CHECK A info keys", list(d["info"].keys()) if isinstance(d["info"], dict) else d["info"])
    # B: GMO
    lid = Lidar(lidar, accumulate_outputs=None, aux_output_level="FULL", reset_xform_op_properties=False)
    sen = LidarSensor(lid, annotators=["generic-model-output"])
    last = None
    for i in range(300):
        app.update()
        data, _ = sen.get_data("generic-model-output")
        if data is None: continue
        raw = (data.numpy() if hasattr(data, "numpy") else np.asarray(data)).copy()
        if raw.nbytes < 28: continue
        g = parse_generic_model_output_data(raw)
        if int(g.timestampNs) == last: continue
        last = int(g.timestampNs)
        xyz = np.stack([g.x, g.y, g.z], 1)
        b_counts.append((last, len(xyz), int((np.linalg.norm(xyz, axis=1) > 0.05).sum())))
    print("CHECK B (GMO) scans:", len(b_counts), "first", b_counts[:5], flush=True)
    if len(b_counts) > 2:
        dt = np.diff([x[0] for x in b_counts]) / 1e9
        print("CHECK B scan period s median", float(np.median(dt)), "points median", float(np.median([x[1] for x in b_counts])),
              "valid median", float(np.median([x[2] for x in b_counts])), flush=True)
    tl.stop()
except Exception:
    import traceback; traceback.print_exc()
finally:
    app.close()
