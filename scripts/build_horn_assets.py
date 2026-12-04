"""Builds assets/sensor_horn/insta360_x5.usd and mid360.usd from the STL files of the go2-mid360-insta360-mapping project (MIT).
Run once (no simulator needed):
    scripts/usdpy.sh scripts/build_horn_assets.py <folder of the go2-mid360-insta360-mapping clone>

The STL is in millimetres. The URDF of that project places it in the camera frame "insta360_link"
(centre between the two lenses, X = front lens, Z = up) with  xyz (0.043979, 0.000018, -0.152187), yaw 90 deg.
We bake this into the mesh, so the USD origin = the lens centre and X = the front lens.
Mid-360: frame "mid360_link" = the point cloud origin (47 mm above the bottom, X away from the cable, Z up),
xyz (-0.045612, 0.000109, 0.018906), yaw -90 deg. (The CAD inside the Isaac lidar asset lies on its side, so it is hidden.)
"""
import os
import struct
import sys

import numpy as np
import paths
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

MESHES = os.path.join(sys.argv[1], "robot", "go2_sensor_mount", "meshes")
OUT = os.path.join(paths.PROJECT_ROOT, "assets", "sensor_horn")
PARTS = {   # name: (STL, yaw deg, offset m, colour, what the origin is)
    "insta360_x5": ("insta360_x5.stl", 90.0, (0.043979, 0.000018, -0.152187), (0.08, 0.08, 0.09), "the lens centre"),
    "mid360": ("mid360.stl", -90.0, (-0.045612, 0.000109, 0.018906), (0.18, 0.18, 0.20), "the point cloud origin"),
}


def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(np.float64)          # (n, 3 corners, xyz)


def build(name, stl, yaw, offset, colour, origin):
    tri = read_stl(os.path.join(MESHES, stl)) * 0.001          # mm -> m
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    tri = tri @ R.T + np.array(offset)
    # weld equal corners, so the mesh is small
    pts, idx = np.unique(np.round(tri.reshape(-1, 3), 6), axis=0, return_inverse=True)
    path = os.path.join(OUT, name + ".usd")
    st = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    root = UsdGeom.Xform.Define(st, "/" + name)
    st.SetDefaultPrim(root.GetPrim())
    m = UsdGeom.Mesh.Define(st, f"/{name}/body")
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts.tolist()]))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(tri)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray(idx.reshape(-1).tolist()))
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
    root.GetPrim().SetCustomDataByKey("source", f"go2-mid360-insta360-mapping (MIT), robot/go2_sensor_mount/meshes/{stl}")
    st.GetRootLayer().Save()
    lo, hi = pts.min(0), pts.max(0)
    print(f"saved {path}: {len(tri)} triangles, size {np.round((hi - lo) * 1000, 1)} mm, "
          f"from {np.round(lo * 1000, 1)} to {np.round(hi * 1000, 1)} mm around {origin}")


for name, part in PARTS.items():
    build(name, *part)
