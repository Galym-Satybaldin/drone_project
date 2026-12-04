"""Builds assets/sensor_horn/insta360_x5.usd from the Insta360 X5 STL of the go2-mid360-insta360-mapping project (MIT).
Run once (no simulator needed):
    scripts/usdpy.sh scripts/build_horn_assets.py <folder of the go2-mid360-insta360-mapping clone>

The STL is in millimetres. The URDF of that project places it in the camera frame "insta360_link"
(centre between the two lenses, X = front lens, Z = up) with  xyz (0.043979, 0.000018, -0.152187), yaw 90 deg.
We bake this into the mesh, so the USD origin = the lens centre and X = the front lens.
The Mid-360 lidar needs no conversion: its Isaac asset (assets/third_party/livox_mid360) has its own CAD model.
"""
import os
import struct
import sys

import numpy as np
import paths
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

SRC = os.path.join(sys.argv[1], "robot", "go2_sensor_mount", "meshes", "insta360_x5.stl")
OUT = os.path.join(paths.PROJECT_ROOT, "assets", "sensor_horn", "insta360_x5.usd")


def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(np.float64)          # (n, 3 corners, xyz)


tri = read_stl(SRC) * 0.001                     # mm -> m
c, s = 0.0, 1.0                                 # yaw 90 deg
R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
tri = tri @ R.T + np.array([0.043979, 0.000018, -0.152187])

# weld equal corners, so the mesh shades smoothly and is small
pts, idx = np.unique(np.round(tri.reshape(-1, 3), 6), axis=0, return_inverse=True)
st = Usd.Stage.CreateNew(OUT)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
root = UsdGeom.Xform.Define(st, "/Insta360X5")
st.SetDefaultPrim(root.GetPrim())
m = UsdGeom.Mesh.Define(st, "/Insta360X5/body")
m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts.tolist()]))
m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(tri)))
m.CreateFaceVertexIndicesAttr(Vt.IntArray(idx.reshape(-1).tolist()))
m.CreateSubdivisionSchemeAttr("none")
m.CreateDisplayColorAttr([Gf.Vec3f(0.08, 0.08, 0.09)])
lo, hi = pts.min(0), pts.max(0)
root.GetPrim().SetCustomDataByKey("source", "go2-mid360-insta360-mapping (MIT), robot/go2_sensor_mount/meshes/insta360_x5.stl")
st.GetRootLayer().Save()
print(f"saved {OUT}: {len(tri)} triangles, {len(pts)} points, size {np.round((hi - lo) * 1000, 1)} mm, "
      f"centre {np.round((hi + lo) / 2 * 1000, 1)} mm from the lens centre")
