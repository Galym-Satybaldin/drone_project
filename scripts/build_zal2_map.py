"""Builds the second map: the scanned hall "zal2" (Mid-360 point cloud, LAS) -> mesh -> USD with a collider.

Source: zal2_test.las from the release "LAS 26.11.2026" of Andrey-Arsen/go2-mid360-insta360-mapping (MIT)
(a Go2 drive in a hall: GLIM + DUFOMap, people removed; 6.5 M coloured points, 13.4 x 10.3 x 4.1 m).
The LAS is NOT in git (169 MB). Download it outside the project, e.g.:
    gh release download las-2026-11-26 -R Andrey-Arsen/go2-mid360-insta360-mapping -p zal2_test.las -D ~/ref/zal2
Run with a Python that has open3d, laspy, scipy and usd-core (NOT Isaac Sim's python), e.g. a venv outside the project:
    python3 -m venv ~/ref/venv && ~/ref/venv/bin/pip install open3d "laspy[lazrs]" scipy usd-core
    ~/ref/venv/bin/python scripts/build_zal2_map.py ~/ref/zal2/zal2_test.las

Mesh settings = the friend's build_mesh.py / mesh_to_usd.py defaults: voxel 0.01 m, statistical outlier removal (20, 2.0),
normals radius 0.10 m (max 60 neighbours), floor holes filled, Poisson depth 10, surface kept only within 0.05 m of the
points, pieces under 200 triangles removed, Taubin smoothing 10, then simplified to 500,000 triangles.
Their pipeline knows the sensor position of every point (normals turned to the sensor); the LAS does not, so the normals
are turned towards the middle of the hall (right for floor, walls and ceiling; objects in the room can get some wrong).

Writes into assets/maps/zal2/:
    zal2_mesh.usdc   the mesh (vertex colours shown as emission, like the friend's mesh_to_usd.py), triangle-mesh collider
    zal2.usda        the scene: drone_city.usd as a sub-layer with the city switched off, the hall, a room light,
                     and the drone moved to the safest spot (the most room around it), 2 m above the floor
    map.json         numbers: size, floor shift, spawn point, clearance (how tight the hall is for a 2.44 m wingspan)
"""
import json
import os
import sys
import time

import laspy
import numpy as np
import open3d as o3d
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt
from scipy.ndimage import binary_closing, binary_fill_holes, distance_transform_edt
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paths  # noqa: E402

LAS = sys.argv[1]
OUT = os.path.join(paths.PROJECT_ROOT, "assets", "maps", "zal2")
VOXEL, NORMAL_R, DEPTH, KEEP, TAUBIN, TRIANGLES = 0.01, 0.10, 10, 0.05, 10, 500_000
SPAN, HOVER_Z = 2.44, 2.0          # [M] VT240 wingspan; spawn height of the drone body above the floor (as in the city)
t_start = time.time()


def log(*a):
    print(f"[{time.time() - t_start:6.0f} s]", *a, flush=True)


# ---------------------------------------------------------------- 1. points
las = laspy.read(LAS)
xyz = np.c_[np.asarray(las.x), np.asarray(las.y), np.asarray(las.z)]
rgb = np.c_[np.asarray(las.red), np.asarray(las.green), np.asarray(las.blue)].astype(np.float64)
rgb /= 65535.0 if rgb.max() > 255 else 255.0
log(f"LAS: {len(xyz):,} points, size {np.round(xyz.max(0) - xyz.min(0), 2)} m")
pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
pcd.colors = o3d.utility.Vector3dVector(rgb)
pcd = pcd.voxel_down_sample(VOXEL)
# ---------------------------------------------------------------- 2. floor = the LOWEST strong flat level, ceiling = the HIGHEST
# Found BEFORE the outlier removal: the floor seen at a grazing angle is sparse, and the removal drops ~70 % of it.
# Not simply the most common level: zal2 looks like a stepped hall (flat levels at -0.30, +0.17, +0.45 m ..., each 20-33 m2).
probe = pcd.voxel_down_sample(0.03)
probe.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=NORMAL_R, max_nn=60))
Pp, Np = np.asarray(probe.points), np.asarray(probe.normals)
z = Pp[np.abs(Np[:, 2]) > 0.9, 2]
hist, edges = np.histogram(z, bins=np.arange(z.min(), z.max() + 0.05, 0.05))
def level(order):
    """First 5 cm bin (from the bottom or the top) with at least 20 % of the points of the busiest flat level
    in the same half of the room."""
    half = edges[:-1] < np.median(Pp[:, 2]) if order == "low" else edges[:-1] >= np.median(Pp[:, 2])
    ref = hist[half].max()
    idx = np.flatnonzero(half & (hist >= 0.2 * ref))
    k = idx.min() if order == "low" else idx.max()
    lv = edges[k] + 0.025
    return float(np.median(z[np.abs(z - lv) < 0.04]))
floor_z, ceiling_z = level("low"), level("high")
log(f"floor at z {floor_z:.3f}, ceiling at z {ceiling_z:.3f} -> room height {ceiling_z - floor_z:.2f} m")
kept, idx = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
gone = np.setdiff1d(np.arange(len(pcd.points)), np.asarray(idx))
back = gone[np.abs(np.asarray(pcd.points)[gone, 2] - floor_z) < 0.04]          # floor points: keep them
pcd = kept + pcd.select_by_index(back.tolist())
log(f"voxel {VOXEL} m + outliers removed: {len(pcd.points):,} points ({len(back):,} floor points kept)")
pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=NORMAL_R, max_nn=60))
P = np.asarray(pcd.points)
lo, hi = P.min(0), P.max(0)
centre = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, np.percentile(P[:, 2], 50)])
pcd.orient_normals_towards_camera_location(centre)
N = np.asarray(pcd.normals)
flat = np.abs(N[:, 2]) > 0.9

# fill floor holes (a dog-mounted Mid-360 sees little floor near it): empty 5 cm cells surrounded by seen floor,
# and the whole inside of the walls (the friend's floor_under_path idea, without the robot path we do not have)
cell = 0.05
on_floor = flat & (np.abs(P[:, 2] - floor_z) < 0.05)
g_lo = lo[:2]
shape = tuple(np.ceil((hi[:2] - g_lo) / cell).astype(int) + 1)
def cells(xy):
    ij = np.floor((xy - g_lo) / cell).astype(int)
    return np.clip(ij[:, 0], 0, shape[0] - 1), np.clip(ij[:, 1], 0, shape[1] - 1)
seen = np.zeros(shape, bool)
seen[cells(P[on_floor, :2])] = True
walls = np.zeros(shape, bool)
band = (P[:, 2] > floor_z + 0.3) & (P[:, 2] < floor_z + 2.0)     # walls / furniture (not the ceiling beams at ~3 m)
walls[cells(P[band, :2])] = True
inside = binary_fill_holes(binary_closing(seen | walls, iterations=4))
holes = inside & ~seen & ~walls
sub = (np.arange(round(cell / VOXEL)) + 0.5) * VOXEL
off = np.stack(np.meshgrid(sub, sub, indexing="ij"), -1).reshape(-1, 2)
fill_xy = (np.argwhere(holes)[:, None, :] * cell + g_lo + off[None]).reshape(-1, 2)
fill = np.c_[fill_xy, np.full(len(fill_xy), floor_z)]
grey = np.median(np.asarray(pcd.colors)[on_floor], axis=0)
patch = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(fill))
patch.normals = o3d.utility.Vector3dVector(np.tile([0.0, 0.0, 1.0], (len(fill), 1)))
patch.colors = o3d.utility.Vector3dVector(np.tile(grey, (len(fill), 1)))
log(f"floor holes filled: {holes.sum() * cell * cell:.1f} m2 (seen floor {seen.sum() * cell * cell:.1f} m2)")
pcd += patch

# ---------------------------------------------------------------- 3. mesh
mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=DEPTH)
log(f"Poisson depth {DEPTH}: {len(mesh.triangles):,} triangles")
pts_all = np.asarray(pcd.points)
far = cKDTree(pts_all).query(np.asarray(mesh.vertices), workers=-1)[0] > KEEP
mesh.remove_vertices_by_mask(far)
bb = pcd.get_axis_aligned_bounding_box()
mesh = mesh.crop(o3d.geometry.AxisAlignedBoundingBox(bb.min_bound - 0.05, bb.max_bound + 0.05))
clusters, sizes, _ = mesh.cluster_connected_triangles()
sizes = np.asarray(sizes)
mesh.remove_triangles_by_mask(sizes[np.asarray(clusters)] < 200)
mesh.remove_unreferenced_vertices()
mesh = mesh.filter_smooth_taubin(number_of_iterations=TAUBIN)
log(f"kept within {KEEP} m of the points, small pieces removed, Taubin {TAUBIN}: {len(mesh.triangles):,} triangles")
if len(mesh.triangles) > TRIANGLES:
    mesh = mesh.simplify_quadric_decimation(TRIANGLES)
mesh.remove_degenerate_triangles()
mesh.remove_unreferenced_vertices()
mesh.compute_vertex_normals()
V = np.asarray(mesh.vertices) - np.array([0.0, 0.0, floor_z])      # floor at z = 0
F = np.asarray(mesh.triangles)
C = np.clip(np.asarray(mesh.vertex_colors), 0, 1)
log(f"simplified: {len(F):,} triangles, {len(V):,} vertices")

# ---------------------------------------------------------------- 4. safest spawn point (most room around, at drone height)
occ = np.zeros(shape, bool)
body = (P[:, 2] > floor_z + HOVER_Z - 1.2) & (P[:, 2] < floor_z + HOVER_Z + 0.8)    # 0.8 .. 2.8 m above the floor
occ[cells(P[body, :2])] = True
free = inside & ~occ
clear = distance_transform_edt(~occ) * cell                  # metres to the nearest obstacle at drone height
i, j = np.unravel_index(np.argmax(np.where(free, clear, 0.0)), clear.shape)
spawn = np.array([g_lo[0] + (i + 0.5) * cell, g_lo[1] + (j + 0.5) * cell, HOVER_Z])
r = float(clear[i, j])
# room to fly straight along X and Y from the spawn point at drone height (distance to the first obstacle)
def run(di, dj):
    k = 0
    while 0 <= i + k * di < shape[0] and 0 <= j + k * dj < shape[1] and free[i + k * di, j + k * dj]:
        k += 1
    return round(k * cell, 2)
runs = {"+x": run(1, 0), "-x": run(-1, 0), "+y": run(0, 1), "-y": run(0, -1)}
log(f"spawn {np.round(spawn, 2)} m: nearest obstacle {r:.2f} m (half wingspan {SPAN / 2:.2f} m), free run {runs}")

# top view for people: grey = seen floor, white = obstacles at drone height, green = spawn + wingspan circle
try:
    from PIL import Image, ImageDraw
    img = np.zeros(shape + (3,), np.uint8)
    img[seen] = (90, 90, 90)
    img[holes] = (45, 45, 60)
    img[occ & inside] = (235, 235, 235)
    im = Image.fromarray(np.flipud(img.transpose(1, 0, 2))).resize((shape[0] * 4, shape[1] * 4), Image.NEAREST)
    dr = ImageDraw.Draw(im)
    cx, cy = (i + 0.5) * 4, (shape[1] - j - 0.5) * 4
    rr = SPAN / 2 / cell * 4
    dr.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], outline=(60, 220, 60), width=2)
    dr.line([cx, cy, cx + 0.6 / cell * 4, cy], fill=(255, 80, 80), width=3)       # nose direction (+X)
    top = paths.log("zal2")
    os.makedirs(top, exist_ok=True)
    im.save(os.path.join(top, "top_view.png"))
except ImportError:
    pass

# ---------------------------------------------------------------- 5. USD
os.makedirs(OUT, exist_ok=True)
asset = os.path.join(OUT, "zal2_mesh.usdc")
st = Usd.Stage.CreateNew(asset)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
root = UsdGeom.Xform.Define(st, "/Zal2")
st.SetDefaultPrim(root.GetPrim())
geo = UsdGeom.Mesh.Define(st, "/Zal2/mesh")
geo.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(V.astype(np.float32)))
geo.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32)))
geo.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(F.astype(np.int32).ravel()))
geo.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(mesh.vertex_normals).astype(np.float32)))
geo.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
geo.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
lin = np.where(C <= 0.04045, C / 12.92, ((C + 0.055) / 1.055) ** 2.4)          # sRGB -> linear
geo.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex).Set(Vt.Vec3fArray.FromNumpy(lin.astype(np.float32)))
geo.CreateDoubleSidedAttr(True)
geo.CreateExtentAttr([Gf.Vec3f(*V.min(0).tolist()), Gf.Vec3f(*V.max(0).tolist())])
UsdPhysics.CollisionAPI.Apply(geo.GetPrim())
UsdPhysics.MeshCollisionAPI.Apply(geo.GetPrim()).CreateApproximationAttr("none")   # exact triangles, static
# colour = the scan's vertex colours as the SURFACE colour (diffuse), no shine. Not as emission: the RTX renderer
# ignores a primvar emission (the hall was drawn black), and the RTX lidar needs a bright surface to get returns.
mat = UsdShade.Material.Define(st, "/Zal2/Looks/VertexColor")
rd = UsdShade.Shader.Define(st, "/Zal2/Looks/VertexColor/displayColor")
rd.CreateIdAttr("UsdPrimvarReader_float3")
rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
out = rd.CreateOutput("result", Sdf.ValueTypeNames.Float3)
sf = UsdShade.Shader.Define(st, "/Zal2/Looks/VertexColor/surface")
sf.CreateIdAttr("UsdPreviewSurface")
sf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(out)
sf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
sf.CreateInput("specularColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
sf.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(1)
mat.CreateSurfaceOutput().ConnectToSource(sf.CreateOutput("surface", Sdf.ValueTypeNames.Token))
UsdShade.MaterialBindingAPI.Apply(geo.GetPrim()).Bind(mat)
root.GetPrim().SetCustomDataByKey("source", "zal2_test.las, Andrey-Arsen/go2-mid360-insta360-mapping release las-2026-11-26 (MIT)")
st.GetRootLayer().Save()

# the scene: the city scene as a base layer (drone, physics, light, render settings), city off, hall on, drone moved
city = Usd.Stage.Open(paths.SCENE)
drone = city.GetPrimAtPath("/World/stl_drone")
d_t = np.array(drone.GetAttribute("xformOp:translate").Get())
b_w = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(city.GetPrimAtPath("/World/stl_drone/Geometry/base_link")).ExtractTranslation())
scene_path = os.path.join(OUT, "zal2.usda")
if os.path.exists(scene_path):
    os.remove(scene_path)
sc = Usd.Stage.CreateNew(scene_path)
sc.GetRootLayer().subLayerPaths.append(os.path.relpath(paths.SCENE, OUT))
# Stage settings are NOT taken from a sub-layer: copy them (without them Isaac Sim uses Y up and 1 unit = 1 cm,
# so gravity pulls the drone sideways at 981 "units"/s2)
city_layer = Sdf.Layer.FindOrOpen(paths.SCENE)       # keep the layer alive while reading it
city_info = city_layer.pseudoRoot
for key in city_info.ListInfoKeys():
    if key in ("upAxis", "metersPerUnit", "kilogramsPerUnit", "timeCodesPerSecond", "startTimeCode", "endTimeCode"):
        sc.SetMetadata(key, city_info.GetInfo(key))
sc.SetDefaultPrim(sc.GetPrimAtPath("/World"))
sc.OverridePrim("/World/City").SetActive(False)
# /World in drone_city.usd is moved (translate -62, 0, 0): undo that, so the hall sits at the world origin,
# where its points (and the spawn point) are
W_inv = UsdGeom.XformCache().GetLocalToWorldTransform(city.GetPrimAtPath("/World")).GetInverse()
hall = UsdGeom.Xform.Define(sc, "/World/Zal2")
hall.AddTransformOp().Set(W_inv)
hall.GetPrim().GetReferences().AddReference("./zal2_mesh.usdc")
new_t = d_t + (spawn - b_w)                       # puts base_link exactly at the spawn point
sc.OverridePrim("/World/stl_drone").CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(*new_t.tolist()))
light = UsdLux.SphereLight.Define(sc, "/World/RoomLight")
light.CreateIntensityAttr(30000.0)
light.CreateRadiusAttr(0.3)
UsdGeom.Xformable(light).AddTranslateOp().Set(W_inv.Transform(Gf.Vec3d(float(spawn[0]), float(spawn[1]), ceiling_z - floor_z - 0.6)))
sc.GetRootLayer().Save()

info = dict(source="zal2_test.las (LAS 26.11.2026 release, Andrey-Arsen/go2-mid360-insta360-mapping, MIT)",
            las_points=int(len(xyz)), cloud_points_after_voxel=int(len(P)), floor_shift_m=round(-floor_z, 4),
            room_height_m=round(ceiling_z - floor_z, 2), size_m=np.round(V.max(0) - V.min(0), 2).tolist(),
            bounds_m=[np.round(V.min(0), 2).tolist(), np.round(V.max(0), 2).tolist()],
            floor_filled_m2=round(float(holes.sum() * cell * cell), 2), triangles=int(len(F)), vertices=int(len(V)),
            spawn_base_link_m=np.round(spawn, 3).tolist(), spawn_heading_deg=0.0,
            spawn_clearance_m=round(r, 2), half_wingspan_m=SPAN / 2, free_run_from_spawn_m=runs,
            mesh_settings=dict(voxel=VOXEL, normal_radius=NORMAL_R, poisson_depth=DEPTH, keep_dist=KEEP, taubin=TAUBIN,
                               triangles=TRIANGLES), build_time_s=round(time.time() - t_start))
json.dump(info, open(os.path.join(OUT, "map.json"), "w"), indent=1)
log("saved", asset, f"({os.path.getsize(asset) / 1e6:.1f} MB),", scene_path)
print(json.dumps(info, indent=1))
