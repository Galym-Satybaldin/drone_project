"""Offline test of sensor_core.py (no Isaac Sim needed, only python3 + numpy).
    python3 test_sensor_core.py
Builds a fake city (ground + one building), renders the 6 cube cameras and the lidar depth cameras by
ray casting, then checks: 360 stitching, lidar -> 360 image alignment (step 3), distance under the crosshair (step 4)."""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sensor_core as sc  # noqa: E402

CFG = {
    "camera360": {"mount_xyz": (0.05, 0.0, -0.22), "mount_rpy_deg": (0, 0, 0), "face_size": 384,
                  "equirect_width": 1536},
    "lidar": {"mount_xyz": (0.10, 0.0, -0.13), "mount_rpy_deg": (0, 15, 0), "fov_h_deg": 70, "fov_v_deg": 60,
              "res_h_deg": 0.4, "res_v_deg": 0.4, "min_range": 0.3, "max_range": 200, "noise_m": 0.02,
              "face_size": 384},
    "view": {"width": 800, "height": 450, "fov_deg": 75, "stabilize": True, "pano_width": 640},
}
BOX = (np.array([20.0, -10.0, 0.0]), np.array([40.0, 10.0, 50.0]))   # building


def cast(origins, dirs):
    """distance and surface id (1 ground, 2 building, 0 sky) for rays in world frame"""
    n = len(dirs)
    t = np.full(n, np.inf)
    sid = np.zeros(n, int)
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = -origins[..., 2] / dirs[:, 2]
        ok = (tg > 0)
        t[ok], sid[ok] = tg[ok], 1
        lo, hi = BOX
        t1, t2 = (lo - origins) / dirs, (hi - origins) / dirs
        tn, tf = np.nanmax(np.minimum(t1, t2), 1), np.nanmin(np.maximum(t1, t2), 1)
        hb = (tf >= np.maximum(tn, 0)) & (tn > 0) & (tn < t)
    t[hb], sid[hb] = tn[hb], 2
    return t, sid


def color(origins, dirs, t, sid):
    p = origins + dirs * np.where(np.isfinite(t), t, 0)[:, None]
    chk = ((np.floor(p[:, 0] / 2) + np.floor(p[:, 1] / 2) + np.floor(p[:, 2] / 2)) % 2).astype(np.uint32)
    r = np.array([120, 90, 230], np.uint32)[sid]
    g = np.array([170, 90, 60], np.uint32)[sid] + 40 * chk * (sid > 0)
    b = np.array([255, 90, 40], np.uint32)[sid]
    return r | g << 8 | b << 16 | np.uint32(255) << 24


def render_face(T_world_rig, name, size, depth=False):
    k, row, col, _ = None, None, None, None
    f, up, right = sc.face_basis(name)
    j, i = np.meshgrid(np.arange(size) + 0.5, np.arange(size) + 0.5)
    x, y = j / size * 2 - 1, 1 - i / size * 2
    d = f + x.reshape(-1, 1) * right + y.reshape(-1, 1) * up
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    dw = d @ T_world_rig[:3, :3].T
    o = T_world_rig[:3, 3]
    t, sid = cast(o, dw)
    if depth:
        return t.reshape(size, size).astype(np.float32)
    return color(o, dw, t, sid).reshape(size, size)


def main():
    pipe = sc.OperatorPipeline(CFG)
    T_world_base = sc.make_T((0, 0, 30), (4, 3, 20))           # drone at 30 m, small roll/pitch, heading 20 deg left
    T_world_cam = T_world_base @ pipe.T_base_cam
    T_world_lid = T_world_base @ pipe.T_base_lidar
    S = CFG["camera360"]["face_size"]
    faces = [render_face(T_world_cam, n, S) for n in sc.FACE_NAMES]
    lut = sc.cube_to_equirect_lut(S, pipe.equi)
    t0 = time.time()
    equi = np.stack(faces).reshape(-1)[lut]
    t_stitch = time.time() - t0
    # 1) stitching: equirect pixel colour = colour of a ray cast straight from the camera in that direction
    d = pipe.equi.pixel_dirs().reshape(-1, 3)
    pick = np.random.default_rng(1).choice(len(d), 20000, replace=False)
    dw = d[pick] @ T_world_cam[:3, :3].T
    t, sid = cast(T_world_cam[:3, 3], dw)
    red = equi.reshape(-1)[pick] & 0xFF                    # red channel tells the surface: sky 120, ground 90, building 230
    ok1 = np.mean(np.select([red == 120, red == 90, red == 230], [0, 1, 2], -1) == sid)
    print(f"1) 360 stitching: {100 * ok1:.1f}% of pixels show the right surface (>= 97% expected), {1000 * t_stitch:.0f} ms")

    sim = sc.DepthLidarSim(pipe.lidar, CFG["lidar"]["face_size"])
    print(f"   lidar uses depth faces {sim.faces}, {len(pipe.lidar.beams)} beams")
    depth = [render_face(T_world_lid, n, sim.size, depth=True) for n in sim.faces]
    pts = sim.points(depth)

    # 2) STEP 3 alignment: each lidar point, put into the 360 image, must land on the same surface
    def agreement(T_cam_lidar):
        pc = sc.apply_T(T_cam_lidar, pts)
        pw = sc.apply_T(T_world_lid, pts)
        _, sid_l = cast(T_world_lid[:3, 3], (pw - T_world_lid[:3, 3]) / np.linalg.norm(pw - T_world_lid[:3, 3], axis=1, keepdims=True))
        idx = pipe.equi.dir_to_index(pc)
        dirs = pipe.equi.pixel_dirs().reshape(-1, 3)[idx] @ T_world_cam[:3, :3].T
        _, sid_c = cast(T_world_cam[:3, 3], dirs)
        return np.mean(sid_l == sid_c)
    a_ok = agreement(pipe.T_cam_lidar_true)
    a_bad = agreement(pipe.T_cam_lidar_true @ sc.make_T((0, 0, 0), (0, 0, 3)))
    print(f"2) lidar -> 360 image: {100 * a_ok:.2f}% of lidar points on the right surface with correct calibration, "
          f"{100 * a_bad:.2f}% with 3 deg yaw error")

    # 3) STEP 4: lock a point on the building wall, the crosshair distance must equal the true distance
    errs = []
    for target in ([20.0, 3.0, 15.0], [20.0, -2.0, 40.0], [12.0, 2.0, 0.0], [60.0, 25.0, 0.0]):
        target = np.array(target)
        pipe.locked = target
        t0 = time.time()
        view, pano, out = pipe.process(equi, pts, T_world_base)
        t_proc = time.time() - t0
        ray = target - T_world_cam[:3, 3]
        true = cast(T_world_cam[:3, 3], (ray / np.linalg.norm(ray))[None])[0][0]   # what the camera really sees there
        got = out["hit"]["dist"] if out["hit"] else float("nan")
        if out["in_lidar_fov"]:
            errs.append(abs(got - true))
        print(f"3) aim at {target}: lidar distance {got:.2f} m, true {true:.2f} m"
              f"{'' if out['in_lidar_fov'] else ' (outside lidar view, no distance expected)'}, "
              f"bearing {out['bearing_deg']:+.1f}, elev {out['elev_deg']:+.1f}, process {1000 * t_proc:.0f} ms")
    pipe.locked = None
    pipe.look(150, 0)                                          # look backwards: outside the lidar field of view
    view, pano, out = pipe.process(equi, pts, T_world_base)
    print(f"   looking back: hit={out['hit']}, in lidar fov={out['in_lidar_fov']} (both expected None/False)")

    # 4) rotations / quaternions
    for n in sc.FACE_NAMES:
        R = sc.face_R_usd(n)
        q = sc.quat_from_R(R)
        assert np.allclose(sc.R_from_quat(*q), R), n
        assert np.allclose(R @ [0, 0, -1], sc.FACES[n][0]), n
    u, v = pipe.equi.dir_to_uv(np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]))
    assert np.allclose(u, [768, 384, u[2]]) and np.allclose(v[:2], [384, 384]) and v[2] == 0
    print("4) rotations, quaternions, equirect axes: OK")

    ok = ok1 > 0.97 and a_ok > 0.97 and a_bad < a_ok and len(errs) >= 2 and max(errs) < 0.3 and out["hit"] is None
    try:
        from PIL import Image
        here = os.path.dirname(os.path.abspath(__file__))
        pipe.look(0, -12)
        view, pano, _ = pipe.process(equi, pts, T_world_base)
        Image.fromarray(view).save(os.path.join(here, "test_view.png"))
        Image.fromarray(pano).save(os.path.join(here, "test_pano.png"))
        print("   pictures: test_view.png, test_pano.png")
    except ImportError:
        pass
    print("ALL OK" if ok else "SOMETHING FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
