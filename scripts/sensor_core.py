"""Operator view core: 360 camera (equirectangular image, like Insta360) + lidar, aligned to each other.

Pure numpy. No Isaac Sim imports, so the same code can run later on the Jetson (ROS 2 node):
  - sim side (Isaac Sim only):   stitch()        6 cube cameras -> equirectangular 360 image
                                 lidar_points()  depth cameras  -> lidar point cloud
  - real side (sim AND Jetson):  OperatorPipeline.process(equirect, lidar points, drone pose)
                                 -> operator picture with crosshair + distance under the crosshair

Frames (all of them): X = forward, Y = left, Z = up (ROS REP-103).
Mount angles rpy_deg = (roll, pitch, yaw) in degrees, R = Rz(yaw) * Ry(pitch) * Rx(roll).
  pitch > 0 = nose DOWN, yaw > 0 = turned LEFT (ROS convention).
Equirectangular image: centre column = camera forward (+X), left half = left side, top row = straight up.

STEP 3 (alignment) = the matrix T_cam_lidar: lidar point -> 360 camera frame -> pixel.
STEP 4 (operator)  = OperatorPipeline: pan/zoom view, crosshair, lidar distance under the crosshair.
"""
import json
import math

import numpy as np

# ===================================================================== rotations / transforms


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_rpy(rpy_deg):
    r, p, y = (math.radians(v) for v in rpy_deg)
    return Rz(y) @ Ry(p) @ Rx(r)


def make_T(xyz=(0, 0, 0), rpy_deg=(0, 0, 0), R=None):
    T = np.eye(4)
    T[:3, :3] = rot_rpy(rpy_deg) if R is None else R
    T[:3, 3] = xyz
    return T


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def apply_T(T, pts):
    """pts (N,3) -> (N,3)"""
    return pts @ T[:3, :3].T + T[:3, 3]


def quat_from_R(R):
    """Rotation matrix -> quaternion (w, x, y, z)."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def R_from_quat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def az_el_to_dir(az, el):
    """radians (az > 0 = left, el > 0 = up) -> unit vectors (..., 3)"""
    ce = np.cos(el)
    return np.stack([ce * np.cos(az), ce * np.sin(az), np.sin(el)], axis=-1)


def dir_to_az_el(d):
    d = np.asarray(d, dtype=float)
    return np.arctan2(d[..., 1], d[..., 0]), np.arctan2(d[..., 2], np.hypot(d[..., 0], d[..., 1]))


# ===================================================================== 360 image (equirectangular)


class Equirect:
    """Pixel <-> direction for an equirectangular 360 image of width W, height H = W / 2."""

    def __init__(self, width, height=None):
        self.W, self.H = int(width), int(height or width // 2)

    def dir_to_uv(self, d):
        """directions (...,3) in camera frame -> continuous pixel coords (u = column, v = row)"""
        az, el = dir_to_az_el(d)
        return (0.5 - az / (2 * math.pi)) * self.W, (0.5 - el / math.pi) * self.H

    def dir_to_index(self, d):
        u, v = self.dir_to_uv(d)
        u = np.floor(u).astype(np.int64) % self.W
        v = np.clip(np.floor(v).astype(np.int64), 0, self.H - 1)
        return v * self.W + u

    def uv_to_dir(self, u, v):
        az = (0.5 - np.asarray(u, float) / self.W) * 2 * math.pi
        el = (0.5 - np.asarray(v, float) / self.H) * math.pi
        return az_el_to_dir(az, el)

    def pixel_dirs(self):
        """direction of the centre of every pixel, (H, W, 3)"""
        u, v = np.meshgrid(np.arange(self.W) + 0.5, np.arange(self.H) + 0.5)
        return self.uv_to_dir(u, v)


# ===================================================================== cube cameras (simulation only)

# 6 pinhole cameras with 90 deg field of view = the 360 camera in the simulator.
# (forward direction, image-up direction) in the rig frame
FACES = {
    "front": ((1, 0, 0), (0, 0, 1)),
    "left": ((0, 1, 0), (0, 0, 1)),
    "back": ((-1, 0, 0), (0, 0, 1)),
    "right": ((0, -1, 0), (0, 0, 1)),
    "up": ((0, 0, 1), (-1, 0, 0)),
    "down": ((0, 0, -1), (1, 0, 0)),
}
FACE_NAMES = tuple(FACES)


def face_basis(name):
    f, up = (np.array(v, float) for v in FACES[name])
    return f, up, np.cross(f, up)          # forward, image up, image right


def face_R_usd(name):
    """Rotation rig -> USD camera prim (USD camera looks along its -Z, image up = +Y, image right = +X)."""
    f, up, right = face_basis(name)
    return np.stack([right, up, -f], axis=1)


def dirs_to_cube(dirs, size, names=FACE_NAMES):
    """directions (N,3) -> (face number in `names`, pixel row, pixel col, direction of that pixel centre)."""
    dirs = np.asarray(dirs, float).reshape(-1, 3)
    bases = [face_basis(n) for n in names]
    F = np.stack([b[0] for b in bases])                     # (k,3)
    k = np.argmax(dirs @ F.T, axis=1)
    f, up, right = (np.stack([b[i] for b in bases])[k] for i in range(3))
    z = np.sum(dirs * f, 1)
    x = np.sum(dirs * right, 1) / z
    y = np.sum(dirs * up, 1) / z
    col = np.clip(np.floor((x + 1) / 2 * size).astype(np.int64), 0, size - 1)
    row = np.clip(np.floor((1 - y) / 2 * size).astype(np.int64), 0, size - 1)
    xc = (col + 0.5) / size * 2 - 1
    yc = 1 - (row + 0.5) / size * 2
    pd = f + xc[:, None] * right + yc[:, None] * up
    return k, row, col, pd / np.linalg.norm(pd, axis=1, keepdims=True)


def cube_to_equirect_lut(size, equi):
    """For every 360 pixel: index into the stacked 6 faces (6*size*size)."""
    k, row, col, _ = dirs_to_cube(equi.pixel_dirs().reshape(-1, 3), size)
    return (k * size * size + row * size + col).astype(np.int64).reshape(equi.H, equi.W)


def rgba_to_u32(img):
    """(H,W,4) uint8 -> (H,W) uint32 view (fast copying of whole pixels)."""
    img = np.ascontiguousarray(img[..., :4], dtype=np.uint8)
    return img.view(np.uint32).reshape(img.shape[:2])


def u32_to_rgba(img32):
    img32 = np.ascontiguousarray(img32, dtype=np.uint32)
    return img32.view(np.uint8).reshape(img32.shape + (4,))


def rgba32(r, g, b, a=255):
    return np.uint32(int(r) | int(g) << 8 | int(b) << 16 | int(a) << 24)


# ===================================================================== lidar


class LidarModel:
    """Simple directional lidar: a grid of beams over fov_h x fov_v (degrees) around its +X axis."""

    def __init__(self, fov_h=70.0, fov_v=60.0, res_h=0.4, res_v=0.4, min_range=0.3, max_range=200.0, noise=0.02):
        self.fov_h, self.fov_v, self.res_h, self.res_v = fov_h, fov_v, res_h, res_v
        self.min_range, self.max_range, self.noise = min_range, max_range, noise
        az = np.radians(np.arange(-fov_h / 2, fov_h / 2 + 1e-9, res_h))
        el = np.radians(np.arange(-fov_v / 2, fov_v / 2 + 1e-9, res_v))
        A, E = np.meshgrid(az, el)
        self.beams = az_el_to_dir(A.ravel(), E.ravel())

    def in_fov(self, d):
        az, el = dir_to_az_el(d)
        return (np.abs(np.degrees(az)) <= self.fov_h / 2 + 1e-6) & (np.abs(np.degrees(el)) <= self.fov_v / 2 + 1e-6)

    def outline(self, n=60):
        """directions on the edge of the field of view (lidar frame)"""
        h, v = math.radians(self.fov_h / 2), math.radians(self.fov_v / 2)
        t = np.linspace(-1, 1, n)
        az = np.concatenate([t * h, np.full(n, h), -t * h, np.full(n, -h)])
        el = np.concatenate([np.full(n, v), -t * v, np.full(n, -v), t * v])
        return az_el_to_dir(az, el)

    def cone_deg(self):
        return max(0.3, 1.5 * max(self.res_h, self.res_v))


class DepthLidarSim:
    """Simulation only: lidar made from depth cameras (cube faces) at the lidar position.
    Real lidar on the Jetson replaces this class: its driver gives the same (N,3) points in the lidar frame."""

    def __init__(self, model, size, seed=0):
        self.model, self.size = model, int(size)
        k, _, _, _ = dirs_to_cube(model.beams, self.size)
        self.faces = tuple(FACE_NAMES[i] for i in sorted(set(k.tolist())))
        k, row, col, self.dirs = dirs_to_cube(model.beams, self.size, self.faces)
        self.k, self.flat = k, row * self.size + col
        self.rng = np.random.default_rng(seed)

    def points(self, depth_faces):
        """depth_faces: list of (size,size) distance images (metres from the lidar), in the order of self.faces."""
        m = self.model
        r = np.stack([np.asarray(d, np.float32).reshape(self.size, self.size) for d in depth_faces]).reshape(
            len(self.faces), -1)[self.k, self.flat].astype(np.float64)
        ok = np.isfinite(r) & (r > m.min_range) & (r < m.max_range)
        r = r[ok] + (self.rng.normal(0, m.noise, ok.sum()) if m.noise > 0 else 0)
        return self.dirs[ok] * r[:, None]


# ===================================================================== drawing helpers


def range_colors(r, near=2.0, far=150.0):
    """distance -> colour (near red, yellow, green, cyan, far blue), uint32"""
    t = np.clip((np.log(np.maximum(r, 1e-3)) - math.log(near)) / (math.log(far) - math.log(near)), 0, 1)
    xs = [0, 0.25, 0.5, 0.75, 1]
    R = np.interp(t, xs, [255, 255, 60, 0, 40]).astype(np.uint32)
    G = np.interp(t, xs, [40, 230, 230, 200, 80]).astype(np.uint32)
    B = np.interp(t, xs, [40, 0, 60, 255, 255]).astype(np.uint32)
    return R | G << 8 | B << 16 | np.uint32(255) << 24


def draw_dots(img32, rows, cols, colors, size=2):
    h, w = img32.shape
    rows, cols = np.asarray(rows, np.int64), np.asarray(cols, np.int64)
    for dr in range(size):
        for dc in range(size):
            r, c = rows + dr, cols + dc
            ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
            img32[r[ok], c[ok]] = colors[ok] if np.ndim(colors) else colors


def draw_crosshair(img32, row, col, size=22, gap=5, color=rgba32(255, 255, 255), outline=rgba32(0, 0, 0)):
    h, w = img32.shape
    row, col = int(row), int(col)
    for c, t in ((outline, 2), (color, 1)):
        for a, b in ((-size, -gap), (gap, size)):
            img32[max(row - t + 1, 0):min(row + t, h), max(col + a, 0):max(min(col + b + 1, w), 0)] = c
            img32[max(row + a, 0):max(min(row + b + 1, h), 0), max(col - t + 1, 0):min(col + t, w)] = c
    img32[max(row - 1, 0):row + 1, max(col - 1, 0):col + 1] = color


# ===================================================================== operator view (step 4)


class PinholeView:
    """Normal (flat) camera picture cut out of the 360 image: what the operator looks at."""

    def __init__(self, width, height, hfov_deg):
        self.w, self.h = int(width), int(height)
        self.set_fov(hfov_deg)

    def set_fov(self, hfov_deg):
        self.hfov = float(hfov_deg)
        self.f = (self.w / 2) / math.tan(math.radians(self.hfov) / 2)
        j, i = np.meshgrid(np.arange(self.w) + 0.5, np.arange(self.h) + 0.5)
        rays = np.stack([np.full(i.shape, self.f), -(j - self.w / 2), self.h / 2 - i], axis=-1).reshape(-1, 3)
        self.rays = (rays / np.linalg.norm(rays, axis=1, keepdims=True)).astype(np.float32)

    def lut(self, R_cam_view, equi):
        return equi.dir_to_index(self.rays @ R_cam_view.T.astype(np.float32)).reshape(self.h, self.w)

    def project(self, R_cam_view, pts_cam):
        """camera-frame points -> (row, col, in front mask)"""
        p = pts_cam @ R_cam_view
        front = p[:, 0] > 1e-3
        x = np.where(front, p[:, 0], 1.0)
        return self.h / 2 - self.f * p[:, 2] / x, self.w / 2 - self.f * p[:, 1] / x, front


def range_at(d_cam, pts_cam, cone_deg, k=5):
    """STEP 3 in use: distance along camera direction d_cam, from lidar points already moved into the camera frame.
    Takes the k lidar points closest (by angle) to the crosshair ray inside a small cone, median of their range."""
    if len(pts_cam) == 0:
        return None
    rng = np.linalg.norm(pts_cam, axis=1)
    cosang = (pts_cam @ d_cam) / np.maximum(rng, 1e-9)
    m = np.nonzero(cosang > math.cos(math.radians(cone_deg)))[0]
    if len(m) == 0:
        return None
    m = m[np.argsort(-cosang[m])[:k]]
    r = rng[m]
    return dict(dist=float(np.median(r)), n=len(m), spread=float(r.max() - r.min()),
                angle_deg=float(np.degrees(np.arccos(np.clip(cosang[m[0]], -1, 1)))))


class OperatorPipeline:
    """Everything after the sensors. Inputs: 360 image (equirect, camera frame), lidar points (lidar frame),
    drone pose (optional). Output: operator picture, small panorama and the distance readout."""

    def __init__(self, cfg):
        c, l, v = cfg["camera360"], cfg["lidar"], cfg["view"]
        self.equi = Equirect(c["equirect_width"])
        self.T_base_cam = make_T(c["mount_xyz"], c["mount_rpy_deg"])
        self.T_base_lidar = make_T(l["mount_xyz"], l["mount_rpy_deg"])
        self.lidar = LidarModel(l["fov_h_deg"], l["fov_v_deg"], l["res_h_deg"], l["res_v_deg"],
                                l["min_range"], l["max_range"], l["noise_m"])
        # STEP 3: the true lidar -> camera transform comes from the two mounts (in the sim we know them exactly).
        self.T_cam_lidar_true = inv_T(self.T_base_cam) @ self.T_base_lidar
        e = cfg.get("software_calibration_error", {})
        self.T_cam_lidar = self.T_cam_lidar_true @ make_T(e.get("xyz", (0, 0, 0)), e.get("rpy_deg", (0, 0, 0)))
        self.view = PinholeView(v["width"], v["height"], v["fov_deg"])
        self.fov_limits = (v.get("fov_min_deg", 15.0), v.get("fov_max_deg", 120.0))
        pw = v["pano_width"]
        self.pano_w, self.pano_h = pw, pw // 2
        rr = ((np.arange(self.pano_h) + 0.5) * self.equi.H / self.pano_h).astype(np.int64)
        cc = ((np.arange(pw) + 0.5) * self.equi.W / pw).astype(np.int64)
        self.pano_lut = rr[:, None] * self.equi.W + cc[None, :]
        self.az, self.el = 0.0, math.radians(v.get("start_pitch_deg", -10.0))
        self.stabilize, self.show_points = bool(v["stabilize"]), True
        self.cone = cfg.get("aim", {}).get("cone_deg") or self.lidar.cone_deg()
        self.locked = None                     # world point of a locked target
        self._lut_key, self._lut = None, None
        self.last = {}

    # ---------------- operator controls
    def pan(self, d_az_deg, d_el_deg):
        self.locked = None
        self.az = (self.az + math.radians(d_az_deg) + math.pi) % (2 * math.pi) - math.pi
        self.el = float(np.clip(self.el + math.radians(d_el_deg), -math.pi / 2, math.pi / 2))

    def look(self, az_deg, el_deg):
        self.locked = None
        self.az, self.el = math.radians(az_deg), math.radians(el_deg)

    def zoom(self, factor):
        self.view.set_fov(float(np.clip(self.view.hfov * factor, *self.fov_limits)))
        self._lut_key = None

    def look_at_pano(self, u, v):
        """click on the small panorama (pixels of the panorama image)"""
        d_cam = self.equi.uv_to_dir(u * self.equi.W / self.pano_w, v * self.equi.H / self.pano_h)
        R = self.last.get("R_ref_cam", np.eye(3))
        self.locked = None
        self.az, self.el = (float(a) for a in dir_to_az_el(R @ d_cam))

    def lock(self):
        t = self.last.get("target_world")
        if self.locked is None and t is not None:
            self.locked = np.array(t)
            return True
        self.locked = None
        return False

    # ---------------- frames
    def frames(self, T_world_base):
        """R_ref_cam: camera frame -> the frame where az/el are measured.
        stabilize ON: level frame that turns with the drone heading (horizon stays level, like a gimbal)
        stabilize OFF or no pose: the 360 camera itself."""
        if T_world_base is None:
            return None, np.eye(3)
        T_world_cam = T_world_base @ self.T_base_cam
        if not self.stabilize:
            return T_world_cam, np.eye(3)
        Rb = T_world_base[:3, :3]
        R_world_ref = Rz(math.atan2(Rb[1, 0], Rb[0, 0]))
        return T_world_cam, R_world_ref.T @ T_world_cam[:3, :3]

    # ---------------- main
    def process(self, equi32, pts_lidar, T_world_base=None):
        T_world_cam, R_ref_cam = self.frames(T_world_base)
        if self.locked is not None and T_world_cam is not None:
            d_cam = T_world_cam[:3, :3].T @ (self.locked - T_world_cam[:3, 3])
            self.az, self.el = (float(a) for a in dir_to_az_el(R_ref_cam @ d_cam))
        R_cam_view = R_ref_cam.T @ Rz(self.az) @ Ry(-self.el)

        key = (np.round(R_cam_view, 4).tobytes(), self.view.hfov)
        if key != self._lut_key:
            self._lut, self._lut_key = self.view.lut(R_cam_view, self.equi), key
        flat = equi32.reshape(-1)
        view = flat[self._lut]
        pano = flat[self.pano_lut]

        pts_cam = apply_T(self.T_cam_lidar, pts_lidar) if len(pts_lidar) else np.zeros((0, 3))
        if self.show_points and len(pts_cam):
            rng = np.linalg.norm(pts_cam, axis=1)
            order = np.argsort(-rng)                        # far first, near on top
            p, rng = pts_cam[order], rng[order]
            col = range_colors(rng)
            r, c, front = self.view.project(R_cam_view, p)
            draw_dots(view, r[front], c[front], col[front], 2)
            u, v = self.equi.dir_to_uv(p)
            draw_dots(pano, v * self.pano_h / self.equi.H, u * self.pano_w / self.equi.W, col, 1)
        # lidar field of view edge (far away), magenta dots
        edge = self.lidar.outline() @ self.T_cam_lidar[:3, :3].T
        r, c, front = self.view.project(R_cam_view, edge)
        draw_dots(view, r[front], c[front], rgba32(255, 0, 255), 2)
        u, v = self.equi.dir_to_uv(edge)
        draw_dots(pano, v * self.pano_h / self.equi.H, u * self.pano_w / self.equi.W, rgba32(255, 0, 255), 1)

        # crosshair + distance (the aim)
        d = R_cam_view[:, 0]
        hit = range_at(d, pts_cam, self.cone)
        draw_crosshair(view, self.view.h // 2, self.view.w // 2,
                       color=rgba32(80, 255, 80) if hit else rgba32(255, 255, 255))
        u, v = self.equi.dir_to_uv(d)
        draw_crosshair(pano, v * self.pano_h / self.equi.H, u * self.pano_w / self.equi.W, size=8, gap=2)

        out = dict(hit=hit, locked=self.locked is not None, fov=self.view.hfov, stabilize=self.stabilize)
        d_base = self.T_base_cam[:3, :3] @ d
        az_b, el_b = dir_to_az_el(d_base)
        out["bearing_deg"] = -math.degrees(az_b)            # + = right of the nose
        out["elev_deg"] = math.degrees(el_b)
        d_lid = self.T_cam_lidar[:3, :3].T @ d
        out["in_lidar_fov"] = bool(self.lidar.in_fov(d_lid[None])[0])
        target_world = None
        if hit:
            p_base = apply_T(self.T_base_cam, (d * hit["dist"])[None])[0]
            out["range_from_drone"] = float(np.linalg.norm(p_base))
            if T_world_cam is not None:
                target_world = apply_T(T_world_cam, (d * hit["dist"])[None])[0]
        if self.locked is not None and T_world_cam is not None:
            out["locked_world"] = self.locked
            out["locked_range"] = float(np.linalg.norm(self.locked - T_world_cam[:3, 3]))
        out["target_world"] = target_world
        out["n_points"] = len(pts_cam)
        self.last = dict(R_ref_cam=R_ref_cam, target_world=target_world, R_cam_view=R_cam_view)
        return u32_to_rgba(view), u32_to_rgba(pano), out

    # ---------------- calibration file (same format will be used on the Jetson)
    def calibration_dict(self):
        def pose(T):
            return dict(matrix=np.round(T, 6).tolist())
        return dict(
            frames="X forward, Y left, Z up (ROS REP-103)",
            camera360=dict(model="equirectangular", width=self.equi.W, height=self.equi.H,
                           note="centre column = camera +X, left half = +Y, top row = +Z"),
            lidar=dict(fov_h_deg=self.lidar.fov_h, fov_v_deg=self.lidar.fov_v, res_h_deg=self.lidar.res_h,
                       res_v_deg=self.lidar.res_v, min_range=self.lidar.min_range, max_range=self.lidar.max_range),
            T_base_camera=pose(self.T_base_cam), T_base_lidar=pose(self.T_base_lidar),
            T_camera_lidar=pose(self.T_cam_lidar),
            usage="point_in_camera = T_camera_lidar * point_in_lidar; pixel = equirect(point_in_camera)",
        )


def save_calibration(path, pipeline):
    with open(path, "w") as f:
        json.dump(pipeline.calibration_dict(), f, indent=2)


def load_T_camera_lidar(path):
    with open(path) as f:
        return np.array(json.load(f)["T_camera_lidar"]["matrix"])


# ===================================================================== geometry check (simulation only)


def point_inside_mesh(tris, p):
    """Rough check: is point p inside a closed triangle mesh? tris (N,3,3). Counts crossings of a ray up and down."""
    p = np.asarray(p, float)
    lo, hi = tris[:, :, :2].min(1), tris[:, :, :2].max(1)
    t = tris[np.all((lo <= p[:2]) & (hi >= p[:2]), axis=1)]
    if len(t) == 0:
        return False
    votes = []
    for dz in (1.0, -1.0):
        d = np.array([0, 0, dz])
        e1, e2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
        h = np.cross(d, e2)
        a = np.sum(e1 * h, 1)
        ok = np.abs(a) > 1e-12
        f = np.where(ok, 1.0 / np.where(ok, a, 1), 0)
        s = p - t[:, 0]
        u = f * np.sum(s * h, 1)
        q = np.cross(s, e1)
        v = f * (q @ d)
        tt = f * np.sum(e2 * q, 1)
        hits = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (tt > 1e-9)
        votes.append(int(hits.sum()) % 2 == 1)
    return all(votes)
