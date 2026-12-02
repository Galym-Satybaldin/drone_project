# Operator View: simulated Insta360 (360 camera) + lidar on the drone, aligned to each other,
# and an operator window: pan/zoom picture, crosshair, lidar distance under the crosshair.
# Separate module: does NOT touch flight (drone.py). Loaded by autostart.py after drone.py.
# To run it by hand in Script Editor:
#   exec(open("<project folder>/scripts/operator_view.py").read())
# All maths is in sensor_core.py (pure numpy, will be reused on the Jetson).
import builtins
import os

# =====================================================================================
#  CONFIG. Units: m, degrees. Body axes of base_link: X = nose, Y = left, Z = up.
#  rpy_deg = (roll, pitch, yaw); pitch > 0 = tilted DOWN, yaw > 0 = turned LEFT.
#  [M] = measure on the real drone and put the real value here.
# =====================================================================================
_OPERATOR_VIEW_CONFIG = {
    "camera360": {
        # [M] Insta360 centre. "auto" = 10 cm in front of the nose tip (measured from the 3D model at start).
        # Or your own numbers, e.g. (0.60, 0.0, -0.05). Under the belly it mostly sees the drone itself.
        "mount_xyz": "auto",
        "auto_offset": (0.10, 0.0, 0.0),   # used with "auto": offset from the nose tip
        "mount_rpy_deg": (0, 0, 0),        # [M] 0 = its "front" looks at the nose
        "face_size": 640,                  # px of each of the 6 sim cameras (384 = faster, blurrier)
        "equirect_width": 2560,            # 360 image width (height = half). Real Insta360: 2880...5760
    },
    "lidar": {
        "mount_xyz": "auto",               # [M] lidar optical centre. "auto" = in front of the nose, under the camera
        "auto_offset": (0.06, 0.0, -0.12), # used with "auto": offset from the nose tip
        "mount_rpy_deg": (0, 15, 0),       # [M] looks forward, 15 deg down
        "fov_h_deg": 70, "fov_v_deg": 60,  # [M] field of view of your lidar model
        "res_h_deg": 0.4, "res_v_deg": 0.4,
        "min_range": 0.3, "max_range": 200.0, "noise_m": 0.02,
        "face_size": 384,                  # px of the sim depth cameras that make the lidar
    },
    # What the SOFTWARE believes about the lidar, compared to the real mount. 0 = perfect calibration.
    # Try rpy_deg (0, 0, 3) to see what a 3 deg calibration error looks like (dots slide off the buildings).
    "software_calibration_error": {"xyz": (0, 0, 0), "rpy_deg": (0, 0, 0)},
    "view": {
        "width": 800, "height": 450,       # operator picture, px
        "fov_deg": 75,                     # start zoom (horizontal field of view)
        "start_pitch_deg": -10,
        "stabilize": True,                 # horizon stays level when the drone tilts (like a gimbal)
        "rate_hz": 10,                     # picture updates per second
        "pano_width": 448,                 # small 360 panorama under the picture
    },
    "aim": {"cone_deg": None},             # None = 1.5 x lidar resolution
    "save_dir": os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.expanduser("~/drone_project")), "sensor_data"),
}


def _operator_view_main(CFG):
    import ctypes
    import importlib
    import math
    import os
    import sys
    import time

    import carb
    import carb.eventdispatcher
    import carb.input
    import omni.appwindow
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.ui as ui
    import omni.usd
    from omni.physx import get_physx_interface
    from pxr import Gf, Sdf, Usd, UsdGeom

    SCRIPTS = os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.expanduser("~/drone_project")), "scripts")
    if SCRIPTS not in sys.path:
        sys.path.insert(0, SCRIPTS)
    import sensor_core as sc
    importlib.reload(sc)

    DRONE = "/World/stl_drone"
    BASE = DRONE + "/Geometry/base_link"
    # Sensors live at /World/OperatorRig (NOT under base_link) and are moved to the drone every frame.
    # Reason: while the simulation plays, camera prims under the flying body did not follow their own offsets.
    RIG = "/World/OperatorRig"
    TITLE = "Operator View (360 + lidar)"

    def log(*a):
        print("[OPVIEW]", *a)

    def enable_ext(name):
        try:
            omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(name, True)
        except Exception as e:
            log("could not enable", name, repr(e))

    enable_ext("omni.replicator.core")
    import omni.replicator.core as rep

    # ---------------------------------------------------------------- image upload into omni.ui
    _cap = ctypes.pythonapi.PyCapsule_New
    _cap.restype, _cap.argtypes = ctypes.py_object, [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_void_p]

    class Upload:
        """Sends an (h,w,4) uint8 picture to a ByteImageProvider. Tries the fast ways first."""
        way = None

        @staticmethod
        def _do(way, prov, img, w, h):
            if way == "array":
                prov.set_data_array(img, [w, h])
            elif way == "raw":
                prov.set_raw_bytes_data(_cap(img.ctypes.data, None, None), [w, h], ui.TextureFormat.RGBA8_UNORM)
            else:
                prov.set_bytes_data(img.ravel().tolist(), [w, h])

        @classmethod
        def send(cls, prov, img):
            img = np.ascontiguousarray(img)
            h, w = img.shape[:2]
            if cls.way:
                try:
                    return cls._do(cls.way, prov, img, w, h)
                except Exception:
                    cls.way = None
            last = None
            for way in ("array", "raw", "list"):
                try:
                    cls._do(way, prov, img, w, h)
                    cls.way = way
                    log("picture upload method:", way)
                    return
                except Exception as e:
                    last = e
            raise RuntimeError(f"cannot show pictures: {last!r}")

    # ---------------------------------------------------------------- the module
    def drone_triangles(st):
        """All drone mesh triangles in base_link axes, (N,3,3). Used to find the nose and to check the mounts."""
        xc = UsdGeom.XformCache()
        inv = np.array(xc.GetLocalToWorldTransform(st.GetPrimAtPath(BASE)).GetInverse())
        tris = []
        for p in Usd.PrimRange(st.GetPrimAtPath(DRONE), Usd.TraverseInstanceProxies()):
            if not p.IsA(UsdGeom.Mesh) or str(p.GetPath()).startswith(RIG):
                continue
            g = UsdGeom.Mesh(p)
            P, cnt, idx = g.GetPointsAttr().Get(), g.GetFaceVertexCountsAttr().Get(), g.GetFaceVertexIndicesAttr().Get()
            if not P or not cnt:
                continue
            M = np.array(xc.GetLocalToWorldTransform(p)) @ inv          # USD: row vectors
            P = np.c_[np.array(P, float), np.ones(len(P))] @ M
            cnt, idx = np.array(cnt), np.array(idx)
            if np.all(cnt == 3):
                tris.append(P[idx.reshape(-1, 3), :3])
            else:
                start = np.r_[0, np.cumsum(cnt)[:-1]]
                f = [(s, s + i, s + i + 1) for s, n in zip(start, cnt) for i in range(1, n - 1)]
                tris.append(P[idx[np.array(f)], :3])
        return np.concatenate(tris) if tris else np.zeros((0, 3, 3))

    def resolve_mounts():
        """'auto' mounts: in front of the nose tip, so the sensors see forward and down without the drone body."""
        need = [k for k in ("camera360", "lidar") if isinstance(CFG[k]["mount_xyz"], str)]
        if not need:
            return None
        st = omni.usd.get_context().get_stage()
        T = drone_triangles(st) if st and st.GetPrimAtPath(BASE) else np.zeros((0, 3, 3))
        V = T.reshape(-1, 3)
        V = V[np.abs(V[:, 1]) < 0.15]                # near the centre line
        if len(V):
            nose = V[np.argmax(V[:, 0])]
            nose = np.array([nose[0], 0.0, nose[2]])
        else:
            nose = np.array([0.5, 0.0, 0.0])
            log("could not measure the nose, using", nose)
        for k in need:
            CFG[k]["mount_xyz"] = tuple(float(round(v, 3)) for v in nose + np.array(CFG[k].get("auto_offset", (0.1, 0, 0))))
        log(f"nose tip at {np.round(nose, 3)} -> 360 camera at {CFG['camera360']['mount_xyz']}, "
            f"lidar at {CFG['lidar']['mount_xyz']} (base_link axes)")
        return T

    class OperatorView:
        def __init__(self):
            try:
                self.tris = resolve_mounts()
            except Exception as e:
                log("auto mount failed:", repr(e))
                self.tris = None
                for k, d in (("camera360", (0.6, 0, 0)), ("lidar", (0.56, 0, -0.12))):
                    if isinstance(CFG[k]["mount_xyz"], str):
                        CFG[k]["mount_xyz"] = d
            self.lidar_diag, self.diag_t = "", 0.0
            self.pipe = sc.OperatorPipeline(CFG)
            self.lidar_sim = sc.DepthLidarSim(self.pipe.lidar, CFG["lidar"]["face_size"])
            self.S = CFG["camera360"]["face_size"]
            self.cube_lut = sc.cube_to_equirect_lut(self.S, self.pipe.equi)
            self.rps, self.rgb, self.depth = [], [], []
            self.win = self.update_sub = self.stop_sub = None
            self.enabled, self.place = True, []
            self.next_t, self.drag = 0.0, None
            self.equi32, self.pts = None, np.zeros((0, 3))
            self.status = "starting"
            self.inp = carb.input.acquire_input_interface()
            self.appwin = omni.appwindow.get_default_app_window()
            self.fps_t, self.fps_n, self.fps = time.time(), 0, 0.0

        # ======================= sensors in the scene
        @staticmethod
        def set_pose(prim, xyz, R):
            x = UsdGeom.Xformable(prim)
            x.ClearXformOpOrder()
            x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*map(float, xyz)))
            w, qx, qy, qz = sc.quat_from_R(R)
            x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(float(w), Gf.Vec3d(float(qx), float(qy), float(qz))))

        def add_cube_cams(self, st, names, prefix, T_base_mount):
            paths = []
            for n in names:
                p = f"{RIG}/{prefix}_{n}"
                cam = UsdGeom.Camera.Define(st, p)
                cam.CreateFocalLengthAttr(10.0)              # aperture 20 / focal 10 -> exactly 90 deg
                cam.CreateHorizontalApertureAttr(20.0)
                cam.CreateVerticalApertureAttr(20.0)
                cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 100000.0))
                x = UsdGeom.Xformable(cam.GetPrim())
                x.ClearXformOpOrder()
                tr, ori = x.AddTranslateOp(), x.AddOrientOp()     # same op types as drone.py uses (Vec3d + Quatf)
                T_face = T_base_mount @ sc.make_T(R=sc.face_R_usd(n))
                self.place.append((tr, ori, T_face))
                paths.append(p)
            return paths

        def place_rig(self):
            """Moves every sensor camera to (drone pose) x (mount) x (cube face). Called every frame."""
            if not self.place:
                return
            T_wb = self.drone_pose()
            if T_wb is None:
                return
            st = omni.usd.get_context().get_stage()
            with Usd.EditContext(st, st.GetSessionLayer()):
                with Sdf.ChangeBlock():
                    for tr, ori, T_face in self.place:
                        T = T_wb @ T_face
                        w, qx, qy, qz = sc.quat_from_R(T[:3, :3])
                        tr.Set(Gf.Vec3d(*map(float, T[:3, 3])))
                        ori.Set(Gf.Quatf(float(w), Gf.Vec3f(float(qx), float(qy), float(qz))))

        def build_rig(self):
            st = omni.usd.get_context().get_stage()
            if not st or not st.GetPrimAtPath(BASE):
                self.status = f"no drone at {BASE}"
                log(self.status)
                return False
            c, l = CFG["camera360"], CFG["lidar"]
            self.place = []
            # session layer: the sensors are not saved into drone_city.usd
            with Usd.EditContext(st, st.GetSessionLayer()):
                UsdGeom.Xform.Define(st, RIG)
                cam_paths = self.add_cube_cams(st, sc.FACE_NAMES, "cam", self.pipe.T_base_cam)
                lid_paths = self.add_cube_cams(st, self.lidar_sim.faces, "depth", self.pipe.T_base_lidar)
            self.place_rig()
            for p in cam_paths:
                rp = rep.create.render_product(p, (self.S, self.S))
                a = rep.AnnotatorRegistry.get_annotator("rgb")
                a.attach([rp])
                self.rps.append(rp)
                self.rgb.append(a)
            for p in lid_paths:
                rp = rep.create.render_product(p, (self.lidar_sim.size, self.lidar_sim.size))
                a = rep.AnnotatorRegistry.get_annotator("distance_to_camera")
                a.attach([rp])
                self.rps.append(rp)
                self.depth.append(a)
            log(f"360 camera: 6 x {self.S} px -> {self.pipe.equi.W}x{self.pipe.equi.H}; "
                f"lidar: {len(self.pipe.lidar.beams)} beams, depth faces {self.lidar_sim.faces}")
            self.check_mounts(st)
            self.status = "waiting for the first pictures"
            return True

        def check_mounts(self, st):
            """Warns if a sensor sits inside the drone body (the picture would be black)."""
            try:
                T = self.tris if self.tris is not None and len(self.tris) else drone_triangles(st)
                if not len(T):
                    return
                for name, key in (("360 camera", "camera360"), ("lidar", "lidar")):
                    xyz = CFG[key]["mount_xyz"]
                    if sc.point_inside_mesh(T, xyz):
                        log(f"WARNING: {name} at {xyz} seems to be INSIDE the drone body. "
                            f"Change CONFIG '{key}' -> 'mount_xyz' (picture would be black).")
                    else:
                        log(f"{name} at {xyz}: outside the drone body, OK")
            except Exception as e:
                log("mount check skipped:", repr(e))

        def set_updates(self, on):
            self.enabled = on
            for rp in self.rps:
                try:
                    rp.hydra_texture.set_updates_enabled(on)
                except Exception:
                    pass

        def remove_rig(self):
            for a in self.rgb + self.depth:
                try:
                    a.detach()
                except Exception:
                    pass
            for rp in self.rps:
                try:
                    rp.destroy()
                except Exception:
                    pass
            self.rps, self.rgb, self.depth, self.place = [], [], [], []
            st = omni.usd.get_context().get_stage()
            if st:
                p = st.GetSessionLayer().GetPrimAtPath(RIG)
                if p:
                    del p.nameParent.nameChildren[p.name]

        # ======================= data
        def drone_pose(self):
            """4x4 world <- base_link"""
            try:
                if omni.timeline.get_timeline_interface().is_playing():
                    t = get_physx_interface().get_rigidbody_transformation(BASE)
                    if t.get("ret_val"):
                        x, y, z, w = (float(v) for v in t["rotation"])
                        return sc.make_T([float(v) for v in t["position"]], R=sc.R_from_quat(w, x, y, z))
                prim = omni.usd.get_context().get_stage().GetPrimAtPath(BASE)
                m = np.array(omni.usd.get_world_transform_matrix(prim))
                return sc.make_T(m[3, :3], R=m[:3, :3].T)
            except Exception:
                return None

        def grab(self):
            faces = [a.get_data() for a in self.rgb]
            if any(not isinstance(f, np.ndarray) or f.ndim != 3 or f.shape[0] != self.S for f in faces):
                return False
            self.equi32 = np.stack([sc.rgba_to_u32(f) for f in faces]).reshape(-1)[self.cube_lut]
            deps = [self.unwrap(a.get_data()) for a in self.depth]
            n = self.lidar_sim.size ** 2
            if all(isinstance(d, np.ndarray) and d.size == n for d in deps):
                deps = [np.asarray(d, np.float32).reshape(self.lidar_sim.size, self.lidar_sim.size) for d in deps]
                self.pts = self.lidar_sim.points(deps)
                if time.time() > self.diag_t:            # what the lidar depth cameras really return
                    self.diag_t = time.time() + 1.0
                    D = np.concatenate([d.ravel() for d in deps])
                    fin = np.isfinite(D) & (D > 0)
                    m = self.pipe.lidar
                    near = np.mean(fin & (D <= m.min_range))
                    self.lidar_diag = (f"lidar raw: {100 * np.mean(fin):.0f}% hit something, "
                                       f"{100 * near:.0f}% closer than {m.min_range} m, "
                                       f"median {np.median(D[fin]) if fin.any() else float('nan'):.1f} m")
                    if len(self.pts) == 0 and not getattr(self, "diag_logged", False):
                        self.diag_logged = True
                        log("NO lidar points.", self.lidar_diag, "| dtype", deps[0].dtype,
                            "min", float(np.nanmin(D)), "max", float(np.nanmax(D)))
            else:
                self.lidar_diag = "lidar: no depth data yet " + str([(type(d).__name__, getattr(d, "shape", None)) for d in deps])
            return True

        @staticmethod
        def unwrap(d):
            if isinstance(d, dict):                       # some versions return {"data": array, "info": ...}
                d = d.get("data")
            return d

        def on_update(self, _e=None):
            try:
                if self.enabled:
                    self.place_rig()
                self.follow_drag()
                now = time.time()
                if not self.enabled or not self.rps or now < self.next_t or not (self.win and self.win.visible):
                    self.update_labels()
                    return
                self.next_t = now + 1.0 / CFG["view"]["rate_hz"]
                if not self.grab():
                    self.update_labels()
                    return
                view, pano, out = self.pipe.process(self.equi32, self.pts, self.drone_pose())
                Upload.send(self.view_prov, view)
                Upload.send(self.pano_prov, pano)
                self.out, self.status = out, "OK"
                self.fps_n += 1
                if now - self.fps_t > 2:
                    self.fps, self.fps_t, self.fps_n = self.fps_n / (now - self.fps_t), now, 0
            except Exception as e:
                if not self.status.startswith("Error"):
                    carb.log_error(f"[OPVIEW] {e!r}")
                self.status = f"Error: {e}"
            self.update_labels()

        # ======================= window
        def update_labels(self):
            if not self.win:
                return
            out = getattr(self, "out", None)
            if self.status != "OK" or out is None:
                big, small = self.status, ""
            else:
                h = out["hit"]
                if h:
                    big = f"DISTANCE  {h['dist']:.1f} m"
                    if out.get("range_from_drone") is not None:
                        big += f"   (from drone centre {out['range_from_drone']:.1f} m)"
                elif not out["in_lidar_fov"]:
                    big = "NO DISTANCE: crosshair is outside the lidar view (magenta frame)"
                else:
                    big = "NO DISTANCE: no lidar return (sky or too far)"
                small = f"Aim: {out['bearing_deg']:+.1f} deg {'right' if out['bearing_deg'] >= 0 else 'left'} of nose, " \
                        f"{out['elev_deg']:+.1f} deg {'up' if out['elev_deg'] >= 0 else 'down'}   zoom {out['fov']:.0f} deg"
                t = out.get("target_world")
                if t is not None:
                    small += f"\nTarget world X {t[0]:.1f}  Y {t[1]:.1f}  Z {t[2]:.1f} m (Z = height above ground)"
                if h:
                    small += f"   lidar points used {h['n']}, spread {h['spread']:.2f} m"
                if out["locked"]:
                    L = out.get("locked_world")
                    small += f"\nLOCKED on X {L[0]:.1f} Y {L[1]:.1f} Z {L[2]:.1f}, {out.get('locked_range', 0):.1f} m away"
                small += f"\n{out['n_points']} lidar points, {self.fps:.1f} pictures/s, view {'LEVEL' if out['stabilize'] else 'CAMERA'}"
                if out["n_points"] == 0:
                    small += f"\n{self.lidar_diag}"
            if self.big.text != big:
                self.big.text = big
                self.big.style = {"font_size": 20, "color": 0xFF60FF60 if big.startswith("DIST") else 0xFF40B0FF}
            if self.small.text != small:
                self.small.text = small
            self.lock_btn.text = "UNLOCK TARGET" if self.pipe.locked is not None else "LOCK TARGET"
            self.on_btn.text = "SENSORS: ON" if self.enabled else "SENSORS: OFF"

        def mouse(self):
            m = self.appwin.get_mouse()
            p = self.inp.get_mouse_coords_pixel(m)
            k = ui.Workspace.get_dpi_scale() or 1.0
            return p[0] / k, p[1] / k, self.inp.get_mouse_value(m, carb.input.MouseInput.LEFT_BUTTON) > 0

        def view_pressed(self, x, y, b, m):
            if b == 0:
                mx, my, _ = self.mouse()
                self.drag = (mx, my)

        def follow_drag(self):
            """Drag the picture with the left mouse button: like turning your head. Polled every frame."""
            if self.drag is None:
                return
            mx, my, down = self.mouse()
            if not down:
                self.drag = None
                return
            dx, dy = mx - self.drag[0], my - self.drag[1]
            if dx or dy:
                self.drag = (mx, my)
                k = self.pipe.view.hfov / self.pipe.view.w
                self.pipe.pan(dx * k, dy * k)
                self.next_t = 0

        def pano_pressed(self, x, y, b, m):
            if b != 0:
                return
            u = (x - self.pano_img.screen_position_x) * self.pipe.pano_w / max(self.pano_img.computed_width, 1)
            v = (y - self.pano_img.screen_position_y) * self.pipe.pano_h / max(self.pano_img.computed_height, 1)
            self.pipe.look_at_pano(u, v)
            self.next_t = 0

        def act(self, fn):
            fn()
            self.next_t = 0

        def toggle_lock(self):
            if not self.pipe.lock() and self.pipe.locked is None and getattr(self, "out", {}).get("target_world") is None:
                log("nothing to lock: no lidar distance under the crosshair")

        def save_snapshot(self):
            d = CFG["save_dir"]
            os.makedirs(d, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            sc.save_calibration(os.path.join(d, "calibration.json"), self.pipe)
            if self.equi32 is None:
                log("calibration saved, no pictures yet")
                return
            T = self.drone_pose()
            np.savez_compressed(os.path.join(d, f"snap_{stamp}.npz"), equirect=sc.u32_to_rgba(self.equi32),
                                lidar_points=self.pts, T_camera_lidar=self.pipe.T_cam_lidar,
                                T_world_base=T if T is not None else np.eye(4))
            try:
                from PIL import Image
                Image.fromarray(sc.u32_to_rgba(self.equi32)[..., :3]).save(os.path.join(d, f"snap_{stamp}_360.png"))
            except Exception:
                pass
            log("saved to", d, f"(snap_{stamp}, calibration.json)")

        def build_ui(self):
            v = CFG["view"]
            W, H = v["width"], v["height"]
            pw, ph = self.pipe.pano_w, self.pipe.pano_h
            self.win = ui.Window(TITLE, width=W + 24, height=H + ph + 175, position_x=420, position_y=60)
            self.view_prov, self.pano_prov = ui.ByteImageProvider(), ui.ByteImageProvider()
            black = np.zeros((8, 8, 4), np.uint8)
            black[..., 3] = 255
            try:
                Upload.send(self.view_prov, black)
                Upload.send(self.pano_prov, black)
            except Exception as e:
                log(repr(e))
            # window closed with X -> sim cameras stop rendering (saves GPU); opened again -> back on
            self.win.set_visibility_changed_fn(lambda vis: self.set_updates(bool(vis)))
            with self.win.frame:
                with ui.VStack(spacing=4):
                    self.view_img = ui.ImageWithProvider(self.view_prov, width=W, height=H)
                    self.view_img.set_mouse_pressed_fn(self.view_pressed)
                    self.view_img.set_mouse_wheel_fn(lambda x, y, *a: self.act(lambda: self.pipe.zoom(0.9 if y > 0 else 1.1)))
                    self.big = ui.Label("", height=26, style={"font_size": 20})
                    self.small = ui.Label("", height=78, word_wrap=True)
                    with ui.HStack(spacing=6):
                        self.pano_img = ui.ImageWithProvider(self.pano_prov, width=pw, height=ph)
                        self.pano_img.set_mouse_pressed_fn(self.pano_pressed)
                        with ui.VStack(spacing=4):
                            p = self.pipe
                            with ui.HStack(spacing=4, height=26):
                                ui.Button("LEFT", clicked_fn=lambda: self.act(lambda: p.pan(30, 0)))
                                ui.Button("RIGHT", clicked_fn=lambda: self.act(lambda: p.pan(-30, 0)))
                                ui.Button("UP", clicked_fn=lambda: self.act(lambda: p.pan(0, 10)))
                                ui.Button("DOWN", clicked_fn=lambda: self.act(lambda: p.pan(0, -10)))
                            with ui.HStack(spacing=4, height=26):
                                ui.Button("FRONT", clicked_fn=lambda: self.act(lambda: p.look(0, -10)))
                                ui.Button("BEHIND", clicked_fn=lambda: self.act(lambda: p.look(180, -10)))
                                ui.Button("STRAIGHT DOWN", clicked_fn=lambda: self.act(lambda: p.look(0, -90)))
                            with ui.HStack(spacing=4, height=26):
                                ui.Button("ZOOM +", clicked_fn=lambda: self.act(lambda: p.zoom(0.7)))
                                ui.Button("ZOOM -", clicked_fn=lambda: self.act(lambda: p.zoom(1.4)))
                                ui.Button("LIDAR DOTS", clicked_fn=lambda: self.act(lambda: setattr(p, "show_points", not p.show_points)))
                                ui.Button("LEVEL VIEW", clicked_fn=lambda: self.act(lambda: setattr(p, "stabilize", not p.stabilize)))
                            self.lock_btn = ui.Button("LOCK TARGET", height=30, clicked_fn=lambda: self.act(self.toggle_lock))
                            with ui.HStack(spacing=4, height=26):
                                ui.Button("SAVE SNAPSHOT", clicked_fn=self.save_snapshot)
                                self.on_btn = ui.Button("SENSORS: ON", clicked_fn=lambda: self.set_updates(not self.enabled))
                            ui.Label("Drag the picture to look around, wheel = zoom,\nclick the panorama to look there.",
                                     height=34, style={"color": 0xFFA0A0A0})
                            ui.Spacer()

        def start(self):
            self.build_ui()
            self.build_rig()
            self.update_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE, on_event=self.on_update, observer_name="operator_view.update")
            log("Ready. Window:", TITLE)

        def close(self):
            self.update_sub = None
            self.remove_rig()
            if self.win:
                self.win.destroy()
            self.win = None

    old = getattr(builtins, "_operator_view", None)
    if old is not None:
        try:
            old.close()
        except Exception as e:
            print("[OPVIEW] cleanup", repr(e))
    w = ui.Workspace.get_window(TITLE)
    if w:
        w.visible = False
    builtins._operator_view = OperatorView()
    builtins._operator_view.start()


_operator_view_main(_OPERATOR_VIEW_CONFIG)
