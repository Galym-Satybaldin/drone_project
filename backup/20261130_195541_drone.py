# Drone Sim: полёт + камера + пульт, всё в одном файле (Isaac Sim 6.2).
# Загружается из autostart.py. Вручную в Script Editor:
#   exec(open("/home/aybergen/drone_project/scripts/drone.py").read())
import builtins


def _drone_sim_main(caller_ns):
    import math
    import carb
    import carb.eventdispatcher
    import carb.input
    import numpy as np
    import omni.appwindow
    import omni.kit.app
    import omni.timeline
    import omni.ui as ui
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport
    from omni.physx import get_physx_interface, get_physx_simulation_interface
    from pxr import Gf, PhysicsSchemaTools, Sdf, Usd, UsdGeom, UsdPhysics

    DRONE = "/World/stl_drone"
    BASE = DRONE + "/Geometry/base_link"     # нос дрона = ось +X этого тела
    PERSP = "/OmniverseKit_Persp"            # обычная свободная камера Isaac Sim
    G = 9.81
    # ---------- настройки полёта (аркада)
    V_XY, V_Z, YAW_RATE = 6.0, 2.0, 45.0     # м/с, м/с, град/с
    V_JOY = 8.0                              # скорость джойстика на краю круга, м/с
    RAMP, RAMP_STOP, A_XY = 4.0, 10.0, 8.0   # разгон, торможение команды и предел ускорения, м/с2
    INERTIA_PER_KG = np.array([1.9, 1.2, 3.0]) / 12.0    # оценка
    KP_ATT, KD_ATT, TAU_MAX = 16.0, 7.2, 40.0
    # ---------- настройки камеры
    DIST, HEIGHT, LOOK_UP = 8.0, 3.0, 0.5    # позади; над НИЖНЕЙ точкой дрона; взгляд выше центра
    HEAD_RATE, SWING_RATE, BLEND_T = 3.0, 6.0, 1.5

    TXT_LOCK, TXT_UNLOCK = "LOCK 3RD PERSON VIEW", "UNLOCK (FREE CAMERA)"
    OLD_PRIMS = ("Drone", "FollowCam", "GtaCam")
    OLD_WINDOWS = ("Drone camera", "Пульт VTOL", "Drone Control", "Drone Joystick")
    # ---------- джойстик (пиксели интерфейса)
    JOY, KNOB = 180, 60
    TRAVEL = (JOY - KNOB) / 2 - 2            # ручка целиком остаётся внутри круга
    DEAD = 0.08                              # мёртвая зона в центре
    JOY_W, JOY_H = 212, 262
    PANEL_H, PANEL_H_OPEN = 212, 350
    # окна, при которых W/S управляют дроном (в остальных может идти набор текста)
    WS_WINDOWS = ("Viewport", "Drone Control", "Drone Joystick")
    DIRS = ("FORWARD", "FORWARD-RIGHT", "RIGHT", "BACK-RIGHT", "BACK", "BACK-LEFT", "LEFT", "FORWARD-LEFT")

    def wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ======================= очистка старых запусков =======================
    def cleanup():
        for key in ("_drone_sim", "_vtol"):
            old = getattr(builtins, key, None)
            if old is not None:
                try:
                    old.close()
                except Exception as e:
                    print("[DRONE] cleanup", key, repr(e))
                setattr(builtins, key, None)
        for key in ("_gta", "_fc"):
            old = getattr(builtins, key, None)
            if isinstance(old, dict):
                try:
                    old["inp"].unsubscribe_to_mouse_events(old["mouse"], old["msub"])
                except Exception:
                    pass
        # забытые подписки и окна: в builtins и в общем пространстве Script Editor (и в словарях внутри)
        def is_sub(v):
            return type(v).__name__ in ("Subscription", "ISubscription", "ObserverGuard", "SubscriptionHolder")

        def sweep(d):
            for k, v in list(d.items()):
                if is_sub(v):
                    d[k] = None
                elif isinstance(v, ui.Window):
                    try:
                        v.destroy()
                    except Exception:
                        pass
                    d[k] = None

        for ns in (vars(builtins), caller_ns):
            for k, v in list(ns.items()):
                if type(v) is dict and v is not ns and not k.startswith("__"):
                    sweep(v)
            sweep(ns)
        builtins._gta = builtins._fc = None
        for title in OLD_WINDOWS:
            w = ui.Workspace.get_window(title)
            if w:
                w.visible = False
        # старые камеры и пустой /World/Drone
        st = omni.usd.get_context().get_stage()
        if not st:
            return
        vp = get_active_viewport()
        if vp and any(str(vp.camera_path).startswith("/World/" + n) for n in OLD_PRIMS):
            vp.camera_path = PERSP
        for layer in (st.GetRootLayer(), st.GetSessionLayer()):
            w = layer.GetPrimAtPath("/World")
            for n in OLD_PRIMS:
                if w and n in w.nameChildren:
                    del w.nameChildren[n]
                    print("[DRONE] removed old /World/" + n)

    class DroneSim:
        def __init__(self):
            self.keys = set()            # кнопки запасной панели
            self.kb = set()              # клавиатура: U / D
            self.btn_held = False
            self.joy = (0.0, 0.0)        # вправо, вперёд: -1..1
            self.drag = False
            self.up_frames = 0
            self.key_seen = False
            self.was_focused = False
            self.view_yaw = 0.0
            self.placed = {}             # окно -> (размеры вьюпорта, наша позиция)
            self.params = None
            self.phys_sub = self.stop_sub = self.cam_sub = self.input_sub = None
            self.win = self.lock_btn = self.label = None
            self.joy_win = self.joy_area = self.knob = self.joy_label = None
            self.inp = carb.input.acquire_input_interface()
            self.appwin = omni.appwindow.get_default_app_window()
            self.info = "Press Play to fly"
            self.swing_to = 0.0
            self.swing = 0.0
            self.bottom = 0.0
            self.reset()

        # ======================= ПОЛЁТ =======================
        def reset(self):
            self.keys.clear()
            self.cmd = np.zeros(3)
            self.hold_xy = None
            self.hold_z = None
            self.yaw_des = None
            self.last = None
            self.vel = np.zeros(3)
            self.was_vertical = False
            self.ticks = 0

        def prepare(self):
            """Проверяет физику дрона, исправляет известные проблемы, считает массу и центр масс."""
            st = omni.usd.get_context().get_stage()
            base = st.GetPrimAtPath(BASE) if st else None
            if not base:
                print("[DRONE] Drone not found:", BASE)
                return False
            todo, root = [], st.GetRootLayer()
            d = st.GetPrimAtPath(DRONE)
            vs = d.GetVariantSets()
            if vs.HasVariantSet("Physics") and vs.GetVariantSelection("Physics") != "physx":
                todo.append(("Physics variant -> physx",
                             lambda: vs.GetVariantSet("Physics").SetVariantSelection("physx")))
            j = st.GetPrimAtPath(DRONE + "/Physics/root_joint")
            if j and j.IsActive():
                todo.append(("root_joint disabled", lambda: j.SetActive(False)))
            spec = root.GetPrimAtPath(BASE)
            op = spec.GetInfo("apiSchemas") if spec and spec.HasInfo("apiSchemas") else None
            if op and any("Articulation" in x for x in op.deletedItems):
                def restore():
                    new = Sdf.TokenListOp()
                    new.prependedItems, new.appendedItems = op.prependedItems, op.appendedItems
                    new.deletedItems = [x for x in op.deletedItems if "Articulation" not in x]
                    spec.SetInfo("apiSchemas", new)
                todo.append(("articulation restored", restore))
            stopped = omni.timeline.get_timeline_interface().is_stopped()
            js = root.GetPrimAtPath(DRONE + "/Physics")
            stale = [(c, p) for c in (js.nameChildren if js else []) for p in c.properties
                     if p.name.startswith("state:")]
            if stale and stopped:      # во время Play эти значения нормальны - их пишет физика
                todo.append((f"{len(stale)} saved joint states removed",
                             lambda: [c.RemoveProperty(p) for c, p in stale]))
            if todo and not stopped:
                print("[DRONE] Press Stop and run the script again. To fix:", [t[0] for t in todo])
                return False
            with Usd.EditContext(st, root):
                for text, fn in todo:
                    fn()
                    print("[DRONE] fixed in open scene:", text)
            base = st.GetPrimAtPath(BASE)
            if not base.HasAPI(UsdPhysics.RigidBodyAPI):
                print("[DRONE] base_link has no RigidBodyAPI (drone physics not loaded)")
                return False
            M0 = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            sc = [M0.GetRow3(i).GetLength() for i in range(3)]
            if max(abs(x - 1) for x in sc) > 1e-3:
                print("[DRONE] WARNING: drone scale is", sc, "- set Scale to 1,1,1")
                return False
            inv, m_sum, com = M0.GetInverse(), 0.0, np.zeros(3)
            for p in Usd.PrimRange(base):
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    api = UsdPhysics.MassAPI(p)
                    m, c = api.GetMassAttr().Get() or 0.0, api.GetCenterOfMassAttr().Get()
                    M = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * inv
                    com += m * np.array(M.Transform(Gf.Vec3d(c) if c is not None else Gf.Vec3d(0)))
                    m_sum += m
            if m_sum <= 0:
                print("[DRONE] drone mass is zero")
                return False
            self.params = dict(m=m_sum, com=com / m_sum)
            if stopped:
                cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
                r = cache.ComputeWorldBound(d).ComputeAlignedRange()
                self.bottom = r.GetMin()[2] - M0.ExtractTranslation()[2]
            else:
                self.bottom = -0.25      # измерено заранее; во время полёта габариты неточны
            print(f"[DRONE] mass {m_sum:.2f} kg, center of mass {np.round(self.params['com'], 4)}, "
                  f"lowest point {self.bottom:.3f} m from body center")
            return True

        @staticmethod
        def physx_pose():
            t = get_physx_interface().get_rigidbody_transformation(BASE)
            if not t.get("ret_val"):
                return None
            p = np.array([float(v) for v in t["position"]])
            x, y, z, w = [float(v) for v in t["rotation"]]      # порядок x,y,z,w
            R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                          [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                          [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            return p, R

        def on_step(self, dt):
            try:
                self.step(dt)
            except Exception as e:
                if not str(self.info).startswith("Error"):
                    carb.log_error(f"[DRONE] {e!r}")
                self.info = f"Error: {e}"

        def step(self, dt):
            pose = self.physx_pose() if self.params and dt > 0 else None
            if pose is None:
                return
            p, R = pose
            yaw = math.atan2(R[1, 0], R[0, 0])
            if self.last is None or np.linalg.norm(p - self.last[0]) > 2.0:
                self.last = (p, R)
                self.hold_xy, self.hold_z, self.yaw_des = p[:2].copy(), float(p[2]), yaw   # висим там, где находимся
                return
            v = (p - self.last[0]) / dt
            dR = self.last[1].T @ R
            om = np.array([dR[2, 1]-dR[1, 2], dR[0, 2]-dR[2, 0], dR[1, 0]-dR[0, 1]]) / (2 * dt)
            self.last, self.vel = (p, R), v
            m, com = self.params["m"], self.params["com"]

            # кнопки + клавиатура + джойстик -> плавная команда скорости (мировые оси)
            k = self.keys | self.kb
            self.yaw_des = wrap(self.yaw_des + math.radians(YAW_RATE) * (("TL" in k) - ("TR" in k)) * dt)
            c, s = math.cos(self.yaw_des), math.sin(self.yaw_des)
            H = np.array([[c, -s], [s, c]])
            want = np.zeros(3)
            want[:2] = H @ np.array([V_XY * (("F" in k) - ("B" in k)), V_XY * (("L" in k) - ("R" in k))], float)
            want[2] = V_Z * (("U" in k) - ("D" in k))
            spd, ang_r = self.joy_command()
            if spd > 0:
                # камера закреплена - направление относительно вида, иначе относительно носа
                a_w = (self.view_yaw if self.cam_sub is not None else yaw) - ang_r
                want[:2] += spd * np.array([math.cos(a_w), math.sin(a_w)])
            n = float(np.linalg.norm(want[:2]))
            if n > V_JOY:
                want[:2] *= V_JOY / n
            d_xy = want[:2] - self.cmd[:2]
            n, lim = float(np.linalg.norm(d_xy)), (RAMP if np.any(want[:2]) else RAMP_STOP) * dt
            self.cmd[:2] += d_xy if n <= lim else d_xy * (lim / n)
            self.cmd[2] += float(np.clip(want[2] - self.cmd[2], -RAMP * dt, RAMP * dt))

            # горизонталь: скорость, а после отпускания - торможение и удержание точки
            if np.any(want[:2]) or np.linalg.norm(self.cmd[:2]) > 0.05:
                v_xy, self.hold_xy = self.cmd[:2].copy(), None
            elif self.hold_xy is None:
                v_xy = np.zeros(2)
                if np.linalg.norm(v[:2]) < 0.3:
                    self.hold_xy = p[:2].copy()
            else:
                v_xy = 0.8 * (self.hold_xy - p[:2])
                n = np.linalg.norm(v_xy)
                if n > 3.0:
                    v_xy *= 3.0 / n
            a_xy = 2.5 * (v_xy - v[:2])
            n = np.linalg.norm(a_xy)
            if n > A_XY:
                a_xy *= A_XY / n

            # высота: кнопки двигают целевую высоту, после отпускания - зависание
            vertical = bool(want[2])
            if vertical:
                self.hold_z = float(np.clip(self.hold_z + self.cmd[2] * dt, p[2] - 1.0, p[2] + 1.0))
            elif self.was_vertical:
                self.hold_z = float(p[2] + 0.4 * v[2])
            self.was_vertical = vertical
            vz = (self.cmd[2] if vertical else 0.0) + float(np.clip(1.5 * (self.hold_z - p[2]), -1.5, 1.5))
            a_z = float(np.clip(3.0 * (vz - v[2]), -4.0, 5.0))

            # корпус всегда ровный (крен и тангаж 0), меняется только курс
            Rd = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
            E = R.T @ Rd
            ang = math.acos(float(np.clip((np.trace(E) - 1) / 2, -1, 1)))
            vee = np.array([E[2, 1]-E[1, 2], E[0, 2]-E[2, 0], E[1, 0]-E[0, 1]])
            sn = math.sin(ang)
            if sn > 1e-4:
                err = vee * ang / (2 * sn)
            else:
                err = np.array([ang, 0, 0]) if ang > 1 else 0.5 * vee
            tau = R @ (m * INERTIA_PER_KG * (KP_ATT * err - KD_ATT * om))
            tn = float(np.linalg.norm(tau))
            if tn > TAU_MAX:
                tau, tn = tau * (TAU_MAX / tn), TAU_MAX

            # силы: одна через центр масс + пара сил для поворота
            sid = omni.usd.get_context().get_stage_id()      # каждый раз заново
            body, sim, cw = PhysicsSchemaTools.sdfPathToInt(BASE), get_physx_simulation_interface(), p + R @ com

            def push(f, q):
                sim.apply_force_at_pos(sid, body, carb.Float3(*map(float, f)), carb.Float3(*map(float, q)), "Force")

            push([m * a_xy[0], m * a_xy[1], m * (G + a_z)], cw)
            if tn > 1e-6:
                th = tau / tn
                u = np.cross(th, np.eye(3)[int(np.argmin(np.abs(th)))])
                u /= np.linalg.norm(u)
                f = np.cross(th, u) * tn
                push(f, cw + 0.5 * u)
                push(-f, cw - 0.5 * u)

            self.info = f"Altitude {p[2]:.1f} m  (target {self.hold_z:.1f})   Speed {np.linalg.norm(v[:2]):.1f} m/s"
            self.ticks += 1
            if self.label and self.ticks % 10 == 0:
                self.label.text = self.info

        def on_stop(self, _=None):
            self.reset()
            self.info = "Press Play to fly"
            if self.label:
                self.label.text = self.info

        # ======================= КАМЕРА =======================
        # Отдельной камеры нет: пока вид закреплён, двигаем обычную Perspective-камеру.
        # UNLOCK удаляет подписку, и камера остаётся на месте как обычная свободная.
        def drone_pose(self):
            if not omni.timeline.get_timeline_interface().is_stopped():
                pose = self.physx_pose()
                if pose:
                    return pose[0], math.atan2(pose[1][1, 0], pose[1][0, 0])
            prim = omni.usd.get_context().get_stage().GetPrimAtPath(BASE)
            M = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            f = M.TransformDir(Gf.Vec3d(1, 0, 0))
            return np.array(M.ExtractTranslation()), math.atan2(f[1], f[0])

        def wanted_view(self):
            p, _ = self.drone_pose()
            a = self.cam_head + self.swing
            eye = np.array([p[0] - DIST * math.cos(a), p[1] - DIST * math.sin(a), p[2] + self.bottom + HEIGHT])
            return eye, np.array([p[0], p[1], p[2] + LOOK_UP])

        def set_camera(self, eye, look):
            d = look - eye
            n = float(np.linalg.norm(d))
            if n < 0.1:
                return
            st = omni.usd.get_context().get_stage()
            prim = st.GetPrimAtPath(PERSP)
            rot = (90.0 + math.degrees(math.asin(d[2] / n)), 0.0, math.degrees(math.atan2(d[1], d[0])) - 90.0)
            with Usd.EditContext(st, st.GetSessionLayer()):      # в файл сцены не попадает
                with Sdf.ChangeBlock():
                    for name, val in (("xformOp:translate", eye), ("xformOp:rotateXYZ", rot)):
                        at = prim.GetAttribute(name)
                        at.Set(type(at.Get())(*[float(x) for x in val]))
                    # точка, вокруг которой вращает Alt+drag после UNLOCK
                    at = prim.GetAttribute("omni:kit:centerOfInterest")
                    if at:
                        at.Set(Gf.Vec3d(0, 0, -n))

        def lock(self):
            st = omni.usd.get_context().get_stage()
            vp = get_active_viewport()
            if not st or not vp or not st.GetPrimAtPath(BASE):
                print("[DRONE] cannot lock camera: no viewport or drone")
                return
            prim = st.GetPrimAtPath(PERSP)
            order = [o.GetOpName() for o in UsdGeom.Xformable(prim).GetOrderedXformOps()]
            if order[:2] != ["xformOp:translate", "xformOp:rotateXYZ"]:
                print("[DRONE] unexpected Perspective camera transform:", order)
                return
            p, head = self.drone_pose()
            # начинаем с текущего вида, затем плавно переходим за дрон
            M = UsdGeom.Xformable(st.GetPrimAtPath(vp.camera_path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            eye0, fwd = np.array(M.ExtractTranslation()), np.array(M.TransformDir(Gf.Vec3d(0, 0, -1)))
            self.start_view = (eye0, eye0 + fwd / np.linalg.norm(fwd) * max(np.linalg.norm(p - eye0), 1.0))
            self.blend, self.cam_head = 0.0, head
            self.view_yaw = math.atan2(fwd[1], fwd[0])
            self.swing = self.swing_to = 0.0
            self.set_camera(*self.start_view)
            if str(vp.camera_path) != PERSP:
                vp.camera_path = PERSP
            self.cam_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE, on_event=self.on_cam, observer_name="drone_sim.camera")
            if self.lock_btn:
                self.lock_btn.text = TXT_UNLOCK
            eye, _ = self.wanted_view()
            print(f"[DRONE] camera LOCKED: drone {np.round(p, 2)}, nose {math.degrees(head):.1f} deg (+X body axis), "
                  f"bottom offset {self.bottom:.3f}, camera eye {np.round(eye, 2)}")

        def unlock(self):
            self.cam_sub = None
            if self.lock_btn:
                self.lock_btn.text = TXT_LOCK

        def toggle_lock(self):
            if self.cam_sub is None:
                self.lock()
            else:
                self.unlock()

        def on_cam(self, e):
            try:
                dt = min(max(float(e["dt"]), 1e-4), 0.1)
                _, head = self.drone_pose()
                self.cam_head += wrap(head - self.cam_head) * (1 - math.exp(-HEAD_RATE * dt))
                self.swing += (self.swing_to - self.swing) * (1 - math.exp(-SWING_RATE * dt))
                eye, look = self.wanted_view()
                if self.blend < 1.0:
                    self.blend = min(1.0, self.blend + dt / BLEND_T)
                    b = self.blend * self.blend * (3 - 2 * self.blend)
                    eye = self.start_view[0] * (1 - b) + eye * b
                    look = self.start_view[1] * (1 - b) + look * b
                self.set_camera(eye, look)
                if np.hypot(*(look - eye)[:2]) > 0.1:
                    self.view_yaw = math.atan2(look[1] - eye[1], look[0] - eye[0])
            except Exception as ex:
                print("[DRONE] camera stopped:", repr(ex))
                self.unlock()

        def rotate_cam(self, deg):
            self.swing_to += math.radians(deg)

        def cam_behind(self):
            self.swing = wrap(self.swing)        # кратчайшим путём
            self.swing_to = 0.0

        # ======================= ВВОД =======================
        # Подписок на события нет: Isaac Sim не доставляет их, когда активно текстовое поле,
        # а навигация камеры может забрать их себе. Каждый кадр читаем состояние клавиш и мыши,
        # поэтому скрипт ничего не перехватывает и не мешает управлению видом.
        def key_down(self, *keys):
            kb = self.appwin.get_keyboard()
            return any(self.inp.get_keyboard_value(kb, k) > 0 for k in keys)

        def mouse_down(self, button):
            return self.inp.get_mouse_value(self.appwin.get_mouse(), button) > 0

        def mouse_pos(self):
            p = self.inp.get_mouse_coords_pixel(self.appwin.get_mouse())
            k = ui.Workspace.get_dpi_scale() or 1.0
            return p[0] / k, p[1] / k

        def ws_allowed(self):
            """W/S: только при закреплённой камере, без Ctrl/Alt/Shift и правой кнопки, не во время набора текста."""
            K = carb.input.KeyboardInput
            if self.cam_sub is None or self.mouse_down(carb.input.MouseInput.RIGHT_BUTTON):
                return False
            if self.key_down(K.LEFT_CONTROL, K.RIGHT_CONTROL, K.LEFT_ALT, K.RIGHT_ALT,
                             K.LEFT_SHIFT, K.RIGHT_SHIFT, K.LEFT_SUPER, K.RIGHT_SUPER):
                return False
            # у части окон (WindowHandle) поля focused нет
            return not any(getattr(w, "focused", False) and w.visible and w.title not in WS_WINDOWS
                           for w in ui.Workspace.get_windows())

        def on_input(self, _=None):
            try:
                self.poll_input()
            except Exception as ex:
                self.kb.clear()
                self.release_joy()
                if not getattr(self, "input_err", None):
                    self.input_err = repr(ex)
                    print("[DRONE] input error:", self.input_err)

        def poll_input(self):
            K, M = carb.input.KeyboardInput, carb.input.MouseInput
            focused = self.appwin.is_focused()
            # окно потеряло фокус (Alt+Tab): отпускание клавиши может не прийти - сбрасываем всё
            lost = self.was_focused and not focused
            self.was_focused = self.was_focused or focused
            held = set()
            if not lost:
                names = []
                for key, code, name in ((K.PAGE_UP, "U", "Page Up"), (K.PAGE_DOWN, "D", "Page Down")):
                    if self.key_down(key):
                        held.add(code)
                        names.append(name)
                w, st = self.key_down(K.W), self.key_down(K.S)
                if (w or st) and self.ws_allowed():
                    held |= ({"U"} if w else set()) | ({"D"} if st else set())
                    names.append("W" if w else "S")
                if names and not self.key_seen:
                    self.key_seen = True
                    print(f"[DRONE] KEYBOARD OK: first key received ({names[0]})")
            self.kb = held

            # отпускание мыши определяем и по её состоянию: оно надёжнее события
            self.up_frames = 0 if self.mouse_down(M.LEFT_BUTTON) else self.up_frames + 1
            if lost or self.up_frames >= 3:
                if self.drag:
                    self.release_joy()
                if self.btn_held:
                    self.keys.clear()
                    self.btn_held = False
            if self.drag:
                self.move_joy()
            self.update_joy_text()
            self.place_windows()

        def press(self, key):
            self.keys.add(key)
            self.btn_held, self.up_frames = True, 0

        # ======================= ДЖОЙСТИК =======================
        def joy_command(self):
            """(скорость м/с, угол вправо от направления 'вперёд' в радианах)"""
            x, y = self.joy
            r = min(math.hypot(x, y), 1.0)
            if r < DEAD:
                return 0.0, 0.0
            return V_JOY * (r - DEAD) / (1 - DEAD), math.atan2(x, y)

        def press_joy(self):
            self.drag, self.up_frames = True, 0
            self.move_joy()

        def move_joy(self):
            mx, my = self.mouse_pos()
            a = self.joy_area
            dx = mx - (a.screen_position_x + a.computed_width / 2)
            dy = my - (a.screen_position_y + a.computed_height / 2)
            n = math.hypot(dx, dy)
            if n > TRAVEL:
                dx, dy = dx * TRAVEL / n, dy * TRAVEL / n
            self.set_joy(dx / TRAVEL, -dy / TRAVEL)

        def release_joy(self):
            self.drag = False
            self.set_joy(0.0, 0.0)

        def set_joy(self, x, y):
            self.joy = (x, y)
            if self.knob:
                self.knob.offset_x = ui.Pixel((JOY - KNOB) / 2 + x * TRAVEL)
                self.knob.offset_y = ui.Pixel((JOY - KNOB) / 2 - y * TRAVEL)

        def update_joy_text(self):
            if not self.joy_label:
                return
            spd, ang = self.joy_command()
            ref = "CAMERA" if self.cam_sub is not None else "NOSE"
            if spd > 0:
                txt = f"{spd:.1f} m/s  {DIRS[round(math.degrees(ang) / 45) % 8]}\nrelative to {ref}"
            else:
                txt = f"0.0 m/s  HOVER\nrelative to {ref}"
            if self.joy_label.text != txt:
                self.joy_label.text = txt

        def place_windows(self):
            """Джойстик - слева внизу вьюпорта, пульт - справа вверху (не перекрываются).
            Окно, которое пользователь передвинул сам, больше не трогаем."""
            vp = ui.Workspace.get_window("Viewport")
            if not vp or self.drag or self.btn_held or vp.width < JOY_W or vp.height < JOY_H:
                return
            x, y, w, h = rect = (vp.position_x, vp.position_y, vp.width, vp.height)
            for name, win, pos in (("joy", self.joy_win, (x + 30, y + h - JOY_H - 30)),
                                   ("panel", self.win, (x + max(w - 330 - 30, 0), y + 60))):
                if not win:
                    continue
                old_rect, old = self.placed.get(name, (None, None))
                if rect == old_rect:
                    continue
                if old and max(abs(win.position_x - old[0]), abs(win.position_y - old[1])) > 2:
                    continue
                win.position_x, win.position_y = pos
                self.placed[name] = (rect, pos)

        def build_joystick(self):
            flags = (ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SCROLLBAR | ui.WINDOW_FLAGS_NO_RESIZE
                     | ui.WINDOW_FLAGS_NO_COLLAPSE)
            self.joy_win = ui.Window("Drone Joystick", ui.DockPreference.DISABLED, width=JOY_W, height=JOY_H,
                                     position_x=80, position_y=500, flags=flags)
            # цвета в формате AABBGGRR: окно, круг и ручка полупрозрачные
            self.joy_win.frame.set_style({"Window": {"background_color": 0x60202020}})
            with self.joy_win.frame:
                with ui.VStack(spacing=4):
                    with ui.HStack(height=JOY):
                        ui.Spacer()
                        self.joy_area = ui.ZStack(width=JOY, height=JOY)
                        with self.joy_area:
                            ui.Circle(radius=JOY / 2 - 1, size_policy=ui.CircleSizePolicy.FIXED,
                                      alignment=ui.Alignment.CENTER,
                                      style={"background_color": 0x50FFFFFF, "border_color": 0xC0FFFFFF,
                                             "border_width": 2})
                            self.knob = ui.Placer(offset_x=ui.Pixel((JOY - KNOB) / 2),
                                                  offset_y=ui.Pixel((JOY - KNOB) / 2))
                            with self.knob:
                                ui.Circle(width=KNOB, height=KNOB, radius=KNOB / 2 - 1,
                                          size_policy=ui.CircleSizePolicy.FIXED, alignment=ui.Alignment.CENTER,
                                          style={"background_color": 0xD0FFB040, "border_color": 0xFFFFFFFF,
                                                 "border_width": 2})
                            # прозрачная кнопка сверху ловит мышь, чтобы вместо ручки не двигалось окно
                            hit = ui.InvisibleButton(width=JOY, height=JOY)
                            hit.set_mouse_pressed_fn(lambda x, y, b, m: self.press_joy() if b == 0 else None)
                            hit.set_mouse_released_fn(lambda x, y, b, m: self.release_joy() if b == 0 else None)
                        ui.Spacer()
                    self.joy_label = ui.Label("", height=34, alignment=ui.Alignment.CENTER)

        # ======================= ПУЛЬТ =======================
        def build_ui(self):
            flags = ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SCROLLBAR | ui.WINDOW_FLAGS_NO_RESIZE
            self.win = ui.Window("Drone Control", ui.DockPreference.DISABLED, width=330, height=PANEL_H,
                                 position_x=80, position_y=120, flags=flags)

            def hold_row(row):
                with ui.HStack(spacing=5, height=40):
                    for text, key in row:
                        b = ui.Button(text)
                        b.set_mouse_pressed_fn(lambda x, y, btn, mod, k=key: self.press(k) if btn == 0 else None)
                        b.set_mouse_released_fn(
                            lambda x, y, btn, mod, k=key: self.keys.discard(k) if btn == 0 else None)

            def on_collapsed(collapsed):
                if self.win:
                    self.win.height = PANEL_H if collapsed else PANEL_H_OPEN

            with self.win.frame:
                with ui.VStack(spacing=5):
                    self.lock_btn = ui.Button(TXT_LOCK, height=42, clicked_fn=self.toggle_lock)
                    with ui.HStack(spacing=5, height=28):
                        ui.Button("CAM LEFT", clicked_fn=lambda: self.rotate_cam(-45))
                        ui.Button("BEHIND", clicked_fn=self.cam_behind)
                        ui.Button("CAM RIGHT", clicked_fn=lambda: self.rotate_cam(45))
                    hold_row((("TURN LEFT", "TL"), ("TURN RIGHT", "TR")))
                    self.label = ui.Label(self.info, height=18)
                    self.backup = ui.CollapsableFrame("Backup buttons (hold to move)", collapsed=True, height=0)
                    self.backup.set_collapsed_changed_fn(on_collapsed)
                    with self.backup:
                        with ui.VStack(spacing=5, height=0):
                            hold_row((("UP", "U"), ("FORWARD", "F"), ("DOWN", "D")))
                            hold_row((("LEFT", "L"), ("BACK", "B"), ("RIGHT", "R")))
                            ui.Label("Page Up / Page Down (or W / S with locked camera)", height=18)

        def start(self):
            ok = self.prepare()
            if not ok:
                self.info = "Drone is not ready - see Console"
            self.phys_sub = get_physx_interface().subscribe_physics_on_step_events(self.on_step, True, 0)
            self.stop_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.timeline.GLOBAL_EVENT_STOP, on_event=self.on_stop, observer_name="drone_sim.stop")
            self.build_ui()
            self.build_joystick()
            self.input_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE, on_event=self.on_input, observer_name="drone_sim.input")
            print("[DRONE] Joystick = fly, Page Up / Page Down = altitude (W / S too when the camera is locked)")
            print("[DRONE] Ready." if ok else "[DRONE] NOT ready.")

        def close(self):
            self.phys_sub = self.stop_sub = self.cam_sub = self.input_sub = None
            self.keys.clear()
            self.kb.clear()
            self.drag, self.joy = False, (0.0, 0.0)
            self.label = self.lock_btn = self.joy_label = self.knob = self.joy_area = self.backup = None
            for w in (self.win, self.joy_win):
                if w:
                    w.destroy()
            self.win = self.joy_win = None

    cleanup()
    builtins._drone_sim = DroneSim()
    builtins._drone_sim.start()


_drone_sim_main(globals())
