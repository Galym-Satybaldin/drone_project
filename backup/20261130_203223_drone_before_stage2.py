# Drone Sim: VTOL quadplane physics + camera + controls (Isaac Sim 6.2).
# Loaded by autostart.py. To run it by hand in Script Editor:
#   exec(open("/home/aybergen/drone_project/scripts/drone.py").read())
import builtins

# =====================================================================================
#  CONFIG - all physical values are here. Change them to match your real design.
#  Units: kg, m, s, N, degrees. Body axes: X = nose, Y = left, Z = up.
# =====================================================================================
_DRONE_SIM_CONFIG = {
    # ---------- STAGE 1: hover (used now)
    "mass": 14.5,                  # total mass. If changed, base_link mass/inertia are adjusted (not saved to file)
    "gravity": 9.81,
    "motors": {                    # spin seen from above. Two CW + two CCW, the same spin on each diagonal
        "FL": ("prop_front_left", "CW"),
        "FR": ("prop_front_right", "CCW"),
        "RL": ("prop_rear_left", "CCW"),
        "RR": ("prop_rear_right", "CW"),
    },
    "motor_max_thrust": None,      # N per motor. None = 2 x hover thrust (mass * gravity / 4)
    "motor_torque_per_thrust": 0.02,   # k: reaction torque = k * thrust, N*m per N (estimate)
    "motor_time_constant": 0.05,   # motor response delay, s (estimate)
    "prop_visual_rev_per_s": 6.0,  # VISUAL spin at max thrust (real speed would only flicker at 60 fps)

    "max_speed": 10.0,             # joystick at the edge = this speed, m/s
    "max_tilt": 20.0,              # the most tilt used to speed up, hold speed and brake
    "speed_pid": {"vel": 1.2, "int": 0.4},   # speed error -> tilt. "int" finds the tilt that balances the drag
    "max_jerk": 12.0,              # how fast the tilt command may change, m/s3
    "climb_speed": 2.0,            # m/s
    "yaw_rate": 25.0,              # deg/s
    "yaw_accel": 10.0,             # deg/s2. Reaction torque is weak, so yaw is slow
    "alt_pid": {"pos": 1.2, "vel": 3.0, "int": 1.0},    # height -> climb speed -> acceleration
    # angle -> rotation speed -> angular acceleration. Each value: roll, pitch, yaw
    "att_pid": {"angle": (3.5, 3.5, 1.2), "rate": (10.0, 10.0, 3.0), "int": (4.0, 4.0, 0.5)},
    "pos_hold": {"pos": 0.6, "vel": 1.2},               # after you release the joystick

    # ---------- AIR DRAG (used now, estimates). No wind yet. Wing lift and wing drag come in STAGE 2
    "air_density": 1.225,          # kg/m3
    "body_cda": (0.08, 0.25, 0.10),    # drag coefficient * area, m2: along the nose, sideways, up/down (no wing)
    "rotor_drag": 0.36,            # N per m/s for each lift propeller at hover thrust

    # ---------- STAGE 2: plane mode (NOT USED YET - put your real values here)
    "pusher": {"link": "prop_pusher", "max_thrust": None},
    "wing": {"area": None, "span": None, "cl0": None, "cl_alpha": None, "cl_max": None,
             "cd0": None, "oswald": None},
    "surfaces": {"joints": ("aileron_left", "aileron_right", "elevator", "rudder"), "max_angle": 25.0},
    # ---------- STAGE 3: automatic transition (NOT USED YET)
    "transition": {"stall_speed": None, "full_plane_speed": None},
}


def _drone_sim_main(caller_ns, _DRONE_SIM_CONFIG):
    import math
    import carb
    import carb.eventdispatcher
    import carb.input
    import carb.windowing
    import ctypes
    import os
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
    CFG = _DRONE_SIM_CONFIG
    G = CFG["gravity"]
    BTN_STICK = 0.5                          # backup buttons = half joystick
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
    JOY_W, JOY_H = 212, 284
    PANEL_W, PANEL_H, PANEL_H_OPEN = 330, 372, 506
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

    class X11Keys:
        """Физическое состояние клавиш прямо от X-сервера (XQueryKeymap).
        Не зависит от событий окна, omni.ui и метода ввода. Своё отдельное соединение, только чтение."""
        SYMS = {"PAGE_UP": (0xFF55,), "PAGE_DOWN": (0xFF56,), "UP": (0xFF52,), "DOWN": (0xFF54,),
                "NUMPAD_9": (0xFF9A,), "NUMPAD_3": (0xFF9B,), "NUMPAD_8": (0xFF97,), "NUMPAD_2": (0xFF99,),
                "W": (0x77,), "S": (0x73,), "Q": (0x71,), "E": (0x65,)}

        def __init__(self, name=None):
            self.dpy, self.codes, self.bits = None, {}, bytes(32)
            if not (name or os.environ.get("DISPLAY")):
                return
            try:
                x = self.x = ctypes.PyDLL("libX11.so.6")
                P, UL, I = ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int
                x.XOpenDisplay.restype, x.XOpenDisplay.argtypes = P, [ctypes.c_char_p]
                x.XKeysymToKeycode.restype, x.XKeysymToKeycode.argtypes = ctypes.c_ubyte, [P, UL]
                x.XQueryKeymap.argtypes = [P, ctypes.c_char_p]
                x.XCloseDisplay.argtypes = [P]
                x.XDefaultRootWindow.restype, x.XDefaultRootWindow.argtypes = UL, [P]
                x.XInternAtom.restype, x.XInternAtom.argtypes = UL, [P, ctypes.c_char_p, I]
                x.XFree.argtypes = [P]
                x.XGetWindowProperty.argtypes = [P, UL, UL, ctypes.c_long, ctypes.c_long, I, UL, P, P, P, P, P]
                self.dpy = x.XOpenDisplay(name.encode() if name else None)
                if self.dpy:
                    self.root = x.XDefaultRootWindow(self.dpy)
                    self.atom = x.XInternAtom(self.dpy, b"_NET_ACTIVE_WINDOW", 0)
                    for key, syms in self.SYMS.items():
                        self.codes[key] = {c for c in (x.XKeysymToKeycode(self.dpy, q) for q in syms) if c}
            except Exception as ex:
                print("[DRONE] X11 keyboard is not available:", repr(ex))
                self.dpy = None

        def read(self):
            if self.dpy:
                buf = ctypes.create_string_buffer(32)
                self.x.XQueryKeymap(self.dpy, buf)
                self.bits = buf.raw

        def down(self, key):
            return any(self.bits[c >> 3] & (1 << (c & 7)) for c in self.codes.get(key, ()))

        def active_window(self):
            """Номер активного окна рабочего стола (0 - неизвестно)."""
            if not self.dpy:
                return 0
            typ, n, rest = ctypes.c_ulong(), ctypes.c_ulong(), ctypes.c_ulong()
            fmt, data = ctypes.c_int(), ctypes.c_void_p()
            b = ctypes.byref
            bad = self.x.XGetWindowProperty(self.dpy, self.root, self.atom, 0, 1, 0, 33,   # 33 = XA_WINDOW
                                            b(typ), b(fmt), b(n), b(rest), b(data))
            val = 0
            if data.value:
                if not bad and n.value and fmt.value == 32:
                    val = ctypes.cast(data, ctypes.POINTER(ctypes.c_ulong))[0]
                self.x.XFree(data)
            return val

        def close(self):
            if self.dpy:
                self.x.XCloseDisplay(self.dpy)
            self.dpy, self.bits = None, bytes(32)

    # ======================= FORCE MODELS =======================
    # A force model has: reset() and wrench(v_body) -> ([(force_body, point_body), ...], torque_body).
    # STAGE 2 adds two more models to DroneSim.models: Pusher and Wing (lift, drag, control surfaces).
    class LiftMotors:
        """4 lift motors: mixer, thrust limits, motor delay, thrust and reaction torque."""

        def __init__(self, pos, com, mass):
            self.names = list(CFG["motors"])
            self.pos = np.array([pos[n] for n in self.names])          # in base_link axes
            self.spin = np.array([1.0 if CFG["motors"][n][1] == "CCW" else -1.0 for n in self.names])
            self.k = CFG["motor_torque_per_thrust"]
            self.hover = mass * G / 4
            self.max = CFG["motor_max_thrust"] or 2 * self.hover
            arm = self.pos - com
            # rows: total thrust, roll torque, pitch torque, yaw torque (the reaction is opposite to the spin)
            A = np.array([np.ones(4), arm[:, 1], -arm[:, 0], -self.spin * self.k])
            if np.linalg.cond(A * np.array([[1], [1 / 0.4], [1 / 0.4], [1 / self.k]])) > 50:
                raise ValueError("motor layout cannot control roll and yaw separately: check the spin directions")
            self.inv = np.linalg.inv(A)
            self.trim = self.inv @ np.array([mass * G, 0, 0, 0])       # level hover thrust of each motor
            self.reset()

        def reset(self):
            self.cmd, self.thrust = np.zeros(4), np.zeros(4)
            self.saturated = False

        def start_hover(self):
            self.cmd, self.thrust = self.trim.copy(), self.trim.copy()

        def mix(self, total, torque):
            """Total thrust + torque -> 4 thrusts inside 0..max. Priority: roll/pitch, then thrust, then yaw."""
            one = self.inv[:, 0]
            rp = self.inv[:, 1] * torque[0] + self.inv[:, 2] * torque[1]
            yaw = self.inv[:, 3] * torque[2]
            scale = 1.0
            for _ in range(30):
                lo, hi = float(np.max(-scale * rp / one)), float(np.min((self.max - scale * rp) / one))
                if lo <= hi:
                    break
                scale *= 0.8
            t = float(np.clip(total, lo, hi))
            f, ys = one * t + scale * rp, 1.0
            for a, b in zip(f, yaw):
                if b > 1e-9:
                    ys = min(ys, (self.max - a) / b)
                elif b < -1e-9:
                    ys = min(ys, -a / b)
            ys = max(ys, 0.0)
            self.saturated = scale < 1 or ys < 1 or abs(t - total) > 1e-6
            self.cmd = np.clip(f + ys * yaw, 0.0, self.max)

        def off(self):
            self.cmd, self.saturated = np.zeros(4), False

        def update(self, dt):
            self.thrust += (self.cmd - self.thrust) * (1 - math.exp(-dt / CFG["motor_time_constant"]))

        def wrench(self, v_body):
            forces = [(np.array([0.0, 0.0, f]), q) for f, q in zip(self.thrust, self.pos)]
            return forces, np.array([0.0, 0.0, float(np.sum(-self.spin * self.k * self.thrust))])

    class AirDrag:
        """Body drag (grows with speed squared, at the centre of mass) + drag of the 4 spinning lift propellers."""

        def __init__(self, motors, com):
            self.motors, self.com = motors, com
            self.cda = np.array(CFG["body_cda"], float)

        def reset(self):
            pass

        def wrench(self, v_body):
            body = -0.5 * CFG["air_density"] * self.cda * float(np.linalg.norm(v_body)) * v_body
            flat = np.array([v_body[0], v_body[1], 0.0])
            spin = np.sqrt(np.maximum(self.motors.thrust, 0.0) / self.motors.hover)    # propeller speed, 1 = hover
            forces = [(-CFG["rotor_drag"] * w * flat, q) for w, q in zip(spin, self.motors.pos)]
            return [(body, self.com)] + forces, np.zeros(3)

    # ======================= CONTROLLERS =======================
    # A controller has: reset(), start(state), update(state, pilot, dt). It only sets actuator commands.
    # STAGE 2 adds PlaneController. STAGE 3 adds AutoController, which blends both by airspeed.
    class HoverController:
        """Joystick = speed, reached by tilting. Altitude PID + attitude PID -> motor mixer."""

        def __init__(self, motors, mass, inertia):
            self.motors, self.m, self.J = motors, mass, inertia
            self.reset()

        def reset(self):
            self.int_v = np.zeros(2)         # extra acceleration that balances the air drag
            self.a = np.zeros(2)             # smooth horizontal acceleration command = tilt command
            self.hold_xy = self.hold_z = self.yaw = None
            self.yaw_rate = self.vz_cmd = self.int_z = self.t_low = 0.0
            self.int_att = np.zeros(3)
            self.was_vertical = self.landed = False
            self.mode = "HOVER"

        def start(self, st):
            self.reset()
            self.hold_xy, self.hold_z, self.yaw = st["p"][:2].copy(), float(st["p"][2]), st["yaw"]
            self.motors.start_hover()

        def tilt_command(self, st, stick, dt):
            p, v = st["p"], st["v"]
            a_max = G * math.tan(math.radians(CFG["max_tilt"]))
            if np.any(stick):
                self.hold_xy = None
                k = CFG["speed_pid"]
                e = stick * CFG["max_speed"] - v[:2]
                a = k["vel"] * e + self.int_v
                if np.linalg.norm(a) < a_max:    # no build-up while the tilt is at its limit
                    self.int_v = self.int_v + k["int"] * e * dt
                    self.int_v = self.int_v * min(1.0, 3.0 / max(float(np.linalg.norm(self.int_v)), 1e-6))
            else:                            # joystick released: brake, then hold the position
                self.int_v = np.zeros(2)     # no drag to balance when the drone stands still
                k = CFG["pos_hold"]
                if self.hold_xy is None and np.linalg.norm(v[:2]) < 0.3:
                    self.hold_xy = p[:2].copy()
                v_des = np.zeros(2)
                if self.hold_xy is not None:
                    v_des = k["pos"] * (self.hold_xy - p[:2])
                    v_des *= min(1.0, 2.0 / max(float(np.linalg.norm(v_des)), 1e-6))
                a = k["vel"] * (v_des - v[:2])
            a = a * min(1.0, a_max / max(float(np.linalg.norm(a)), 1e-6))
            d = a - self.a
            self.a = self.a + d * min(1.0, CFG["max_jerk"] * dt / max(float(np.linalg.norm(d)), 1e-9))

        def update(self, st, pilot, dt):
            p, v, R, om = st["p"], st["v"], st["R"], st["om"]
            up = pilot["climb"]
            if R[2, 2] < 0.2:                # more than 78 deg of tilt: motors off
                self.mode = "CRASHED - press Stop"
                self.motors.off()
                return
            if self.mode.startswith("CRASHED"):
                self.motors.off()
                return

            # landed: holding "down" while the drone can't go lower -> motors off until "up"
            stuck = up < 0 and abs(v[2]) < 0.1 and self.vz_cmd < -0.5
            self.t_low = self.t_low + dt if stuck else 0.0
            if self.t_low > 0.7:
                self.landed = True
            if self.landed:
                if up <= 0:
                    self.mode = "HOVER (LANDED)"
                    self.motors.off()
                    return
                self.start_from_ground(st)
            self.mode = "HOVER"

            # ---- altitude PID -> total thrust
            k = CFG["alt_pid"]
            self.vz_cmd += float(np.clip(up * CFG["climb_speed"] - self.vz_cmd, -4.0 * dt, 4.0 * dt))
            if up:
                self.hold_z = float(np.clip(self.hold_z + self.vz_cmd * dt, p[2] - 1.0, p[2] + 1.0))
            elif self.was_vertical:
                self.hold_z = float(p[2] + 0.4 * v[2])
            self.was_vertical = bool(up)
            ez = self.hold_z - p[2]
            vz = (self.vz_cmd if up else 0.0) + float(np.clip(k["pos"] * ez, -1.5, 1.5))
            if not up and not self.motors.saturated:
                self.int_z = float(np.clip(self.int_z + k["int"] * ez * dt, -2.0, 2.0))
            az = float(np.clip(k["vel"] * (vz - v[2]) + self.int_z, -4.0, 4.0))
            total = self.m * (G + az) / max(R[2, 2], 0.5)        # more thrust when tilted

            # ---- joystick -> target speed -> tilt, keys -> target yaw
            self.tilt_command(st, pilot["stick"], dt)
            dr = math.radians(CFG["yaw_accel"]) * dt
            self.yaw_rate += float(np.clip(pilot["yaw"] * math.radians(CFG["yaw_rate"]) - self.yaw_rate, -dr, dr))
            lag = wrap(self.yaw - st["yaw"])
            if abs(lag) < math.radians(25) or lag * self.yaw_rate < 0:
                self.yaw = wrap(self.yaw + self.yaw_rate * dt)
            zb = np.array([self.a[0], self.a[1], G])
            zb /= np.linalg.norm(zb)
            yb = np.cross(zb, [math.cos(self.yaw), math.sin(self.yaw), 0.0])
            yb /= np.linalg.norm(yb)
            E = R.T @ np.column_stack([np.cross(yb, zb), yb, zb])
            ang = math.acos(float(np.clip((np.trace(E) - 1) / 2, -1, 1)))
            vee = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
            err = vee * (ang / (2 * math.sin(ang)) if 1e-4 < ang < 3.1 else 0.5)

            # ---- attitude PID: angle -> rotation speed -> torque
            k = CFG["att_pid"]
            e_rate = np.array(k["angle"]) * err + R.T @ np.array([0.0, 0.0, self.yaw_rate]) - om
            if not self.motors.saturated:
                self.int_att = np.clip(self.int_att + np.array(k["int"]) * e_rate * dt, -1.0, 1.0)
            acc = np.array(k["rate"]) * e_rate + self.int_att
            self.motors.mix(total, self.J @ acc + np.cross(om, self.J @ om))

        def start_from_ground(self, st):
            self.landed, self.t_low = False, 0.0
            self.int_att[:], self.a[:], self.int_v[:] = 0.0, 0.0, 0.0
            self.int_z = self.vz_cmd = self.yaw_rate = 0.0
            self.hold_xy, self.hold_z, self.yaw = st["p"][:2].copy(), float(st["p"][2]), st["yaw"]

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
            self.x11 = X11Keys()
            self.native_win = self.native_id()
            self.filter_sub = None
            self.hidden_keys = set()     # keys that fly the drone now, so Isaac Sim must not see them
            self.arrows_on = False       # стрелки сейчас управляют дроном
            self.eaten = set()           # стрелки, нажатие которых скрыто от Isaac Sim
            self.alt_label = None
            self.view_yaw = 0.0
            self.placed = {}             # окно -> (размеры вьюпорта, наша позиция)
            self.params = None
            self.phys_sub = self.stop_sub = self.cam_sub = self.input_sub = None
            self.win = self.lock_btn = self.label = None
            self.joy_win = self.joy_area = self.knob = self.joy_label = None
            self.inp = carb.input.acquire_input_interface()
            self.appwin = omni.appwindow.get_default_app_window()
            self.info = "Press Play to fly"
            self.motors = self.ctrl = None
            self.models, self.controllers = [], {}
            self.flight_mode = "HOVER"       # STAGE 3: HOVER / AUTO / PLANE
            self.tel, self.bars, self.tel_labels = None, {}, {}
            self.spin_sent = None
            self.swing_to = 0.0
            self.swing = 0.0
            self.bottom = 0.0
            self.reset()

        # ======================= ПОЛЁТ =======================
        def reset(self):
            self.keys.clear()
            self.last = None
            self.vel = np.zeros(3)
            self.tel = None
            self.ticks = 0
            for x in [*self.models, *self.controllers.values()]:
                x.reset()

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
            if stopped:
                # remove our own changes from an earlier run, so we start from the model's values
                ses = st.GetSessionLayer().GetPrimAtPath(BASE)
                for n in ("physics:mass", "physics:diagonalInertia"):
                    if ses and n in ses.properties:
                        ses.RemoveProperty(ses.properties[n])
                self.fit_mass(st, base)
            inv, m_sum, com = M0.GetInverse(), 0.0, np.zeros(3)
            parts = []
            for p in Usd.PrimRange(base):
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    api = UsdPhysics.MassAPI(p)
                    m, c = api.GetMassAttr().Get() or 0.0, api.GetCenterOfMassAttr().Get()
                    M = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * inv
                    c = np.array(M.Transform(Gf.Vec3d(c) if c is not None else Gf.Vec3d(0)))
                    com += m * c
                    m_sum += m
                    q = api.GetPrincipalAxesAttr().Get()
                    q = Gf.Quatd(q) if q is not None and q.GetLength() > 0.5 else Gf.Quatd(1)
                    ax = np.array([M.TransformDir(Gf.Rotation(q).TransformDir(Gf.Vec3d(*e))) for e in np.eye(3).tolist()])
                    d_i = api.GetDiagonalInertiaAttr().Get()
                    parts.append((m, c, ax.T @ np.diag([float(x) for x in d_i or (0, 0, 0)]) @ ax))
            if m_sum <= 0:
                print("[DRONE] drone mass is zero")
                return False
            if abs(m_sum - CFG["mass"]) > 0.01:
                print(f"[DRONE] mass is {m_sum:.2f} kg but the config says {CFG['mass']}. Press Stop and run again.")
                return False
            com = com / m_sum
            J = sum(I + m * ((c - com) @ (c - com) * np.eye(3) - np.outer(c - com, c - com)) for m, c, I in parts)
            self.params = dict(m=m_sum, com=com, J=J)
            # ---- lift motors: positions come from the model
            pos = {}
            for n, (link, spin) in CFG["motors"].items():
                lp, jp = st.GetPrimAtPath(f"{BASE}/{link}"), st.GetPrimAtPath(f"{DRONE}/Physics/{link}_joint")
                if not lp or not jp:
                    print("[DRONE] propeller link or joint not found:", link)
                    return False
                q0 = UsdPhysics.Joint(jp).GetLocalPos0Attr().Get()
                pos[n] = np.array([float(x) for x in q0])
            self.motors = LiftMotors(pos, com, m_sum)
            self.models = [self.motors, AirDrag(self.motors, com)]       # STAGE 2: + Pusher, Wing
            self.controllers = {"HOVER": HoverController(self.motors, m_sum, J)}   # STAGE 2/3: + PLANE, AUTO
            self.ctrl = self.controllers[self.flight_mode]
            print("[DRONE] Lift motors (position in base_link axes: X nose, Y left, Z up):")
            for n, f in zip(self.motors.names, self.motors.trim):
                print(f"[DRONE]   {n} {CFG['motors'][n][0]:<17} {np.round(pos[n], 4)} m  spin {CFG['motors'][n][1]:<3}  "
                      f"hover thrust {f:.1f} N")
            print(f"[DRONE] max thrust {self.motors.max:.1f} N per motor, inertia Ixx Iyy Izz = "
                  f"{np.round(np.diag(J), 2)} kg*m2")
            # ---- velocity drives that spin the propellers (session layer: not saved to the scene file)
            if stopped:
                with Usd.EditContext(st, st.GetSessionLayer()):
                    for n in self.motors.names:
                        jp = st.GetPrimAtPath(f"{DRONE}/Physics/{CFG['motors'][n][0]}_joint")
                        dr = UsdPhysics.DriveAPI.Apply(jp, "angular")
                        dr.CreateTypeAttr("force")
                        dr.CreateStiffnessAttr(0.0)
                        dr.CreateDampingAttr(0.0002)
                        dr.CreateMaxForceAttr(0.2)
                        dr.CreateTargetVelocityAttr(0.0)
            self.spin_sent = None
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
        def fit_mass(st, base):
            """Changes base_link so the total mass equals the config value (session layer only)."""
            api = UsdPhysics.MassAPI(base)
            total = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0.0
                        for p in Usd.PrimRange(base) if p.HasAPI(UsdPhysics.RigidBodyAPI))
            old = api.GetMassAttr().Get() or 0.0
            new = old + CFG["mass"] - total
            if abs(new - old) < 1e-3 or old <= 0:
                return
            if new <= 0:
                print("[DRONE] config mass is too small")
                return
            inertia = api.GetDiagonalInertiaAttr().Get()
            with Usd.EditContext(st, st.GetSessionLayer()):
                api.GetMassAttr().Set(new)
                if inertia is not None:
                    api.GetDiagonalInertiaAttr().Set(inertia * (new / old))
            print(f"[DRONE] total mass changed from {total:.2f} to {CFG['mass']:.2f} kg (config)")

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

        def pilot(self, yaw):
            """Joystick + buttons + keys -> pilot commands. Stick = world X/Y direction, length 0..1."""
            k = self.keys | self.kb
            r, ang = self.joy_command()
            a = (self.view_yaw if self.cam_sub is not None else yaw) - ang
            stick = r * np.array([math.cos(a), math.sin(a)])
            f, l = ("F" in k) - ("B" in k), ("L" in k) - ("R" in k)
            c, s = math.cos(yaw), math.sin(yaw)
            stick = stick + BTN_STICK * np.array([c * f - s * l, s * f + c * l])
            stick = stick / max(1.0, float(np.linalg.norm(stick)))
            return dict(stick=stick, climb=("U" in k) - ("D" in k), yaw=("TL" in k) - ("TR" in k))

        def push(self, force, point):
            """One real force (world axes, N) on base_link at a world point."""
            get_physx_simulation_interface().apply_force_at_pos(
                omni.usd.get_context().get_stage_id(), PhysicsSchemaTools.sdfPathToInt(BASE),
                carb.Float3(*map(float, force)), carb.Float3(*map(float, point)), "Force")

        def twist(self, torque, point):
            """Pure torque (world axes) as two equal and opposite forces 1 m apart. Their sum is zero."""
            n = float(np.linalg.norm(torque))
            if n < 1e-6:
                return
            t = torque / n
            u = np.cross(t, np.eye(3)[int(np.argmin(np.abs(t)))])
            u /= np.linalg.norm(u)
            f = np.cross(t, u) * n
            self.push(f, point + 0.5 * u)
            self.push(-f, point - 0.5 * u)

        def step(self, dt):
            pose = self.physx_pose() if self.ctrl and dt > 0 else None
            if pose is None:
                return
            p, R = pose
            yaw = math.atan2(R[1, 0], R[0, 0])
            com = self.params["com"]
            cw = p + R @ com
            if self.last is None or np.linalg.norm(p - self.last[0]) > 2.0:
                self.ctrl.start(dict(p=p, yaw=yaw))
                v, om = np.zeros(3), np.zeros(3)
            else:
                v = (cw - self.last[2]) / dt                             # speed of the centre of mass
                dR = self.last[1].T @ R
                om = np.array([dR[2, 1]-dR[1, 2], dR[0, 2]-dR[2, 0], dR[1, 0]-dR[0, 1]]) / (2 * dt)
            self.last, self.vel = (p, R, cw), v

            self.read_keys()                 # keys are polled on EVERY physics step
            self.ctrl.update(dict(p=p, v=v, R=R, om=om, yaw=yaw), self.pilot(yaw), dt)
            self.motors.update(dt)
            for model in self.models:        # every force acts where it is really produced
                forces, torque = model.wrench(R.T @ v)
                for f, q in forces:
                    self.push(R @ f, p + R @ q)
                self.twist(R @ torque, cw)

            self.ticks += 1
            if self.ticks % 3 == 0:
                self.spin_props()
            self.tel = dict(mode=self.ctrl.mode, alt=p[2], target=self.ctrl.hold_z, speed=float(np.linalg.norm(v[:2])),
                            vz=v[2], roll=math.degrees(math.atan2(R[2, 1], R[2, 2])),
                            pitch=math.degrees(math.asin(float(np.clip(R[2, 0], -1, 1)))),
                            yaw=math.degrees(yaw), thrust=self.motors.thrust.copy())

        def spin_props(self):
            """Visual propeller speed, proportional to thrust (joint velocity drives)."""
            w = self.motors.spin * self.motors.thrust / self.motors.max * CFG["prop_visual_rev_per_s"] * 360.0
            if self.spin_sent is not None and np.max(np.abs(w - self.spin_sent)) < 10.0:
                return
            self.spin_sent = w
            st = omni.usd.get_context().get_stage()
            with Usd.EditContext(st, st.GetSessionLayer()):
                for n, x in zip(self.motors.names, w):
                    st.GetPrimAtPath(f"{DRONE}/Physics/{CFG['motors'][n][0]}_joint").GetAttribute(
                        "drive:angular:physics:targetVelocity").Set(float(x))

        def update_panel(self):
            if not self.label:
                return
            t = self.tel
            if self.info.startswith("Error") or t is None:
                txt = [f"MODE: {self.flight_mode}   {self.info}", "Altitude -   Speed -", "Roll -   Pitch -   Yaw -"]
            else:
                txt = [f"MODE: {t['mode']}",
                       f"Altitude {t['alt']:.1f} m (target {t['target']:.1f})   Speed {t['speed']:.1f} m/s",
                       f"Roll {t['roll']:+.1f}   Pitch {t['pitch']:+.1f}   Yaw {t['yaw']:+.0f} deg"]
            for lab, x in zip((self.label, self.tel_labels["alt"], self.tel_labels["att"]), txt):
                if lab.text != x:
                    lab.text = x
            for i, (bar, lab) in enumerate(self.bars.values()):
                f = float(t["thrust"][i]) if t else 0.0
                part = f / self.motors.max
                bar.width = ui.Percent(max(0.5, min(100.0, 100 * part)))
                lab.text = f"{f:5.1f} N  {100 * part:3.0f}%"

        def on_stop(self, _=None):
            self.reset()
            self.spin_sent = None
            self.info = "Press Play to fly"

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

        def native_id(self):
            """X11-номер главного окна Isaac Sim (0 - неизвестно)."""
            try:
                cap = carb.windowing.acquire_windowing_interface().get_native_window(self.appwin.get_window())
                api = ctypes.pythonapi
                api.PyCapsule_GetName.restype, api.PyCapsule_GetName.argtypes = ctypes.c_char_p, [ctypes.py_object]
                api.PyCapsule_GetPointer.restype = ctypes.c_void_p
                api.PyCapsule_GetPointer.argtypes = [ctypes.py_object, ctypes.c_char_p]
                return api.PyCapsule_GetPointer(cap, api.PyCapsule_GetName(cap)) or 0
            except Exception:
                return 0

        def app_active(self):
            return self.appwin.is_focused() or bool(self.native_win and self.x11.active_window() == self.native_win)

        def drone_focus(self):
            """W/S и стрелки: джойстик зажат ИЛИ активно окно дрона/вьюпорт (не Stage, не набор текста)."""
            K = carb.input.KeyboardInput
            if self.key_down(K.LEFT_CONTROL, K.RIGHT_CONTROL, K.LEFT_ALT, K.RIGHT_ALT,
                             K.LEFT_SHIFT, K.RIGHT_SHIFT, K.LEFT_SUPER, K.RIGHT_SUPER):
                return False
            if self.drag:
                return True
            # у части окон (WindowHandle) поля focused нет
            return not any(getattr(w, "focused", False) and w.visible and w.title not in WS_WINDOWS
                           for w in ui.Workspace.get_windows())

        def read_keys(self):
            """Опрос клавиш высоты: состояние carb + физическое состояние от X-сервера."""
            K, M = carb.input.KeyboardInput, carb.input.MouseInput
            active = self.app_active()
            # ушли в другую программу: отпускание клавиши может не прийти, carb не верим
            use_carb = active or not self.was_focused
            self.was_focused = self.was_focused or active
            # X11 видит клавиши всегда, поэтому читаем его, только пока пользователь работает в Isaac Sim
            use_x11 = active or self.drag
            if use_x11:
                self.x11.read()
            focus = self.drone_focus()
            playing = omni.timeline.get_timeline_interface().is_playing()
            self.arrows_on = focus and playing
            ws = focus and (self.drag or self.cam_sub is not None) and not self.mouse_down(M.RIGHT_BUTTON)
            # Isaac Sim uses these too: Up = Select Parent, W/E/Q = move/rotate/select tools
            self.hidden_keys = (({K.UP, K.DOWN} if self.arrows_on else set())
                                | ({K.W, K.S, K.Q, K.E} if ws and playing else set()))
            held, first = set(), None
            for code, name, label, allowed in (
                    ("U", "PAGE_UP", "Page Up", True), ("D", "PAGE_DOWN", "Page Down", True),
                    ("U", "UP", "Arrow Up", self.arrows_on), ("D", "DOWN", "Arrow Down", self.arrows_on),
                    ("U", "NUMPAD_9", "Numpad 9", focus), ("D", "NUMPAD_3", "Numpad 3", focus),
                    ("U", "NUMPAD_8", "Numpad 8", focus), ("D", "NUMPAD_2", "Numpad 2", focus),
                    ("U", "W", "W", ws), ("D", "S", "S", ws),
                    ("TL", "Q", "Q", ws), ("TR", "E", "E", ws)):
                if not allowed:
                    continue
                by_carb = use_carb and self.key_down(getattr(K, name))
                by_x11 = use_x11 and self.x11.down(name)
                if by_carb or by_x11:
                    held.add(code)
                    first = first or (label, by_carb, by_x11)
            if first and not self.key_seen:
                self.key_seen = True
                print(f"[DRONE] KEYBOARD OK: first key received ({first[0]}), carb={first[1]}, X11={first[2]}, "
                      f"joystick held={self.drag}, window focused={self.appwin.is_focused()}")
            self.kb = held

        def on_key_filter(self, event, *_):
            """Hides a key from Isaac Sim ONLY while that key flies the drone. All other events pass."""
            try:
                if event.deviceType != carb.input.DeviceType.KEYBOARD:
                    return True
                e, T = event.event, carb.input.KeyboardEventType
                if e.type not in (T.KEY_PRESS, T.KEY_REPEAT, T.KEY_RELEASE):
                    return True
                if e.type == T.KEY_PRESS and e.input in self.hidden_keys:
                    self.eaten.add(e.input)
                hide = e.input in self.eaten
                if e.type == T.KEY_RELEASE:
                    self.eaten.discard(e.input)
                return not hide
            except Exception:
                return True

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
            M = carb.input.MouseInput
            self.read_keys()             # и каждый кадр: строка ALT работает и без Play

            # отпускание мыши определяем и по её состоянию: оно надёжнее события
            self.up_frames = 0 if self.mouse_down(M.LEFT_BUTTON) else self.up_frames + 1
            if self.up_frames >= 3:
                if self.drag:
                    self.release_joy()
                if self.btn_held:
                    self.keys.clear()
                    self.btn_held = False
            if self.drag:
                self.move_joy()
            self.update_joy_text()
            self.update_panel()
            self.place_windows()

        def press(self, key):
            self.keys.add(key)
            self.btn_held, self.up_frames = True, 0

        # ======================= ДЖОЙСТИК =======================
        def joy_command(self):
            """(speed command 0..1, angle to the right of 'forward' in radians)"""
            x, y = self.joy
            r = min(math.hypot(x, y), 1.0)
            if r < DEAD:
                return 0.0, 0.0
            return (r - DEAD) / (1 - DEAD), math.atan2(x, y)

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
                txt = f"TARGET {spd * CFG['max_speed']:.1f} m/s  {DIRS[round(math.degrees(ang) / 45) % 8]}\nrelative to {ref}"
            else:
                txt = f"STOP + HOLD POSITION\nrelative to {ref}"
            if self.joy_label.text != txt:
                self.joy_label.text = txt
            k = self.keys | self.kb
            alt = ("U" in k) - ("D" in k)
            txt = "ALT: " + ("UP" if alt > 0 else "DOWN" if alt < 0 else "HOLD")
            if self.alt_label.text != txt:
                self.alt_label.text = txt
                self.alt_label.style = {"color": 0xFFC0C0C0 if not alt else 0xFF60FF60 if alt > 0 else 0xFF40B0FF}

        def place_windows(self):
            """Джойстик - слева внизу вьюпорта, пульт - справа вверху (не перекрываются).
            Окно, которое пользователь передвинул сам, больше не трогаем."""
            vp = ui.Workspace.get_window("Viewport")
            if not vp or self.drag or self.btn_held or vp.width < JOY_W or vp.height < JOY_H:
                return
            x, y, w, h = rect = (vp.position_x, vp.position_y, vp.width, vp.height)
            for name, win, pos in (("joy", self.joy_win, (x + 30, y + h - JOY_H - 30)),
                                   ("panel", self.win, (x + max(w - PANEL_W - 30, 0), y + 60))):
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
                    self.alt_label = ui.Label("ALT: HOLD", height=18, alignment=ui.Alignment.CENTER)

        # ======================= ПУЛЬТ =======================
        def build_ui(self):
            flags = ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SCROLLBAR | ui.WINDOW_FLAGS_NO_RESIZE
            self.win = ui.Window("Drone Control", ui.DockPreference.DISABLED, width=PANEL_W, height=PANEL_H,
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
                    hold_row((("YAW LEFT (Q)", "TL"), ("YAW RIGHT (E)", "TR")))
                    self.label = ui.Label("", height=18)
                    self.tel_labels = {"alt": ui.Label("", height=18), "att": ui.Label("", height=18)}
                    ui.Label("Motor thrust (100% = max):", height=18)
                    self.bars = {}
                    for n, (_, spin) in CFG["motors"].items():
                        with ui.HStack(height=16, spacing=6):
                            ui.Label(f"{n} {spin}", width=52)
                            with ui.ZStack():
                                ui.Rectangle(style={"background_color": 0xFF202020})
                                with ui.HStack():
                                    bar = ui.Rectangle(width=ui.Percent(1), style={"background_color": 0xFFFFB040})
                                    ui.Spacer()
                            self.bars[n] = (bar, ui.Label("", width=96))
                    self.backup = ui.CollapsableFrame("Backup buttons (hold to move)", collapsed=True, height=0)
                    self.backup.set_collapsed_changed_fn(on_collapsed)
                    with self.backup:
                        with ui.VStack(spacing=5, height=0):
                            hold_row((("UP", "U"), ("FORWARD", "F"), ("DOWN", "D")))
                            hold_row((("LEFT", "L"), ("BACK", "B"), ("RIGHT", "R")))
                            ui.Label("Altitude: PgUp / PgDn or arrows.  Yaw: Q / E", height=18)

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
            self.filter_sub = self.inp.subscribe_to_input_events(self.on_key_filter, order=0)
            print("[DRONE] Joystick = speed (by tilting). Altitude: Page Up / Page Down or arrows (W / S too). Yaw: Q / E. "
                  f"X11 key polling: {'ON' if self.x11.dpy else 'OFF'}")
            print("[DRONE] Ready." if ok else "[DRONE] NOT ready.")

        def close(self):
            self.phys_sub = self.stop_sub = self.cam_sub = self.input_sub = None
            self.keys.clear()
            self.kb.clear()
            if self.filter_sub is not None:
                self.inp.unsubscribe_to_input_events(self.filter_sub)
                self.filter_sub = None
            self.x11.close()
            self.drag, self.joy = False, (0.0, 0.0)
            self.alt_label = self.ctrl = None
            self.bars, self.tel_labels = {}, {}
            self.label = self.lock_btn = self.joy_label = self.knob = self.joy_area = self.backup = None
            for w in (self.win, self.joy_win):
                if w:
                    w.destroy()
            self.win = self.joy_win = None

    cleanup()
    builtins._drone_sim = DroneSim()
    builtins._drone_sim.start()


_drone_sim_main(globals(), _DRONE_SIM_CONFIG)
