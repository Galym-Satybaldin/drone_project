# Управление VTOL-дроном + пульт omni.ui (Isaac Sim 6.2)
# Script Editor:  exec(open("/home/aybergen/drone_project/scripts/fly.py").read())
# Затем нажми Play. Повторный запуск безопасен: старый пульт и подписка удаляются.
import builtins


def _vtol_main():
    import math
    import carb
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from omni.physx import get_physx_interface, get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, Sdf, Usd, UsdGeom, UsdPhysics

    DRONE = "/World/stl_drone"
    BASE = DRONE + "/Geometry/base_link"
    LIFT = ["prop_front_left", "prop_front_right", "prop_rear_left", "prop_rear_right"]
    G = 9.81
    # --- настройки (оценки, не паспортные данные моторов!)
    F_LIFT_MAX = 60.0      # Н на один подъёмный винт
    F_PUSH_MAX = 40.0      # Н, толкающий винт
    TILT_MAX = math.radians(20)
    V_MAX, VZ_MAX, YAW_MAX = 8.0, 3.0, math.radians(45)
    INERTIA_PER_KG = np.array([1.9, 1.2, 3.0]) / 12.0   # оценка, умножается на массу
    KP_ATT, KD_ATT = 16.0, 7.2
    Z_TAKEOFF = 3.0

    class Ctl:
        def __init__(self):
            self.sub = self.ui_sub = self.win = self.label = None
            self.params = None
            self.reset()

        # ---------- команды пульта
        def reset(self):
            self.cmd = np.zeros(3)      # вперёд, влево, вверх (м/с)
            self.yaw_rate = 0.0
            self.hold = None            # точка удержания
            self.yaw_des = None
            self.last = None            # (pos, R) прошлого шага
            self.vel = np.zeros(3)
            self.info = "Нажми Play"

        def add(self, axis, dv):
            lim = VZ_MAX if axis == 2 else V_MAX
            self.cmd[axis] = float(np.clip(self.cmd[axis] + dv, -lim, lim))

        def turn(self, d):
            self.yaw_rate = float(np.clip(self.yaw_rate + d, -YAW_MAX, YAW_MAX))

        def hover(self):
            self.cmd[:] = 0.0
            self.yaw_rate = 0.0

        # ---------- подготовка сцены
        def prepare(self):
            st = omni.usd.get_context().get_stage()
            base = st.GetPrimAtPath(BASE) if st else None
            if not base:
                print(f"[VTOL] В сцене нет {BASE}. Открой /home/aybergen/drone_project/drone_city_vtol.usd")
                return False
            playing = not omni.timeline.get_timeline_interface().is_stopped()
            todo = []
            d = st.GetPrimAtPath(DRONE)
            vs = d.GetVariantSets()
            if vs.HasVariantSet("Physics") and vs.GetVariantSelection("Physics") != "physx":
                todo.append(("выбран вариант physx", lambda: vs.GetVariantSet("Physics").SetVariantSelection("physx")))
            j = st.GetPrimAtPath(DRONE + "/Physics/root_joint")
            if j and j.IsActive():
                todo.append(("root_joint отключён", lambda: j.SetActive(False)))
            spec = st.GetRootLayer().GetPrimAtPath(BASE)
            ops = spec.GetInfo("apiSchemas") if spec and spec.HasInfo("apiSchemas") else None
            if ops and "PhysicsArticulationRootAPI" in ops.deletedItems:
                def restore():
                    new = Sdf.TokenListOp()
                    new.prependedItems = ops.prependedItems
                    new.appendedItems = ops.appendedItems
                    new.deletedItems = [x for x in ops.deletedItems if x != "PhysicsArticulationRootAPI"]
                    spec.SetInfo("apiSchemas", new)
                todo.append(("RemoveAPI отменён, артикуляция восстановлена", restore))
            if todo and playing:
                print("[VTOL] Нажми Stop и запусти скрипт ещё раз - нужно исправить сцену:", [t[0] for t in todo])
                return False
            with Usd.EditContext(st, st.GetRootLayer()):
                for text, fn in todo:
                    fn()
                    print("[VTOL] Исправлено в открытой сцене:", text)
            base = st.GetPrimAtPath(BASE)
            if not base.HasAPI(UsdPhysics.RigidBodyAPI):
                print("[VTOL] У base_link нет RigidBodyAPI - физика дрона не загружена")
                return False
            scale = [(Usd.TimeCode.Default(), UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))][0][1]
            s = [scale.GetRow3(i).GetLength() for i in range(3)]
            if max(abs(x - 1) for x in s) > 1e-3:
                print(f"[VTOL] ВНИМАНИЕ: масштаб дрона {s}, должен быть 1,1,1 - верни Scale=1, иначе физика неверная")
                return False
            # масса, центр масс и положения винтов в системе base_link
            inv = scale.GetInverse()
            m_sum, com, pos = 0.0, np.zeros(3), {}
            for p in Usd.PrimRange(base):
                if not p.HasAPI(UsdPhysics.RigidBodyAPI):
                    continue
                api = UsdPhysics.MassAPI(p)
                m, c = api.GetMassAttr().Get() or 0.0, api.GetCenterOfMassAttr().Get()
                M = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) * inv
                pos[p.GetName()] = np.array(M.ExtractTranslation())
                com += m * np.array(M.Transform(c if c is not None else (0, 0, 0)))
                m_sum += m
            com /= m_sum
            r = np.array([pos[n] for n in LIFT])
            # строки: суммарная тяга, момент X, момент Y относительно центра масс
            A = np.vstack([np.ones(4), r[:, 1] - com[1], -(r[:, 0] - com[0])])
            self.params = dict(m=m_sum, com=com, r=r, push=pos["prop_pusher"], mix=np.linalg.pinv(A))
            print(f"[VTOL] масса {m_sum:.2f} кг, центр масс {np.round(com, 4)}")
            return True

        # ---------- физический шаг
        def on_step(self, dt):
            try:
                self._step(dt)
            except Exception as e:
                self.info = f"Ошибка: {e}"
                carb.log_error(f"[VTOL] {e!r}")

        def _step(self, dt):
            if self.params is None or dt <= 0:
                return
            t = get_physx_interface().get_rigidbody_transformation(BASE)
            if not t.get("ret_val"):
                self.info = "Корпус не найден в физике"
                return
            p = np.array([float(v) for v in t["position"]])
            x, y, z, w = [float(v) for v in t["rotation"]]
            R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                          [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                          [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            yaw = math.atan2(R[1, 0], R[0, 0])
            if self.last is None or np.linalg.norm(p - self.last[0]) > 2.0:
                self.last = (p, R)
                self.hold = np.array([p[0], p[1], max(p[2], Z_TAKEOFF)])
                self.yaw_des = yaw
                self.vel[:] = 0
                return
            # скорости по разности положений (без tensor API)
            v = (p - self.last[0]) / dt
            dR = self.last[1].T @ R
            om = np.array([dR[2, 1]-dR[1, 2], dR[0, 2]-dR[2, 0], dR[1, 0]-dR[0, 1]]) / (2 * dt)
            self.last = (p, R)
            self.vel = v
            P = self.params

            # желаемая скорость: команда или удержание точки
            self.yaw_des += self.yaw_rate * dt
            c, s = math.cos(self.yaw_des), math.sin(self.yaw_des)
            H = np.array([[c, -s], [s, c]])
            v_des = np.zeros(3)
            if np.any(self.cmd[:2] != 0):
                v_des[:2] = H @ self.cmd[:2]
                self.hold[:2] = p[:2] + v[:2] * 1.0      # точка остановки с учётом торможения
            else:
                e = self.hold[:2] - p[:2]
                v_des[:2] = 0.8 * e
                n = np.linalg.norm(v_des[:2])
                if n > 3.0:
                    v_des[:2] *= 3.0 / n
            if self.cmd[2] != 0:
                self.hold[2] = max(self.hold[2] + self.cmd[2] * dt, 0.0)
                # точка не убегает от дрона, если он не успевает или стоит на земле
                self.hold[2] = float(np.clip(self.hold[2], p[2] - 1.5, p[2] + 1.5))
            v_des[2] = self.cmd[2] + float(np.clip(1.2 * (self.hold[2] - p[2]), -1.5, 1.5))
            a = np.empty(3)
            a[:2] = 1.2 * (v_des[:2] - v[:2])
            a[2] = float(np.clip(3.0 * (v_des[2] - v[2]), -4.0, 5.0))
            af = H.T @ a[:2]                              # вперёд / влево

            # вперёд - толкающий винт, назад и торможение - наклон корпуса
            f_push = float(np.clip(P["m"] * af[0], 0.0, F_PUSH_MAX))
            pitch = float(np.clip(math.atan2(min(af[0], 0.0), G), -TILT_MAX, TILT_MAX))
            roll = float(np.clip(-math.atan2(af[1], G), -TILT_MAX, TILT_MAX))
            cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
            Rd = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ \
                np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ \
                np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
            E = R.T @ Rd
            err = 0.5 * np.array([E[2, 1]-E[1, 2], E[0, 2]-E[2, 0], E[1, 0]-E[0, 1]])
            tau = P["m"] * INERTIA_PER_KG * (KP_ATT * err - KD_ATT * om)
            # толкающий винт ниже центра масс: компенсируем его момент
            tau -= np.cross(P["push"] - P["com"], [f_push, 0, 0])

            thrust = P["m"] * (G + a[2]) / max(R[2, 2], 0.5)
            F = np.clip(P["mix"] @ np.array([thrust, tau[0], tau[1]]), 0.0, F_LIFT_MAX)

            st_id = omni.usd.get_context().get_stage_id()   # каждый раз заново
            body = PhysicsSchemaTools.sdfPathToInt(BASE)
            sim = get_physx_simulation_interface()

            def push(force_body, point_body):
                f, q = R @ force_body, p + R @ point_body
                sim.apply_force_at_pos(st_id, body, carb.Float3(*map(float, f)), carb.Float3(*map(float, q)), "Force")

            for fi, ri in zip(F, P["r"]):
                push(np.array([0, 0, fi]), ri)
            push(np.array([f_push, 0, 0]), P["push"])
            # рысканье: пара сил (упрощённая замена реактивного момента винтов)
            arm = 0.4
            fy = float(np.clip(tau[2], -6, 6)) / (2 * arm)
            push(np.array([0, fy, 0]), P["com"] + np.array([arm, 0, 0]))
            push(np.array([0, -fy, 0]), P["com"] - np.array([arm, 0, 0]))

            vb = H.T @ v[:2]
            self.info = (f"Высота {p[2]:6.2f} м   курс {math.degrees(yaw):6.1f}°\n"
                         f"Скорость: вперёд {vb[0]:5.2f}  влево {vb[1]:5.2f}  вверх {v[2]:5.2f} м/с\n"
                         f"Команда:  вперёд {self.cmd[0]:5.2f}  влево {self.cmd[1]:5.2f}  вверх {self.cmd[2]:5.2f}"
                         f"  поворот {math.degrees(self.yaw_rate):4.0f}°/с\n"
                         f"Тяга: подъём {F.sum():5.1f} Н   толкающий {f_push:4.1f} Н")

        # ---------- интерфейс
        def on_update(self, _):
            if omni.timeline.get_timeline_interface().is_stopped() and self.last is not None:
                self.reset()          # после Stop начинаем заново
            if self.label:
                self.label.text = self.info

        def build_ui(self):
            import omni.ui as ui
            self.win = ui.Window("Пульт VTOL", width=430, height=330)
            with self.win.frame:
                with ui.VStack(spacing=5):
                    def row(*items):
                        with ui.HStack(spacing=5, height=38):
                            for text, fn in items:
                                ui.Button(text, clicked_fn=fn)
                    row(("Вверх", lambda: self.add(2, .5)), ("Вперёд", lambda: self.add(0, 1)), ("Поворот влево", lambda: self.turn(math.radians(15))))
                    row(("Влево", lambda: self.add(1, 1)), ("СТОП / ЗАВИСНУТЬ", self.hover), ("Вправо", lambda: self.add(1, -1)))
                    row(("Вниз", lambda: self.add(2, -.5)), ("Назад", lambda: self.add(0, -1)), ("Поворот вправо", lambda: self.turn(-math.radians(15))))
                    ui.Label("Каждый клик меняет скорость. СТОП - остановиться и зависнуть.", height=20)
                    self.label = ui.Label(self.info, height=90, word_wrap=True)

        def start(self, with_ui=True):
            if not self.prepare():
                return False
            self.sub = get_physx_interface().subscribe_physics_on_step_events(self.on_step, True, 0)
            self.ui_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self.on_update, name="vtol_ui")
            if with_ui:
                self.build_ui()
            print("[VTOL] Готово. Нажми Play: дрон взлетит на", Z_TAKEOFF, "м и зависнет.")
            return True

        def close(self):
            self.sub = self.ui_sub = self.label = None
            if self.win:
                self.win.destroy()
                self.win = None

    old = getattr(builtins, "_vtol", None)
    if old is not None:
        old.close()
    builtins._vtol = Ctl()
    builtins._vtol.start()


_vtol_main()
