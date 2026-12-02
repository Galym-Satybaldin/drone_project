"""Headless-проверка drone.py на копии сцены: полёт, суставы, камера, снимки. Файлы проекта не меняет."""
import os, builtins, math
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "width": 1280, "height": 720})
import numpy as np, omni.timeline, omni.usd, omni.ui as ui
from pxr import Gf, Usd, UsdGeom
LOG = "/home/aybergen/drone_project/logs/"; TAG = os.environ.get("TAG", "")
res = open(LOG + f"drone_result{TAG}.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
SRC = os.environ.get("SCENE", "/home/aybergen/drone_city.usd"); TMP = "/home/aybergen/_drone_test_tmp.usd"   # рядом: относительные пути
try:
    import shutil; shutil.copy(SRC, TMP)
    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
    ctx = omni.usd.get_context(); ctx.open_stage(TMP)
    for _ in range(90): app.update()
    st = ctx.get_stage(); vp = get_active_viewport()
    def shot(n):
        for _ in range(40): app.update()
        f = LOG + f"shot{TAG}_{n}.png"
        if os.path.exists(f): os.remove(f)
        cap = capture_viewport_to_file(vp, f)
        for _ in range(60):
            app.update()
            if os.path.exists(f) and os.path.getsize(f) > 0: break
        say("  снимок", n, os.path.exists(f))
    def cam(path=None):
        c = UsdGeom.Camera(st.GetPrimAtPath(path or vp.camera_path)); M = c.ComputeLocalToWorldTransform(0)
        return np.array(M.ExtractTranslation()), np.array(M.TransformDir(Gf.Vec3d(0, 0, -1)))
    BASE = "/World/stl_drone/Geometry/base_link"
    if os.environ.get("OLD"):
        ns = {}; exec(open("/home/aybergen/drone_project/scripts/gta_cam.py").read(), ns); ns["toggle"]()
        for _ in range(20): app.update()
        d = np.array(UsdGeom.Xformable(st.GetPrimAtPath(BASE)).ComputeLocalToWorldTransform(0).ExtractTranslation()); e, _ = cam()
        say("СТАРАЯ камера: дрон", np.round(d, 2), "камера", np.round(e, 2), "расстояние по горизонтали %.1f м" % np.hypot(*(d - e)[:2])); shot("old")
    else:
        code = open("/home/aybergen/drone_project/scripts/drone.py").read(); ns = {}
        ns["stale"] = {"win": ui.Window("Drone camera", width=100, height=100)}   # имитация старого окна
        exec(code, ns); first = builtins._drone_sim; exec(code, ns); c = builtins._drone_sim
        say("повторный запуск: старый закрыт:", first.phys_sub is None and first.win is None, "| старое окно удалено:", ns["stale"]["win"] is None,
            "| прикреплено к панели:", getattr(c.win, "docked", "?"), "| кнопка:", c.lock_btn.text)
        tl = omni.timeline.get_timeline_interface()
        def drone(): return c.drone_pose()
        def ph(name, sec, *keys):
            c.keys.clear(); c.keys.update(keys); tilt = 0
            for _ in range(int(sec * 60)):
                app.update()
                if c.last is not None: tilt = max(tilt, math.degrees(math.acos(np.clip(c.last[1][2, 2], -1, 1))))
            p, h = drone(); say(f"  {name:24s} pos {np.round(p, 2)} vel {np.round(c.vel, 2)} курс {math.degrees(h):6.1f} макс.наклон {tilt:.2f}°")
            return p
        def joints(t):
            o = {}
            for j in st.GetPrimAtPath("/World/stl_drone/Physics").GetChildren():
                a = j.GetAttribute("state:angular:physics:position")
                if a and not j.GetName().startswith("prop"): o[j.GetName()[:-6]] = round(float(a.Get() or 0), 1)
            say("  рули, градусы", t, o)
        say("== КАМЕРА, симуляция остановлена"); c.toggle_lock(); e0, _ = cam()
        steps = []; prev = e0
        for _ in range(240):
            app.update(); e, _ = cam(); steps.append(np.linalg.norm(e - prev)); prev = e
        def check(t):
            p, h = drone(); e, f = cam(); d = e - p; to = np.array([p[0], p[1], p[2]]) - e; to /= np.linalg.norm(to)
            say(f"  {t}: по горизонтали {np.hypot(d[0], d[1]):.2f} м, над нижней точкой {e[2]-(p[2]+c.bottom):.2f} м, дрон на {math.degrees(math.acos(np.clip(to@f,-1,1))):.1f}° от центра кадра, "
                f"позиция относительно носа {math.degrees(math.atan2(d[1], d[0]) - h) % 360:.0f}° (180=сзади)")
        say("  активная камера:", vp.camera_path, "| кнопка:", c.lock_btn.text, "| путь %.0f м" % sum(steps), "| последний шаг %.5f м" % steps[-1]); check("закреплена"); shot("locked")
        c.rotate_cam(45); [app.update() for _ in range(120)]; check("CAM RIGHT 45"); c.rotate_cam(-90); [app.update() for _ in range(120)]; check("CAM LEFT x2"); shot("side")
        c.cam_behind(); [app.update() for _ in range(120)]; check("BEHIND")
        say("== ПОЛЁТ"); tl.play(); z0 = ph("Play, зависание 5с", 5)[2]; joints("в зависании")
        ph("UP 3с", 3, "U"); a = ph("отпустил 3с", 3); b = ph("ещё 3с", 3); say("  дрейф за 3с: %.3f м" % np.linalg.norm(a - b))
        ph("FORWARD 4с", 4, "F"); check("в полёте вперёд"); shot("flying"); a = ph("отпустил 5с", 5); b = ph("ещё 3с", 3); say("  дрейф за 3с: %.3f м" % np.linalg.norm(a - b))
        ph("BACK 2с", 2, "B"); ph("отпустил 4с", 4); ph("LEFT 2с", 2, "L"); ph("отпустил 4с", 4); ph("RIGHT 2с", 2, "R"); ph("отпустил 4с", 4)
        ph("TURN LEFT 2с", 2, "TL"); ph("отпустил 3с", 3); check("после поворота"); ph("FORWARD+UP 2с", 2, "F", "U"); ph("отпустил 4с", 4)
        ph("DOWN до земли 8с", 8, "D"); ph("отпустил на земле 3с", 3); ph("UP с земли 3с", 3, "U"); ph("отпустил 3с", 3); joints("в конце")
        say("== UNLOCK"); e1, f1 = cam(); c.toggle_lock(); [app.update() for _ in range(5)]; e2, f2 = cam()
        say("  сдвиг при UNLOCK %.6f м, поворот %.6f°" % (np.linalg.norm(e2 - e1), math.degrees(math.acos(np.clip(f1 @ f2, -1, 1)))), "| подписка камеры:", c.cam_sub, "| камера:", vp.camera_path, "| кнопка:", c.lock_btn.text)
        at = st.GetPrimAtPath("/OmniverseKit_Persp").GetAttribute("xformOp:translate"); new = e2 + [10, 5, 4]
        with Usd.EditContext(st, st.GetSessionLayer()): at.Set(type(at.Get())(*map(float, new)))   # имитация: пользователь улетел камерой
        ph("дрон летит, камера свободна", 3, "F"); e3, _ = cam(); say("  скрипт сдвинул свободную камеру на %.6f м" % np.linalg.norm(e3 - new))
        c.keys.clear(); c.toggle_lock(); e4, _ = cam(); prev, mx = e4, 0
        for _ in range(150): app.update(); e, _ = cam(); mx = max(mx, np.linalg.norm(e - prev)); prev = e
        say("== повторный LOCK: старт со сдвигом %.4f м, самый большой шаг за кадр %.2f м" % (np.linalg.norm(e4 - e3), mx)); check("снова закреплена")
        tl.stop(); [app.update() for _ in range(30)]; check("после Stop"); say("  сброс:", c.last is None, "| старт снова с z=%.2f" % drone()[0][2]); tl.play(); ph("снова Play 4с", 4); tl.stop(); [app.update() for _ in range(5)]
        dirty = [x for x in ("Drone", "FollowCam", "GtaCam") if st.GetPrimAtPath("/World/" + x)]; say("старые объекты:", dirty or "нет"); c.close()
        # земля сверху и вблизи
        def view(eye, look): c.set_camera(np.array(eye, float), np.array(look, float))
        p = drone()[0]; view(p + [-6, 0, 0.5], p + [20, 0, -2]); shot("ground_near"); view(p + [-60, -60, 60], p); shot("ground_far")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
