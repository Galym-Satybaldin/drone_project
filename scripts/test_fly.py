"""Headless-проверка fly.py: запускает ТОТ ЖЕ скрипт и нажимает те же команды. Сцену не сохраняет."""
import os, sys, builtins, shutil, tempfile
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.timeline, omni.usd
from pxr import Usd, UsdPhysics
res = open("/home/aybergen/drone_project/logs/fly_result%s.txt" % os.environ.get("TAG", ""), "w")
def say(*a):
    s = " ".join(map(str, a)); res.write(s + "\n"); res.flush()
try:
    import omni.kit.app
    tmp = tempfile.mkdtemp(); path = tmp + "/t.usd"; shutil.copy("/home/aybergen/drone_project/drone_city_vtol.usd", path)
    ctx = omni.usd.get_context(); ctx.open_stage(path)
    for _ in range(20): app.update()
    st = ctx.get_stage()
    if os.environ.get("BROKEN"):   # воспроизводим сломанное состояние из заметок
        st.GetPrimAtPath("/World/stl_drone/Physics/root_joint").SetActive(True)
        st.GetPrimAtPath("/World/stl_drone/Geometry/base_link").RemoveAPI(UsdPhysics.ArticulationRootAPI)
        for _ in range(5): app.update()
    code = open("/home/aybergen/drone_project/scripts/fly.py").read()
    exec(code); exec(code)         # второй раз - проверка повторного запуска
    c = builtins._vtol; say("окно пульта:", c.win is not None and c.win.visible, "| параметры:", c.params is not None)
    tl = omni.timeline.get_timeline_interface()
    def phase(name, sec, fn=None):
        if fn: fn()
        tilt = 0
        for _ in range(int(sec * 60)):
            app.update()
            if c.last is not None: tilt = max(tilt, np.degrees(np.arccos(np.clip(c.last[1][2, 2], -1, 1))))
        p, R = c.last; yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
        say(f"{name:26s} pos {np.round(p, 2)}  vel {np.round(c.vel, 2)}  курс {yaw:6.1f}  макс.наклон {tilt:4.1f}°")
        return p.copy()
    tl.play()
    phase("взлёт и зависание 8с", 8); a = phase("ещё 5с зависания", 5)
    phase("вверх 1 м/с, 3с", 3, lambda: (c.add(2, .5), c.add(2, .5))); phase("СТОП 4с", 4, c.hover)
    phase("вниз 1 м/с, 2с", 2, lambda: (c.add(2, -.5), c.add(2, -.5))); phase("СТОП 4с", 4, c.hover)
    phase("вперёд 3 м/с, 5с", 5, lambda: [c.add(0, 1) for _ in range(3)]); phase("СТОП 6с", 6, c.hover)
    phase("назад 2 м/с, 4с", 4, lambda: [c.add(0, -1) for _ in range(2)]); phase("СТОП 6с", 6, c.hover)
    phase("влево 2 м/с, 4с", 4, lambda: [c.add(1, 1) for _ in range(2)]); phase("СТОП 6с", 6, c.hover)
    phase("вправо 2 м/с, 4с", 4, lambda: [c.add(1, -1) for _ in range(2)]); phase("СТОП 6с", 6, c.hover)
    phase("поворот влево 30°/с, 3с", 3, lambda: [c.turn(np.radians(15)) for _ in range(2)]); phase("СТОП 4с", 4, c.hover)
    phase("вперёд после поворота", 4, lambda: [c.add(0, 1) for _ in range(2)]); phase("СТОП 6с", 6, c.hover)
    phase("вперёд 8 м/с (макс), 8с", 8, lambda: [c.add(0, 1) for _ in range(12)]); phase("СТОП 10с", 10, c.hover)
    tl.stop()
    for _ in range(10): app.update()
    say("после Stop: состояние сброшено:", c.last is None); tl.play(); phase("снова Play, 8с", 8)
    say("последнее сообщение пульта:\n" + c.info); tl.stop(); app.update(); c.close(); shutil.rmtree(tmp, ignore_errors=True)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close(); app.close()
