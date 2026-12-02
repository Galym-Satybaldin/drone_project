"""Проверка джойстика, клавиатуры и пульта настоящими (имитированными) событиями мыши и клавиш.
Полный интерфейс Isaac Sim без окна, работает с копией сцены."""
import os, sys, shutil, math, asyncio, builtins
import isaacsim
from isaacsim import SimulationApp
EXP = os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit")
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1600, "height": 900, "window_width": 1600, "window_height": 900}, experience=EXP)
LOG = "/home/aybergen/drone_project/logs/"; TMP = "/home/aybergen/_ctl_test_tmp.usd"
res = open(LOG + "controls_result.txt", "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
bad = []
def ok(name, cond, *info):
    say(("OK   " if cond else "СБОЙ ") + name, *info)
    if not cond: bad.append(name)
try:
    import numpy as np, carb.input, omni.kit.app, omni.timeline, omni.usd, omni.ui as ui
    from pxr import Gf, Usd, UsdGeom
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("omni.kit.ui_test", True)
    for _ in range(60): app.update()
    import omni.kit.ui_test as T
    from omni.kit.ui_test import Vec2
    from omni.kit.ui_test.input import emulate_mouse, emulate_keyboard
    from carb.input import KeyboardInput as K, KeyboardEventType as KE, MouseEventType as ME
    def run(co):
        f = asyncio.ensure_future(co); n = 0
        while not f.done() and n < 2000: app.update(); n += 1
        return f.result()
    def up(n): [app.update() for _ in range(n)]
    def key(k, down, mod=0): run(emulate_keyboard(KE.KEY_PRESS if down else KE.KEY_RELEASE, k, mod)); up(4)
    def mouse(t, p=None): run(emulate_mouse(t, p) if p is not None else emulate_mouse(t)); up(3)
    shutil.copy("/home/aybergen/drone_city.usd", TMP); ctx = omni.usd.get_context(); ctx.open_stage(TMP); up(150)
    code = open("/home/aybergen/drone_project/scripts/drone.py").read(); ns = {}
    exec(code, ns); up(20); old = builtins._drone_sim; exec(code, ns); up(60); c = builtins._drone_sim; st = ctx.get_stage()
    say("is_focused():", c.appwin.is_focused(), "| dpi:", ui.Workspace.get_dpi_scale(), "| окно", ui.Workspace.get_main_window_width(), ui.Workspace.get_main_window_height())
    ok("повторный запуск очищает старое", old.input_sub is None and old.filter_sub is None and old.x11.dpy is None and old.phys_sub is None and old.win is None and old.joy_win is None)
    for w in (c.win, c.joy_win): ok("окно видно и не прикреплено: " + w.title, w.visible and not w.docked, f"x={w.position_x:.0f} y={w.position_y:.0f} {w.width:.0f}x{w.height:.0f}")
    v = ui.Workspace.get_window("Viewport"); say("Viewport:", v.position_x, v.position_y, v.width, v.height)
    ok("джойстик поверх вьюпорта", v.position_x <= c.joy_win.position_x and c.joy_win.position_y + c.joy_win.height <= v.position_y + v.height + 1)
    def center(): a = c.joy_area; return a.screen_position_x + a.computed_width / 2, a.screen_position_y + a.computed_height / 2
    def grab(dx, dy):
        x, y = center(); mouse(ME.MOVE, Vec2(x, y)); mouse(ME.LEFT_BUTTON_DOWN); mouse(ME.MOVE, Vec2(x + dx, y + dy)); up(3)
    def drop(): mouse(ME.LEFT_BUTTON_UP); up(6)
    def shot(n):
        import omni.kit.renderer_capture
        f = LOG + f"ui_{n}.png"
        if os.path.exists(f): os.remove(f)
        r = omni.kit.renderer_capture.acquire_renderer_capture_interface(); r.capture_next_frame_swapchain(f); up(5); r.wait_async_capture(); up(5)
        say("  снимок", n, os.path.exists(f))
    say("размер области джойстика", c.joy_area.computed_width, c.joy_area.computed_height)

    say("== джойстик, дрон стоит")
    wp = (c.joy_win.position_x, c.joy_win.position_y)
    grab(0, -29); ok("половина вперёд", abs(c.joy[1] - .5) < .06 and abs(c.joy[0]) < .06 and c.drag, np.round(c.joy, 2), repr(c.joy_label.text))
    mouse(ME.MOVE, Vec2(center()[0] + 400, center()[1] - 400)); up(3)
    ok("курсор далеко за кругом: ручка на краю", abs(math.hypot(*c.joy) - 1) < .01 and c.drag, np.round(c.joy, 2), repr(c.joy_label.text), "ручка", c.knob.offset_x, c.knob.offset_y); shot("joystick")
    drop(); ok("отпустили вне круга: ручка в центре", c.joy == (0, 0) and not c.drag, repr(c.joy_label.text))
    ok("окно не сдвинулось при перетаскивании", (c.joy_win.position_x, c.joy_win.position_y) == wp)

    say("== кнопки мышкой")
    def btn(t, win="Drone Control"):
        w = T.find_all(f"{win}//Frame/**/Button[*].text=='{t}'"); return w[0] if w else None
    b = btn("LOCK 3RD PERSON VIEW"); ok("кнопка LOCK найдена", b is not None); run(b.click()); up(10)
    ok("LOCK включил камеру", c.cam_sub is not None and c.lock_btn.text == "UNLOCK (FREE CAMERA)"); up(120)
    ok("запасные кнопки свёрнуты", c.backup.collapsed, "высота", c.win.height)
    c.backup.collapsed = False; up(15); ok("раскрытый пульт не закрывает джойстик", c.win.position_x >= c.joy_win.position_x + c.joy_win.width or c.win.position_y + c.win.height <= c.joy_win.position_y); ok("раскрываются, окно подросло", c.win.height > 300, c.win.height); shot("panel_open")
    b = btn("UP"); x, y = b.center.x, b.center.y; mouse(ME.MOVE, Vec2(x, y)); mouse(ME.LEFT_BUTTON_DOWN); up(5); h1 = set(c.keys)
    mouse(ME.MOVE, Vec2(x + 500, y + 200)); mouse(ME.LEFT_BUTTON_UP); up(8); ok("UP: удержание и отпускание вне кнопки", h1 == {"U"} and not c.keys, h1, c.keys)
    c.backup.collapsed = True; up(10)

    say("== полёт"); tl = omni.timeline.get_timeline_interface(); tl.play(); up(90)
    def pos(): p, h = c.drone_pose(); return p.copy(), h
    def sec(s): up(int(s * 60))
    p0, _ = pos()
    key(K.PAGE_UP, True); ok("Page Up принят", c.kb == {"U"}, c.kb, "первая клавиша отмечена:", c.key_seen); sec(1.5); p1, _ = pos(); key(K.PAGE_UP, False); sec(2.5); p2, _ = pos(); sec(2); p3, _ = pos()
    ok("Page Up: набор и удержание высоты", p1[2] - p0[2] > 1 and abs(p3[2] - p2[2]) < .03, np.round([p0[2], p1[2], p2[2], p3[2]], 2))
    grab(0, -58); key(K.PAGE_UP, True); a, _ = pos(); sec(3); d, _ = pos()
    ok("ОДНОВРЕМЕННО джойстик вперёд + Page Up", d[0] - a[0] > 8 and d[2] - a[2] > 3 and abs(d[1] - a[1]) < .3, "смещение", np.round(d - a, 2), "скорость", np.round(c.vel, 2)); shot("flying")
    ok("строка ALT: UP", c.alt_label.text == "ALT: UP", c.alt_label.text)
    key(K.PAGE_UP, False); ok("строка ALT: HOLD", c.alt_label.text == "ALT: HOLD"); sec(1)
    for k, code, sgn in ((K.UP, "U", 1), (K.DOWN, "D", -1), (K.W, "U", 1), (K.S, "D", -1), (K.PAGE_DOWN, "D", -1)):
        a, _ = pos(); key(k, True); kb = set(c.kb); txt = c.alt_label.text; sec(1); d, _ = pos(); key(k, False); sec(1)
        ok(f"джойстик зажат + {k.name}", kb == {code} and c.drag and (d[2] - a[2]) * sgn > .4 and np.hypot(*(d - a)[:2]) > 5, kb, txt, "dz %.2f, по горизонтали %.1f м" % (d[2] - a[2], np.hypot(*(d - a)[:2])))
    class FakeX:   # carb не видит клавишу, видит только X11
        dpy = None
        def read(self): pass
        def down(self, n): return n == "PAGE_UP"
        def active_window(self): return 0
        def close(self): pass
    real, c.x11 = c.x11, FakeX(); a, _ = pos(); up(4); kb = set(c.kb); sec(1); d, _ = pos(); c.x11 = real; up(4)
    ok("carb молчит, X11 видит Page Up при зажатом джойстике", kb == {"U"} and d[2] - a[2] > .4 and not c.kb, kb, "dz %.2f" % (d[2] - a[2]))
    sec(1); ok("край круга = 8 м/с", abs(np.linalg.norm(c.vel[:2]) - 8) < .3, np.round(c.vel, 2))
    a, _ = pos(); drop(); sec(4); d, _ = pos(); sec(2); e, _ = pos(); ok("отпустили: остановка и зависание", np.linalg.norm(c.vel) < .1 and np.linalg.norm(e - d) < .1, "тормозной путь %.1f м" % np.linalg.norm((d - a)[:2]), "дрейф за 2с %.3f м" % np.linalg.norm(e - d))
    key(K.PAGE_DOWN, True); a, _ = pos(); sec(1.5); d, _ = pos(); key(K.PAGE_DOWN, False); sec(2); ok("Page Down: снижение", a[2] - d[2] > 1, round(float(d[2] - a[2]), 2))

    say("== направление: камера повёрнута на 90 градусов (CAM RIGHT x2)")
    run(btn("CAM RIGHT").click()); run(btn("CAM RIGHT").click()); sec(2)
    def moved(dx, dy):
        grab(dx, dy); a, _ = pos(); sec(1.5); d, _ = pos(); drop(); sec(3); m = (d - a)[:2]; return math.degrees(math.atan2(m[1], m[0])), np.linalg.norm(m)
    vy = math.degrees(c.view_yaw); an, l = moved(0, -58); ok("закреплена: 'вперёд' = по взгляду камеры", abs((an - vy + 180) % 360 - 180) < 6 and abs(abs(vy) - 90) < 3, f"взгляд {vy:.0f}, полёт {an:.0f}")
    an, l = moved(58, 0); ok("закреплена: 'вправо' = вправо на экране", abs((an - (vy - 90) + 180) % 360 - 180) < 6, f"ожидалось {vy-90:.0f}, полёт {an:.0f}")

    say("== W/S и защита")
    vc = Vec2(v.position_x + v.width * .6, v.position_y + v.height * .5)
    mouse(ME.MOVE, vc); v2 = ui.Workspace.get_window("Viewport"); v2.focus(); up(10)
    say("  окна в фокусе:", [(w.title, type(w).__name__) for w in ui.Workspace.get_windows() if getattr(w, "focused", False) and w.visible], "| без focused:", [w.title for w in ui.Workspace.get_windows() if not hasattr(w, "focused") and w.visible])
    key(K.W, True); ok("W = вверх (камера закреплена)", c.kb == {"U"}, c.kb); key(K.W, False)
    key(K.S, True); ok("S = вниз", c.kb == {"D"}, c.kb); key(K.S, False); ok("отпустили: пусто", not c.kb)
    key(K.LEFT_CONTROL, True); key(K.S, True); ok("Ctrl+S не снижает дрон", not c.kb, c.kb); key(K.S, False); key(K.LEFT_CONTROL, False)
    sw = ui.Window("Test Text Window", width=250, height=90, position_x=700, position_y=300)
    with sw.frame: fld = ui.StringField()
    up(10); run(T.emulate_mouse_move_and_click(Vec2(fld.screen_position_x + 40, fld.screen_position_y + 12))); up(10)
    say("  окна в фокусе:", [(w.title, type(w).__name__) for w in ui.Workspace.get_windows() if getattr(w, "focused", False) and w.visible], "| без focused:", [w.title for w in ui.Workspace.get_windows() if not hasattr(w, "focused") and w.visible])
    key(K.W, True); ok("набор текста: W не поднимает дрон", not c.kb, c.kb); key(K.W, False)
    key(K.PAGE_UP, True); ok("Page Up работает даже при активном текстовом поле", c.kb == {"U"}, c.kb); key(K.PAGE_UP, False); sw.destroy(); up(10)

    say("== стрелки и выделение в Stage")
    sel = ctx.get_selection(); CH = "/World/stl_drone/Geometry"
    def arrow(k): sel.set_selected_prim_paths([CH], True); up(10); key(k, True); kb = set(c.kb); key(k, False); up(10); return kb, sel.get_selected_prim_paths()
    ui.Workspace.get_window("Viewport").focus(); up(10)
    for k, code in ((K.UP, "U"), (K.DOWN, "D")):
        kb, q = arrow(k); ok(f"фокус вьюпорта: {k.name} управляет дроном, выделение на месте", kb == {code} and q == [CH], kb, q)
    ui.Workspace.get_window("Stage").focus(); up(10); grab(0, -20)
    kb, q = arrow(K.UP); ok("джойстик зажат: UP управляет дроном, выделение на месте", kb == {"U"} and q == [CH], kb, q); drop()
    ui.Workspace.get_window("Stage").focus(); up(10)
    kb, q = arrow(K.UP); ok("фокус Stage: UP не трогает дрон", not kb, kb, "выделение", q)
    tl.pause(); up(10); ui.Workspace.get_window("Viewport").focus(); up(10)
    kb, q = arrow(K.UP); ok("без Play стрелка работает как обычно (Select Parent)", not kb and q != [CH], kb, q); sel.clear_selected_prim_paths(); tl.play(); up(30)
    say("== свободная камера"); run(btn("UNLOCK (FREE CAMERA)").click()); up(10); ok("UNLOCK", c.cam_sub is None and c.lock_btn.text == "LOCK 3RD PERSON VIEW")
    cam = UsdGeom.Xformable(st.GetPrimAtPath("/OmniverseKit_Persp")); cm = lambda: np.array(cam.ComputeLocalToWorldTransform(0).ExtractTranslation())
    _, h = pos(); an, l = moved(0, -58); ok("без LOCK: 'вперёд' = нос дрона", abs((an - math.degrees(h) + 180) % 360 - 180) < 6, f"нос {math.degrees(h):.0f}, полёт {an:.0f}")
    e0 = cm(); sec(1); ok("скрипт не трогает свободную камеру", np.linalg.norm(cm() - e0) < 1e-6)
    ui.Workspace.get_window("Viewport").focus(); mouse(ME.MOVE, vc); z0 = pos()[0][2]; e0 = cm(); mouse(ME.RIGHT_BUTTON_DOWN); mouse(ME.MOVE, Vec2(vc.x + 5, vc.y)); key(K.W, True); up(60)
    kb = set(c.kb); e1 = cm(); key(K.W, False); mouse(ME.RIGHT_BUTTON_UP); up(30)
    ok("правая кнопка + W двигает камеру", np.linalg.norm(e1 - e0) > .05, "сдвиг камеры %.2f м" % np.linalg.norm(e1 - e0)); ok("и не поднимает дрон", not kb and abs(pos()[0][2] - z0) < .1, kb)
    mouse(ME.MOVE, vc); e0 = cm(); R0 = np.array(cam.ComputeLocalToWorldTransform(0)); key(K.LEFT_ALT, True); mouse(ME.LEFT_BUTTON_DOWN)
    for i in range(8): mouse(ME.MOVE, Vec2(vc.x + i * 12, vc.y))
    mouse(ME.LEFT_BUTTON_UP); key(K.LEFT_ALT, False); up(20); ok("Alt + перетаскивание вращает камеру", np.abs(np.array(cam.ComputeLocalToWorldTransform(0)) - R0).max() > .01)
    say("== Stop"); tl.stop(); up(30); ok("состояние сброшено", c.last is None and not c.keys and c.joy == (0, 0))
    c.close(); up(10); ok("close() всё убирает", all(x is None for x in (c.phys_sub, c.input_sub, c.cam_sub, c.stop_sub, c.win, c.joy_win, c.filter_sub, c.x11.dpy)))
    say("\nИТОГ:", "всё прошло" if not bad else f"СБОИ: {bad}")
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
