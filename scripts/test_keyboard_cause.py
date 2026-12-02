"""Почему клавиатура была ненадёжной: события carb.input против опроса состояния клавиш."""
import os, asyncio, isaacsim
import paths   # project paths from project.cfg
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "window_width": 1600, "window_height": 900, "width": 1600, "height": 900},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
res = open(paths.log("keyboard_cause.txt"), "w")
def say(*a): res.write(" ".join(map(str, a)) + "\n"); res.flush()
try:
    import carb.input, omni.appwindow, omni.kit.app, omni.ui as ui
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("omni.kit.ui_test", True)
    def up(n): [app.update() for _ in range(n)]
    up(150)
    import omni.kit.ui_test as T
    from omni.kit.ui_test import Vec2
    from omni.kit.ui_test.input import emulate_mouse, emulate_keyboard
    from carb.input import KeyboardInput as K, KeyboardEventType as KE, MouseEventType as ME
    def run(co):
        f = asyncio.ensure_future(co)
        for _ in range(500):
            if f.done(): break
            app.update()
        return f.result()
    I = carb.input.acquire_input_interface(); kb = omni.appwindow.get_default_app_window().get_keyboard()
    got = {"keyboard_events": [], "input_events(order=-10000)": []}
    def on_k(e):
        if e.type in (KE.KEY_PRESS, KE.KEY_RELEASE): got["keyboard_events"].append(f"{e.input.name}:{e.type.name}")
        return True
    def on_i(e, *_):
        if e.deviceType == carb.input.DeviceType.KEYBOARD and e.event.type in (KE.KEY_PRESS, KE.KEY_RELEASE):
            got["input_events(order=-10000)"].append(f"{e.event.input.name}:{e.event.type.name}")
        return True
    s1 = I.subscribe_to_keyboard_events(kb, on_k); s2 = I.subscribe_to_input_events(on_i, order=-10000)
    def probe(title, k):
        for v in got.values(): v.clear()
        run(emulate_keyboard(KE.KEY_PRESS, k, 0)); up(5); d = I.get_keyboard_value(kb, k)
        run(emulate_keyboard(KE.KEY_RELEASE, k, 0)); up(5); u = I.get_keyboard_value(kb, k)
        say(f"{title} [{k.name}]: опрос нажата={d} отпущена={u};", "; ".join(f"{n}={v}" for n, v in got.items()))
    v = ui.Workspace.get_window("Viewport"); c = Vec2(v.position_x + v.width / 2, v.position_y + v.height / 2)
    v.focus(); up(10); probe("фокус на вьюпорте", K.PAGE_UP); probe("фокус на вьюпорте", K.W)
    w = ui.Window("Probe", width=250, height=90, position_x=600, position_y=300)
    with w.frame: f = ui.StringField()
    up(10); run(T.emulate_mouse_move_and_click(Vec2(f.screen_position_x + 40, f.screen_position_y + 12))); up(10)
    probe("активно текстовое поле", K.PAGE_UP); probe("активно текстовое поле", K.W)
    w.destroy(); up(10); v.focus(); up(5)
    run(emulate_mouse(ME.MOVE, c)); up(3); run(emulate_mouse(ME.RIGHT_BUTTON_DOWN)); up(3); run(emulate_mouse(ME.MOVE, Vec2(c.x + 8, c.y))); up(10)
    probe("зажата правая кнопка (полёт камеры)", K.W); probe("зажата правая кнопка (полёт камеры)", K.PAGE_UP)
    run(emulate_mouse(ME.RIGHT_BUTTON_UP)); I.unsubscribe_to_keyboard_events(kb, s1); I.unsubscribe_to_input_events(s2)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    res.close(); app.close()
