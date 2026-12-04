"""LIDAR BRAKE (first small autonomy step): in HOVER, the Mid-360 point cloud of the sensor horn stops the drone
before it flies into something. Like ArduCopter "simple avoidance" (AVOID_MARGIN): the speed TOWARDS an obstacle
may only be  v_max = sqrt(2 x decel x (distance - margin)),  so the drone slows down smoothly and stops `margin` metres
before it. Speed sideways or away from the obstacle is not limited.

Needs: modules/sensor_horn.py (loaded before this file) and drone.set_hover_limiter() in drone.py.
LIDAR BRAKE window: ON/OFF (OFF at start; ON also switches the horn sensors ON), the nearest obstacle in the
direction of motion and the speed limit. Only in HOVER (not in TRANSITION, PLANE or MISSION).

How "in the direction of motion" is measured (body axes, the drone level or tilted, all in world-aligned axes):
- the lidar scan is put into base_link axes, points on the drone itself are dropped (a box around the drone);
- only points at the height of the drone (band_z around base_link) are used;
- for the wanted direction u: points in a corridor as wide as the drone (+ corridor_extra on each side) ahead of it;
- distance = from the drone's OUTLINE (nose / wing tip / tail, whichever leads) to the nearest such point.
Limits: the Mid-360 upright on top sees from -7 deg down: a low obstacle close below the drone can be missed.
No lidar data for more than max_age_s -> no limit (status shows NO LIDAR DATA).
"""
import builtins
import math

BRAKE = {
    "on_at_start": False,
    "margin_m": 3.0,                   # stop this far from the obstacle (from the drone's outline)
    "decel": 0.8,                      # m/s2 used for the speed limit (hover braking is 1.2 m/s2 with a jerk limit)
    "lag_s": 0.7,                      # s: the hover speed control follows a falling limit this much late
    "back_off": 0.3,                   # m/s: inside the margin (up to 1 m) it moves gently back to the margin
    "creep_damping": 0.5,              # inside the margin: command against any remaining speed towards the obstacle
    "band_z": (-0.6, 0.7),             # m around base_link (world up): obstacles at the drone's height
    "corridor_extra": 0.3,             # m on each side of the drone's width
    "body_box": ((-0.98, 0.68), (-1.27, 1.27), (-0.32, 0.45)),   # [M] drone + horn in base_link axes (x, y, z), + 3 cm
    "max_age_s": 0.5,                  # older lidar data is not used
}

old = getattr(builtins, "_lidar_brake", None)
if old is not None:
    try:
        old.close()
    except Exception as e:
        print("[BRAKE] old copy did not close cleanly:", e)
builtins._lidar_brake = None


def _brake_main(drone, BRAKE):
    import time
    import numpy as np
    import omni.kit.app
    import omni.ui as ui
    import omni.usd
    from pxr import Usd, UsdGeom

    BASE = "/World/stl_drone/Geometry/base_link"
    (x0, x1), (y0, y1), (z0, z1) = BRAKE["body_box"]
    CORNERS = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])

    class LidarBrake:
        def __init__(self):
            self.drone = drone
            self.on = False
            self.pts = None                  # last scan in base_link axes (N, 3)
            self.t_scan = None
            self.rp = self.annot = None
            self.frame = 0
            self.status = dict(dist=None, vmax=None, active=False)
            self.events = 0                  # how many times the brake limited the speed
            self.win = self.btn = self.label = None
            if not hasattr(drone, "set_hover_limiter"):
                raise RuntimeError("drone.py has no set_hover_limiter(): update drone.py")
            self.build_ui()
            self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self.on_update, name="lidar_brake.update")
            if BRAKE["on_at_start"]:
                self.set_on(True)

        # ---------------------------------------------------------------- lidar data
        def horn(self):
            return getattr(builtins, "_sensor_horn", None)

        def attach(self):
            """Reads the horn's lidar render product (it changes each time the sensors go OFF and ON)."""
            import omni.replicator.core as rep
            h = self.horn()
            rp = getattr(h, "lidar_rp", None) if h is not None and h.on else None
            if rp is self.rp:
                return
            self.detach()
            if rp is None:
                return
            # the same point cloud the ROS 2 topic /livox/lidar gets (full 0.1 s scan, in the lidar's own axes).
            # Not IsaacCreateRTXLidarScanBuffer: its points did not match the lidar axes (phantom points at the nose)
            self.annot = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloud")
            self.annot.attach([rp])
            self.rp = rp
            self.lidar_path = h.lidar_path

        def detach(self):
            if self.annot is not None:
                try:
                    self.annot.detach()
                except Exception:
                    pass
            self.annot = self.rp = None

        def read_scan(self):
            d = self.annot.get_data() if self.annot is not None else None
            p = d.get("data") if isinstance(d, dict) else d
            if p is None or not len(p):
                return
            p = np.asarray(p, np.float64).reshape(-1, 3)
            p = p[np.linalg.norm(p, axis=1) > 0.05]                   # no return = zeros
            st = omni.usd.get_context().get_stage()
            xc = UsdGeom.XformCache(Usd.TimeCode.Default())
            M = np.array(xc.GetLocalToWorldTransform(st.GetPrimAtPath(self.lidar_path)) *
                         xc.GetLocalToWorldTransform(st.GetPrimAtPath(BASE)).GetInverse())   # lidar -> base_link (fixed)
            b = (np.c_[p, np.ones(len(p))] @ M)[:, :3]
            inside = np.all((b >= CORNERS.min(0)) & (b <= CORNERS.max(0)), axis=1)     # the drone itself
            self.pts, self.t_scan = b[~inside], time.time()

        # ---------------------------------------------------------------- the limit (called by drone.py every physics step)
        def limit(self, target, st):
            target = np.asarray(target, float)
            if not self.on or self.drone.flight_mode != "HOVER":
                self.status = dict(dist=None, vmax=None, active=False)
                return target
            fresh = self.pts is not None and time.time() - self.t_scan < BRAKE["max_age_s"]
            if not fresh:
                self.status = dict(dist=None, vmax=None, active=False, nodata=True)
                return target
            speed = float(np.linalg.norm(target))
            if speed < 1e-3:
                v = np.asarray(st["v"][:2], float)               # no command: still check where it drifts
                if np.linalg.norm(v) < 0.2:
                    self.status = dict(dist=None, vmax=None, active=False)
                    return target
                u2 = v / np.linalg.norm(v)
            else:
                u2 = target / speed
            u = np.array([u2[0], u2[1], 0.0])
            R = np.asarray(st["R"], float)
            P = self.pts @ R.T                                  # world-aligned axes around base_link
            P = P[(P[:, 2] > BRAKE["band_z"][0]) & (P[:, 2] < BRAKE["band_z"][1])]
            C = CORNERS @ R.T
            ahead_body = float(np.max(C @ u))                   # how far the drone reaches forward along u
            side = np.array([-u[1], u[0], 0.0])
            half_w = float(np.max(np.abs(C @ side))) + BRAKE["corridor_extra"]
            along, lat = P @ u, P @ side
            sel = (along > 0) & (np.abs(lat) < half_w)
            if not np.any(sel):
                self.status = dict(dist=None, vmax=None, active=False)
                return target
            k = int(np.argmin(np.where(sel, along, np.inf)))
            dist = float(along[k]) - ahead_body
            # speed that still stops `margin` before it, with the controller's reaction lag:
            # v * lag + v^2 / (2 a) = room   ->   v = -a lag + sqrt((a lag)^2 + 2 a room)
            a, lag, room = BRAKE["decel"], BRAKE["lag_s"], dist - BRAKE["margin_m"]
            if room > 0:
                vmax = -a * lag + math.sqrt((a * lag) ** 2 + 2.0 * a * room)
            else:
                # inside the margin: no speed towards it. Just inside (up to 1 m): back off gently to the margin.
                # Deeper (it started close, or a tight room): only stop, never push blindly backwards.
                # In both cases, act against a slow creep towards it.
                v_now = float(np.asarray(st["v"][:2], float) @ u2)
                vmax = (max(room, -BRAKE["back_off"]) if room > -1.0 else 0.0) - BRAKE["creep_damping"] * max(v_now, 0.0)
            v_along = float(target @ u2)
            active = v_along > vmax
            if active:
                target = target - (v_along - vmax) * u2
                if not self.status.get("active"):
                    self.events += 1
            self.status = dict(dist=dist, vmax=vmax, active=active, point=P[k].copy())   # point: around base_link, world axes
            return target

        # ---------------------------------------------------------------- panel
        def set_on(self, on):
            self.on = bool(on)
            self.status = dict(dist=None, vmax=None, active=False)
            h = self.horn()
            if self.on and h is not None and not h.on:
                h.set_sensors(True)                              # the brake needs the lidar
            self.drone.set_hover_limiter(self.limit if self.on else None)
            print(f"[BRAKE] LIDAR BRAKE {'ON' if self.on else 'OFF'} (margin {BRAKE['margin_m']} m, HOVER only)")
            self.update_ui()

        def on_update(self, _e):
            if self.on:
                self.attach()
                self.frame += 1
                if self.annot is not None:
                    try:
                        self.read_scan()
                    except Exception as e:
                        print("[BRAKE] scan:", e)
            if self.frame % 10 == 0:
                self.update_ui()

        def build_ui(self):
            self.win = ui.Window("LIDAR BRAKE", width=330, height=95)
            with self.win.frame:
                with ui.VStack(spacing=5):
                    self.btn = ui.Button("", height=32, clicked_fn=lambda: self.set_on(not self.on))
                    self.label = ui.Label("", height=18)
            vp = ui.Workspace.get_window("Viewport")
            if vp and vp.width > 400:
                self.win.position_x, self.win.position_y = vp.position_x + 30, vp.position_y + 230
            self.update_ui()

        def update_ui(self):
            if not self.btn:
                return
            self.btn.text = "LIDAR BRAKE: ON (press for OFF)" if self.on else "LIDAR BRAKE: OFF (press for ON)"
            self.btn.style = {"background_color": 0xFF2E7D32 if self.on else 0xFF444444}
            s = self.status
            if not self.on:
                txt, col = f"stops {BRAKE['margin_m']:g} m before obstacles (HOVER only)", 0xFFC0C0C0
            elif s.get("nodata"):
                txt, col = "NO LIDAR DATA (press Play; sensors ON?)", 0xFF40B0FF
            elif s.get("dist") is None:
                txt, col = "nothing ahead", 0xFF60FF60
            else:
                txt = f"ahead {s['dist']:.1f} m, speed limit {max(s['vmax'], 0.0):.1f} m/s" + ("  BRAKING" if s["active"] else "")
                col = 0xFF4040FF if s["active"] else 0xFF60FF60
            if self.label.text != txt:
                self.label.text, self.label.style = txt, {"color": col}

        def close(self):
            self.sub = None
            if self.on:
                self.drone.set_hover_limiter(None)
            self.detach()
            if self.win:
                self.win.destroy()
            self.win = self.btn = self.label = None

    return LidarBrake()


if drone is None:
    print("[BRAKE] no drone: lidar brake not loaded")
else:
    builtins._lidar_brake = _brake_main(drone, BRAKE)
    print("[BRAKE] lidar brake ready (OFF). Press LIDAR BRAKE ON; it needs the sensor horn")
