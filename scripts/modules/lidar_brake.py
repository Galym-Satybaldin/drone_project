"""LIDAR BRAKE (first small autonomy step): in HOVER, the Mid-360 point cloud of the sensor horn stops the drone
before it flies into something. Like ArduCopter "simple avoidance" (AVOID_MARGIN): the speed TOWARDS an obstacle
may only be  v_max = sqrt(2 x decel x (distance - margin)),  so the drone slows down smoothly and stops `margin` metres
before it. Speed sideways or away from the obstacle is not limited.

Needs: modules/sensor_horn.py (loaded before this file) and drone.set_hover_limiter() in drone.py.
LIDAR BRAKE window: ON/OFF (OFF at start; ON also switches the horn sensors ON), the nearest obstacle in the
direction of motion and the speed limit. In HOVER and in the MISSION hover leg home (phase HOME). Not in TRANSITION or PLANE.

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
    "read_every_s": 0.1,               # read the point cloud this often (the Mid-360 makes one full scan per 0.1 s)
    "mission_phases": ("HOME",),       # 2026-12-08: also active in these MISSION hover phases (the hover leg home)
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
    import omni.timeline
    import omni.ui as ui
    import omni.usd
    from pxr import Usd, UsdGeom

    BASE = "/World/stl_drone/Geometry/base_link"
    (x0, x1), (y0, y1), (z0, z1) = BRAKE["body_box"]
    CORNERS = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    LO, HI = CORNERS.min(0).astype(np.float32), CORNERS.max(0).astype(np.float32)

    class LidarBrake:
        def __init__(self):
            self.drone = drone
            self.on = False
            self.loading = False             # sensors are being switched ON (takes a moment)
            self.P = None                    # last scan: points at the drone's height, world-aligned axes around base_link
            self.t_scan = None               # wall time of the last scan
            self.pos_scan = None             # drone position when that scan was taken
            self.sig = None                  # cheap fingerprint of the last scan (to skip repeated, unchanged data)
            self.t_read = 0.0
            self.ahead = None                # cached result for one direction: (u2, dist or None, point)
            self.rp = self.annot = None
            self.frame = 0
            self.scans = 0                   # new scans used (about 10 per second)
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
        def works_now(self):
            """HOVER, or a MISSION hover phase in BRAKE["mission_phases"] (the hover leg home)."""
            d = self.drone
            if d.flight_mode == "HOVER":
                return True
            if d.flight_mode == "MISSION":
                mc = (getattr(d, "controllers", None) or {}).get("MISSION")
                return mc is not None and mc.phase in BRAKE["mission_phases"]
            return False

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
            st = omni.usd.get_context().get_stage()
            xc = UsdGeom.XformCache(Usd.TimeCode.Default())
            self.M = np.array(xc.GetLocalToWorldTransform(st.GetPrimAtPath(self.lidar_path)) *
                              xc.GetLocalToWorldTransform(st.GetPrimAtPath(BASE)).GetInverse())   # lidar -> base_link (fixed)

        def detach(self):
            if self.annot is not None:
                try:
                    self.annot.detach()
                except Exception:
                    pass
            self.annot = self.rp = None
            self.P = self.ahead = self.sig = None

        def read_scan(self):
            """Called about 10 times per second (the lidar makes one full scan every 0.1 s), never every frame."""
            d = self.annot.get_data() if self.annot is not None else None
            p = d.get("data") if isinstance(d, dict) else d
            if p is None or not len(p):
                return
            p = np.asarray(p, np.float32).reshape(-1, 3)
            sig = (len(p), float(p[0, 0]), float(p[len(p) // 2, 1]), float(p[-1, 2]))
            if sig == self.sig:                                       # the same scan as last time: nothing new
                return
            self.sig = sig
            last = self.drone.last
            if last is None:
                return
            R = np.asarray(last[1], np.float32)
            p = p[np.einsum("ij,ij->i", p, p) > 0.0025]               # no return = zeros
            M = self.M.astype(np.float32)
            b = p @ M[:3, :3] + M[3, :3]                              # lidar -> base_link
            b = b[~np.all((b >= LO) & (b <= HI), axis=1)]             # drop the drone itself
            P = b @ R.T                                               # world-aligned axes around base_link
            P = P[(P[:, 2] > BRAKE["band_z"][0]) & (P[:, 2] < BRAKE["band_z"][1])]   # only at the drone's height
            self.P, self.t_scan, self.pos_scan = P[:, :2].copy(), time.time(), np.asarray(last[0], float)
            self.scans += 1
            if self.ahead is not None:                                # refresh the last direction with the new scan
                self.ahead = self.look(self.ahead[0], R)

        def look(self, u2, R):
            """Nearest scan point in direction u2 (unit, world xy), in a corridor as wide as the drone.
            Returns (u2, distance from the drone's outline at scan time or None, point)."""
            C = (CORNERS @ np.asarray(R, float).T)[:, :2]
            ahead_body = float(np.max(C @ u2))                   # how far the drone reaches forward along u2
            side = np.array([-u2[1], u2[0]])
            half_w = float(np.max(np.abs(C @ side))) + BRAKE["corridor_extra"]
            along = self.P @ u2.astype(np.float32)
            front = along > 0                                    # only points in front (half the scan or less)
            if not front.any():
                return (u2, None, None)
            Pf, af = self.P[front], along[front]
            sel = np.abs(Pf @ side.astype(np.float32)) < half_w
            if not sel.any():
                return (u2, None, None)
            k = int(np.argmin(np.where(sel, af, np.inf)))
            return (u2, float(af[k]) - ahead_body, Pf[k].copy())

        # ---------------------------------------------------------------- the limit (called by drone.py every physics step)
        def limit(self, target, st):
            """Cheap: only a few numbers per physics step. The point cloud is searched only when a new scan
            arrives (read_scan) or when the wanted direction turns by more than about 10 deg."""
            if not self.on or not self.works_now():
                # clear everything left from HOVER (also an old "no data": it kept the label at "loading lidar...")
                if self.status.get("dist") is not None or self.status.get("active") or self.status.get("nodata"):
                    self.status = dict(dist=None, vmax=None, active=False)
                return target
            fresh = self.P is not None and time.time() - self.t_scan < BRAKE["max_age_s"]
            if not fresh:
                self.status = dict(dist=None, vmax=None, active=False, nodata=True, loading=self.loading)
                return target
            target = np.asarray(target, float)
            speed = float(np.hypot(target[0], target[1]))
            if speed < 1e-3:
                v = np.asarray(st["v"][:2], float)               # no command: still check where it drifts
                vn = float(np.hypot(v[0], v[1]))
                if vn < 0.2:
                    self.status = dict(dist=None, vmax=None, active=False)
                    return target
                u2 = v / vn
            else:
                u2 = target[:2] / speed
            if self.ahead is None or float(self.ahead[0] @ u2) < 0.985:   # new direction (more than 10 deg)
                self.ahead = self.look(u2, st["R"])
            _, dist, point = self.ahead
            if dist is None:
                self.status = dict(dist=None, vmax=None, active=False)
                return target
            # the scan is up to 0.1 s old: take off how far the drone moved towards it since then
            dist -= float((np.asarray(st["p"][:2], float) - self.pos_scan[:2]) @ self.ahead[0])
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
            v_along = float(target[:2] @ u2)
            active = v_along > vmax
            if active:
                target = target.copy()
                target[:2] = target[:2] - (v_along - vmax) * u2
                if not self.status.get("active"):
                    self.events += 1
            self.status = dict(dist=dist, vmax=vmax, active=active, point=point)   # point: around base_link, world axes (xy)
            return target

        # ---------------------------------------------------------------- panel
        def set_on(self, on):
            self.on = bool(on)
            self.status = dict(dist=None, vmax=None, active=False)
            self.ahead = None
            self.drone.set_hover_limiter(self.limit if self.on else None)   # no lidar data yet = no limit
            print(f"[BRAKE] LIDAR BRAKE {'ON' if self.on else 'OFF'} (margin {BRAKE['margin_m']} m, HOVER only)")
            h = self.horn()
            if self.on and h is not None and not h.on and not self.loading:
                # the brake needs the lidar. Starting the sensors takes about 0.2-0.4 s: first show
                # "loading lidar..." (two frames, so the window can draw it), then start them.
                self.loading, self.t_loading = True, time.time()
                try:
                    import asyncio
                    asyncio.ensure_future(self._start_sensors())
                except Exception as e:             # no event loop: start them now (else "loading lidar..." forever)
                    print("[BRAKE] async sensor start not possible, starting now:", e)
                    self.loading = False
                    h.set_sensors(True)
            self.update_ui()

        async def _start_sensors(self):
            app = omni.kit.app.get_app()
            try:
                for _ in range(2):
                    await app.next_update_async()
                h = self.horn()
                if self.on and h is not None and not h.on:
                    h.set_sensors(True)
            except Exception as e:
                print("[BRAKE] could not switch the sensors ON:", e)
            finally:
                self.loading = False
                self.update_ui()

        def on_update(self, _e):
            self.frame += 1
            if self.on:
                # read the lidar only when it can matter: brake ON, simulation playing, HOVER, at the scan rate (10 Hz)
                playing = omni.timeline.get_timeline_interface().is_playing()
                if playing and self.works_now():
                    self.attach()
                    now = time.time()
                    if self.annot is not None and now - self.t_read >= BRAKE["read_every_s"]:
                        self.t_read = now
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
            h = self.horn()
            if self.loading and time.time() - getattr(self, "t_loading", 0.0) > 10.0:    # never hang at "loading lidar..."
                print("[BRAKE] sensors did not start in 10 s: trying again now")
                self.loading = False
                if self.on and h is not None and not h.on:
                    h.set_sensors(True)
            mode = self.drone.flight_mode if not self.works_now() else "HOVER"
            if not self.on:
                txt, col = f"stops {BRAKE['margin_m']:g} m before obstacles (HOVER only)", 0xFFC0C0C0
            elif mode != "HOVER":
                # outside HOVER the sensors still switch ON; the brake itself waits for HOVER
                if self.loading:
                    txt = f"loading lidar... (brake works only in HOVER, now {mode})"
                elif h is None:
                    txt = f"no sensor horn loaded; brake works only in HOVER (now {mode})"
                else:
                    txt = f"sensors {'ON' if h.on else 'OFF'}; brake works only in HOVER (now {mode})"
                col = 0xFFC0C0C0
            elif self.loading or (s.get("nodata") and self.scans == 0 and (h is None or not h.on)):
                txt, col = "loading lidar...", 0xFF40B0FF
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
