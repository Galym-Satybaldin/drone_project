"""SENSOR HORN: a Livox Mid-360 lidar and an Insta360 X5 360 camera on a slim mast, on the top panel near the nose.

Loaded by autostart.py (one line in MODULES). drone.py is not changed by this file: it only calls
drone.add_payload(), so the flight code knows the extra mass, centre of mass, inertia and drag.

What it does:
  1. Builds the horn on the drone (session layer only, never saved into the scene):
     base plate + lidar standoff + carbon pole, the Mid-360 and the Insta360 X5 at real size (1:1).
  2. Adds its mass and air drag to the drone (drone.add_payload, 3 parts: mast, lidar, camera).
  3. SENSORS ON/OFF button (OFF at start). ON = the sensors render and publish to ROS 2:
        /livox/lidar                 sensor_msgs/PointCloud2, 10 Hz full scans, frame livox_frame
        /insta360/front/image_raw    sensor_msgs/Image rgb8 (200 deg fisheye), frame insta360_front
        /insta360/back/image_raw     sensor_msgs/Image rgb8 (200 deg fisheye), frame insta360_back
        /tf                          world -> base_link -> livox_frame, insta360_front, insta360_back
        /clock                       simulation time (start RViz with use_sim_time)
     The same names as Andrey-Arsen/go2-mid360-insta360-mapping, so its RViz files work too.
     RViz:  source /opt/ros/jazzy/setup.bash && rviz2 -d rviz/vtol_horn.rviz --ros-args -p use_sim_time:=true
  4. Lidar mount (setting + drop-down): upright (default), tilted forward/down, upside down.

Sources (MIT): sensor settings and the two STL shapes from Andrey-Arsen/go2-mid360-insta360-mapping,
the Mid-360 Isaac Sim 6.2 lidar (official Livox petal pattern) from 123tthh/Livox_MID360_IsaacSim.
[E] = estimate, [M] = measured (from our 3D model or from the sensor data sheet / CAD).
Body axes (base_link): X = nose, Y = left, Z = up. Units: m, kg, deg, Hz.
"""
import builtins
import math
import os

HORN = {
    "enabled": True,                    # False = no horn at all (no mass, no drag, no sensors)
    # foot of the lidar standoff on the top panel of the fuselage, base_link axes.
    # x 0.25 [E] (near the nose; the nose tip is at x 0.48 [M]), top panel z 0.124 [M] (flat from x 0 to 0.30)
    "mount_xyz": (0.25, 0.0, 0.124),
    "mast": {                           # slim drone mast (NOT the Go2 bracket: no Jetson on it)
        "mass": 0.15,                   # [E] kg: plate 0.04 + standoff 0.03 + carbon pole and clamps 0.08
        "plate": (0.10, 0.07, 0.004),   # [E] m: length, width, thickness
        "standoff": (0.03, 0.02),       # [E] m: diameter, height (gap between the panel and the lidar bottom)
        "pole_d": 0.012,                # [E] m: carbon tube
        "pole_x": -0.045,               # [E] m: the pole stands behind the lidar (it carries the camera)
    },
    "lidar": {
        "mass": 0.265,                  # [M] Livox data sheet
        "mount": "upright",             # "upright" (sees -7..+52 deg), "tilted" (pitched down by tilt_deg),
                                        # "upside_down" (sees -52..+7 deg; on top of the body it mostly sees the drone)
        "tilt_deg": 30.0,               # used by "tilted": front of the scan looks 30 deg lower (-37..+22 deg)
        "range_m": (0.1, 70.0),         # [M] of the Isaac asset (the real sensor: 40 m at 10 % reflectivity)
    },
    "camera": {
        "mass": 0.20,                   # [M] Insta360 X5
        "above_lidar": 0.19,            # [M] of the Go2 horn: lens centre above the lidar body centre, m
        "size_px": 960,                 # each fisheye image is size_px x size_px (the real one: 1920 per lens at 360 video)
        "rate_hz": 5.0,                 # ROS image rate (render frames are skipped in between)
        "fov_deg": 200.0,               # [M] each lens
    },
    # air drag of each part, Cd x area, m2: (along the nose, sideways, up/down)  [E]
    #   lidar  cylinder 65 x 60 mm: Cd 0.8 side, 1.0 top.   camera  46 x 38 x 125 mm box: Cd 1.0
    #   mast   pole 12 mm x 133 mm (Cd 1.2) + standoff (Cd 1.0); the plate lies flat on the panel
    "drag": {"mast": (0.0024, 0.0024, 0.0005), "lidar": (0.0031, 0.0031, 0.0033), "camera": (0.0058, 0.0048, 0.0017)},
    "ros2": True,                       # publish ROS 2 topics while the sensors are ON
    "fps_warning": 30.0,                # print a hint when the viewport is slower than this with sensors ON
}

BASE = "/World/stl_drone/Geometry/base_link"
ROOT = BASE + "/SensorHorn"
GRAPH = "/SensorHornROS2"
ASSETS = os.path.join(PROJECT_ROOT, "assets")
MID360_ASSET = os.path.join(ASSETS, "third_party", "livox_mid360", "petal_scan", "standalone", "Livox_MID360_Petal_Scan.usd")
LIDAR_IN_ASSET = "torso_link/mid360_link/mid360_native_approx"
LIDAR_BODY_CENTRE = -0.017      # [M] the Mid-360 body centre is 17 mm below its point cloud origin (origin: 47 mm above bottom)
LIDAR_HALF_H, LIDAR_R = 0.030, 0.0325
CAM_TO_BOTTOM, CAM_TO_CENTRE = 0.1032, 0.0409     # [M] Insta360 X5: lens centre to the bottom / to the body centre
LENS_OFFSET = 0.0171                              # [M] each lens is 17 mm in front of / behind the centre
MOUNTS = ("upright", "tilted", "upside_down")

old = getattr(builtins, "_sensor_horn", None)     # drop the old copy (autostart.py or Script Editor ran before)
if old is not None:
    try:
        old.close()
    except Exception as e:
        print("[HORN] old copy did not close cleanly:", e)
builtins._sensor_horn = None


def _horn_main(drone, HORN):
    import carb
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.ui as ui
    import omni.usd
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    def layout():
        """All positions in base_link axes. Returns a dict of the important points."""
        x0, y0, z0 = HORN["mount_xyz"]
        m, c = HORN["mast"], HORN["camera"]
        zc = z0 + m["standoff"][1] + LIDAR_HALF_H                       # lidar body centre
        zl = zc + c["above_lidar"]                                      # lens centre
        xp = x0 + m["pole_x"]
        return dict(x0=x0, y0=y0, z0=z0, lidar_centre=np.array([x0, y0, zc]), lens=np.array([xp, y0, zl]),
                    cam_centre=np.array([xp, y0, zl - CAM_TO_CENTRE]), pole=(xp, z0 + m["plate"][2], zl - CAM_TO_BOTTOM))

    def lidar_rotation(mount):
        """Rotation of the lidar around its body centre, as (roll, pitch, yaw) deg for the xform (X, Y, Z order)."""
        if mount == "tilted":
            return (0.0, float(HORN["lidar"]["tilt_deg"]), 0.0)          # + around Y = front looks down
        if mount == "upside_down":
            return (180.0, 0.0, 0.0)
        return (0.0, 0.0, 0.0)

    class SensorHorn:
        def __init__(self):
            self.drone = drone
            self.on = False
            self.rps, self.writers = [], []
            self.ros_ok = None
            self.win = self.btn = self.status = self.fps_label = self.combo = None
            self.update_sub = None
            self.frames, self.t0, self.fps, self.slow_s = 0, None, None, 0.0
            self.mount = HORN["lidar"]["mount"]
            if self.mount not in MOUNTS:
                raise ValueError(f"lidar mount must be one of {MOUNTS}")
            self.L = layout()
            self.stage = omni.usd.get_context().get_stage()
            self.build()
            self.add_mass()
            self.build_ui()
            self.update_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self.on_update, name="sensor_horn.update")

        # ---------------------------------------------------------------- model on the drone
        def build(self):
            st = self.stage
            if not st.GetPrimAtPath(BASE):
                raise RuntimeError("drone base_link not found: " + BASE)
            L, m = self.L, HORN["mast"]
            with Usd.EditContext(st, st.GetSessionLayer()):
                if st.GetPrimAtPath(ROOT):
                    st.RemovePrim(ROOT)
                UsdGeom.Xform.Define(st, ROOT)
                grey = Gf.Vec3f(0.55, 0.56, 0.58)
                carbon = Gf.Vec3f(0.12, 0.12, 0.13)
                # base plate (lies on the panel), standoff under the lidar, pole behind the lidar
                pl = m["plate"]
                self.box(ROOT + "/mast/plate", (L["x0"] - 0.015, L["y0"], L["z0"] + pl[2] / 2), pl, grey)
                d, h = m["standoff"]
                self.cyl(ROOT + "/mast/standoff", (L["x0"], L["y0"], L["z0"] + pl[2] + (h - pl[2]) / 2), d / 2, h - pl[2], grey)
                xp, zb, zt = L["pole"]
                self.cyl(ROOT + "/mast/pole", (xp, L["y0"], (zb + zt) / 2), m["pole_d"] / 2, zt - zb, carbon)
                # lidar: rotates around its body centre; inside, the point cloud origin is 17 mm above the centre
                lm = UsdGeom.Xform.Define(st, ROOT + "/lidar_mount")
                lm.AddTranslateOp().Set(Gf.Vec3d(*L["lidar_centre"].tolist()))
                lm.AddRotateXYZOp().Set(Gf.Vec3f(*lidar_rotation(self.mount)))
                lf = UsdGeom.Xform.Define(st, ROOT + "/lidar_mount/livox_frame")
                lf.AddTranslateOp().Set(Gf.Vec3d(0, 0, -LIDAR_BODY_CENTRE))
                vis = UsdGeom.Xform.Define(st, ROOT + "/lidar_mount/livox_frame/shape")
                vis.GetPrim().GetReferences().AddReference(os.path.join(ASSETS, "sensor_horn", "mid360.usd"))
                sensor = UsdGeom.Xform.Define(st, ROOT + "/lidar_mount/livox_frame/MID360")
                sensor.GetPrim().GetReferences().AddReference(MID360_ASSET)
                torso = st.GetPrimAtPath(ROOT + "/lidar_mount/livox_frame/MID360/torso_link")
                if torso.HasAPI(UsdPhysics.RigidBodyAPI):
                    torso.RemoveAPI(UsdPhysics.RigidBodyAPI)      # a part of base_link, not its own body
                for p in Usd.PrimRange(torso):
                    if p.HasAPI(UsdPhysics.CollisionAPI):
                        p.RemoveAPI(UsdPhysics.CollisionAPI)
                imu = st.GetPrimAtPath(ROOT + "/lidar_mount/livox_frame/MID360/torso_link/mid360_imu")
                if imu:
                    imu.SetActive(False)                          # not used (it would need a 200 Hz physics step)
                cad = st.GetPrimAtPath(ROOT + "/lidar_mount/livox_frame/MID360/torso_link/mid360_link/CAD")
                if cad:
                    UsdGeom.Imageable(cad).MakeInvisible()        # lies on its side in the asset; our shape is used
                self.lidar_path = f"{ROOT}/lidar_mount/livox_frame/MID360/{LIDAR_IN_ASSET}"
                lidar = st.GetPrimAtPath(self.lidar_path)
                if not lidar or lidar.GetTypeName() != "OmniLidar":
                    raise RuntimeError("Mid-360 lidar not found in " + MID360_ASSET)
                lidar.CreateAttribute("isaac:nameOverride", Sdf.ValueTypeNames.String).Set("livox_frame")
                # camera body + two fisheye lenses (USD cameras look along their -Z, up = +Y)
                cam = UsdGeom.Xform.Define(st, ROOT + "/insta360")
                cam.AddTranslateOp().Set(Gf.Vec3d(*L["lens"].tolist()))
                body = UsdGeom.Xform.Define(st, ROOT + "/insta360/shape")
                body.GetPrim().GetReferences().AddReference(os.path.join(ASSETS, "sensor_horn", "insta360_x5.usd"))
                self.lenses = {}
                for name, sign in (("insta360_front", 1.0), ("insta360_back", -1.0)):
                    path = f"{ROOT}/insta360/{name}"
                    self.fisheye(path, sign)
                    self.lenses[path] = (f"insta360/{name.split('_')[1]}/image_raw", name)
            print(f"[HORN] horn built on the drone (session layer): lidar centre {np.round(L['lidar_centre'], 3)}, "
                  f"lens centre {np.round(L['lens'], 3)} m (base_link), lidar {self.mount}")

        def box(self, path, pos, size, colour):
            c = UsdGeom.Cube.Define(self.stage, path)
            c.CreateSizeAttr(1.0)
            c.AddTranslateOp().Set(Gf.Vec3d(*pos))
            c.AddScaleOp().Set(Gf.Vec3f(*size))
            c.CreateDisplayColorAttr([colour])

        def cyl(self, path, pos, r, h, colour):
            c = UsdGeom.Cylinder.Define(self.stage, path)
            c.CreateRadiusAttr(r)
            c.CreateHeightAttr(h)
            c.CreateAxisAttr("Z")
            c.AddTranslateOp().Set(Gf.Vec3d(*pos))
            c.CreateDisplayColorAttr([colour])

        def fisheye(self, path, sign):
            """A 200 deg equidistant fisheye (f-theta) looking forward (sign +1) or backward (-1). Same lens as the Go2 horn."""
            cam = UsdGeom.Camera.Define(self.stage, path)
            # rows = camera X, Y, Z axes in the body: looks along +-X (camera -Z), up = Z
            M = Gf.Matrix4d(0, -sign, 0, 0, 0, 0, 1, 0, -sign, 0, 0, 0, sign * LENS_OFFSET, 0, 0, 1)
            cam.AddTransformOp().Set(M)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 3000.0))
            p = cam.GetPrim()
            p.AddAppliedSchema("OmniLensDistortionFthetaAPI")
            n, fov = 1920.0, HORN["camera"]["fov_deg"]
            k1 = math.radians(fov / 2) / (n / 2)          # equidistant: angle = k1 x pixels from the centre
            for name, typ, val in (("model", Sdf.ValueTypeNames.Token, "ftheta"),
                                   ("ftheta:nominalWidth", Sdf.ValueTypeNames.Float, n),
                                   ("ftheta:nominalHeight", Sdf.ValueTypeNames.Float, n),
                                   ("ftheta:opticalCenter", Sdf.ValueTypeNames.Float2, Gf.Vec2f(n / 2, n / 2)),
                                   ("ftheta:maxFov", Sdf.ValueTypeNames.Float, fov),
                                   ("ftheta:k0", Sdf.ValueTypeNames.Float, 0.0), ("ftheta:k1", Sdf.ValueTypeNames.Float, k1),
                                   ("ftheta:k2", Sdf.ValueTypeNames.Float, 0.0), ("ftheta:k3", Sdf.ValueTypeNames.Float, 0.0),
                                   ("ftheta:k4", Sdf.ValueTypeNames.Float, 0.0)):
                p.CreateAttribute("omni:lensdistortion:" + name, typ).Set(val)
            p.CreateAttribute("isaac:nameOverride", Sdf.ValueTypeNames.String).Set(path.rsplit("/", 1)[1])

        def set_mount(self, mount):
            if mount not in MOUNTS:
                return
            self.mount = mount
            st = self.stage
            with Usd.EditContext(st, st.GetSessionLayer()):
                UsdGeom.Xformable(st.GetPrimAtPath(ROOT + "/lidar_mount")).GetOrderedXformOps()[1].Set(
                    Gf.Vec3f(*lidar_rotation(mount)))
            if self.on:
                self.set_sensor_tfs()                            # the lidar frame turned with the mount
            print(f"[HORN] lidar mount: {mount}")

        # ---------------------------------------------------------------- mass and drag
        def parts(self):
            """(name, mass, centre of mass, drag area, own inertia) of the 3 parts, base_link axes."""
            L, m = self.L, HORN["mast"]
            xp, zb, zt = L["pole"]
            pl, (d, h) = m["plate"], m["standoff"]
            # mast: plate 0.04, standoff 0.03, pole and clamps the rest [E]
            pieces = [(0.04, (L["x0"] - 0.015, L["y0"], L["z0"] + pl[2] / 2)),
                      (0.03, (L["x0"], L["y0"], L["z0"] + h / 2)),
                      (m["mass"] - 0.07, (xp, L["y0"], (zb + zt) / 2))]
            mm = sum(p[0] for p in pieces)
            mc = sum(p[0] * np.array(p[1]) for p in pieces) / mm
            lp = zt - zb
            mast_i = ((m["mass"] - 0.07) * lp ** 2 / 12 + 2e-5, (m["mass"] - 0.07) * lp ** 2 / 12 + 4e-5, 2e-5)
            r, hh, ml = LIDAR_R, 2 * LIDAR_HALF_H, HORN["lidar"]["mass"]
            lid_i = (ml * (3 * r * r + hh * hh) / 12, ml * (3 * r * r + hh * hh) / 12, ml * r * r / 2)
            mc_ = HORN["camera"]["mass"]
            a, b, c = 0.038, 0.046, 0.1245                     # [M] box of the camera: X, Y, Z
            cam_i = (mc_ * (b * b + c * c) / 12, mc_ * (a * a + c * c) / 12, mc_ * (a * a + b * b) / 12)
            dr = HORN["drag"]
            return [("sensor_horn_mast", mm, mc, dr["mast"], mast_i),
                    ("sensor_horn_lidar", ml, L["lidar_centre"], dr["lidar"], lid_i),
                    ("sensor_horn_camera", mc_, L["cam_centre"], dr["camera"], cam_i)]

        def add_mass(self):
            if self.drone is None or not hasattr(self.drone, "add_payload"):
                print("[HORN] WARNING: the drone has no add_payload(): horn mass and drag are NOT in the flight model")
                return
            ps = self.parts()
            for i, (name, mass, xyz, cda, inertia) in enumerate(ps):
                ok = self.drone.add_payload(name, mass, xyz, cda, inertia, update=(i == len(ps) - 1))
            total = sum(p[1] for p in ps)
            com = sum(p[1] * np.asarray(p[2]) for p in ps) / total
            cx = sum(np.asarray(p[3])[0] for p in ps)
            print(f"[HORN] horn mass {total:.3f} kg (its centre of mass {np.round(com, 3)} m), drag along the nose "
                  f"{cx:.4f} m2. Drone ready: {ok}")

        # ---------------------------------------------------------------- sensors
        def toggle(self):
            self.set_sensors(not self.on)

        def set_sensors(self, on):
            if on == self.on:
                return
            try:
                self.start_sensors() if on else self.stop_sensors()
            except Exception as e:
                carb.log_error(f"[HORN] sensors {'ON' if on else 'OFF'} failed: {e!r}")
                self.stop_sensors()
            self.update_button()

        def start_sensors(self):
            import omni.replicator.core as rep
            import omni.syntheticdata
            import omni.syntheticdata._syntheticdata as sd
            self.on = True
            self.frames, self.t0, self.fps, self.slow_s = 0, None, None, 0.0
            if HORN["ros2"] and self.ros_ok is None:
                try:
                    from isaacsim.core.utils.extensions import enable_extension
                    self.ros_ok = bool(enable_extension("isaacsim.ros2.bridge"))
                    omni.kit.app.get_app().update()
                    # the extension can be "enabled" while its ROS 2 libraries failed to load (Isaac Sim started
                    # without ROS 2 settings, e.g. not via start.sh): then the ROS 2 writers do not exist
                    rep.writers.get("RtxLidarROS2PublishPointCloudBuffer")
                except Exception as e:
                    carb.log_error("[HORN] ROS 2 bridge is NOT running, the sensors run WITHOUT ROS 2 (RViz gets nothing). "
                                   "Close Isaac Sim and open it with ./start.sh (it sets up ROS 2). Reason: " + repr(e))
                    self.ros_ok = False
            ros = HORN["ros2"] and self.ros_ok
            rp = rep.create.render_product(self.lidar_path, [1, 1], name="HornMid360")
            self.rps.append(rp)
            self.lidar_rp = rp
            if ros:
                w = rep.writers.get("RtxLidarROS2PublishPointCloudBuffer")
                w.initialize(topicName="livox/lidar", frameId="livox_frame")
                w.attach([rp])
                self.writers.append(w)
            size, step = int(HORN["camera"]["size_px"]), max(1, round(60.0 / HORN["camera"]["rate_hz"]))
            rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
            self.cam_rps = {}
            for path, (topic, frame) in self.lenses.items():
                rp = rep.create.render_product(path, (size, size), name=f"Horn_{frame}")
                self.rps.append(rp)
                self.cam_rps[frame] = rp
                if ros:
                    w = rep.writers.get(f"{rv}ROS2PublishImage")
                    w.initialize(topicName=topic, frameId=frame, queueSize=1)
                    w.attach([rp])
                    self.writers.append(w)
                    gate = omni.syntheticdata.SyntheticData._get_node_path(rv + "IsaacSimulationGate", rp.path)
                    import omni.graph.core as og
                    og.Controller.attribute(gate + ".inputs:step").set(step)
            if ros:
                self.build_tf_graph()
            print(f"[HORN] SENSORS ON: Mid-360 10 Hz, 2 fisheye lenses {size} px "
                  f"at about {60.0 / step:.0f} Hz (render frame step {step})" +
                  (". ROS 2: /livox/lidar, /insta360/front/image_raw, /insta360/back/image_raw, /tf, /clock" if ros
                   else ". ROS 2 off"))

        def sensor_tfs(self):
            """base_link -> livox_frame, insta360_front, insta360_back: fixed poses, computed here from the scene.
            Lenses get the ROS camera (optical) frame: z along the view, x right, y down, exactly as Isaac Sim's
            own TF node does for a USD camera (180 deg about x on top of the USD camera axes)."""
            st = self.stage
            xc = UsdGeom.XformCache(Usd.TimeCode.Default())
            base_inv = xc.GetLocalToWorldTransform(st.GetPrimAtPath(BASE)).GetInverse()
            rx180 = Gf.Matrix4d(1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1)
            frames, trans, quats = [], [], []
            for path, frame, camera in [(self.lidar_path, "livox_frame", False)] + \
                                        [(p, f, True) for p, (_, f) in self.lenses.items()]:
                M = xc.GetLocalToWorldTransform(st.GetPrimAtPath(path)) * base_inv     # sensor -> base_link
                if camera:
                    M = rx180 * M
                M = M.RemoveScaleShear()
                q = M.ExtractRotationQuat().GetNormalized()
                frames.append(frame)
                trans.append(list(M.ExtractTranslation()))
                quats.append(list(q.GetImaginary()) + [q.GetReal()])              # x, y, z, w
            return frames, trans, quats

        def set_sensor_tfs(self):
            import omni.graph.core as og
            if not self.stage.GetPrimAtPath(GRAPH):
                return
            frames, trans, quats = self.sensor_tfs()
            og.Controller.attribute(GRAPH + "/tf_sensors.inputs:parentFrames").set(["base_link"] * len(frames))
            og.Controller.attribute(GRAPH + "/tf_sensors.inputs:childFrames").set(frames)
            og.Controller.attribute(GRAPH + "/tf_sensors.inputs:translations").set(trans)
            og.Controller.attribute(GRAPH + "/tf_sensors.inputs:orientations").set(quats)

        def build_tf_graph(self):
            # /tf: world -> base_link (the drone, from physics) and base_link -> sensors (fixed, given as numbers).
            # Not "parent /World" and not the sensor prims as targets: they are no physics bodies, and Isaac Sim's
            # TF node then printed "[PoseTree] ... getObjectType eInvalid" every frame for each of them.
            # A blank parent = the stage world, frame name "world" (same coordinates as the drone's own position).
            import omni.graph.core as og
            st = self.stage
            keys = og.Controller.Keys
            with Usd.EditContext(st, st.GetSessionLayer()):     # never saved into the scene
              og.Controller.edit(
                {"graph_path": GRAPH, "evaluator_name": "execution"},
                {keys.CREATE_NODES: [
                    ("tick", "omni.graph.action.OnPlaybackTick"),
                    ("time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                    ("tf_body", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ("tf_sensors", "isaacsim.ros2.bridge.ROS2PublishTransformTree")],
                 keys.CONNECT: [(f"tick.outputs:tick", f"{n}.inputs:execIn") for n in ("clock", "tf_body", "tf_sensors")] +
                               [(f"time.outputs:simulationTime", f"{n}.inputs:timeStamp") for n in ("clock", "tf_body", "tf_sensors")] +
                               [(f"context.outputs:context", f"{n}.inputs:context") for n in ("clock", "tf_body", "tf_sensors")],
                 keys.SET_VALUES: [
                    ("tf_body.inputs:targetPrims", [Sdf.Path(BASE)])]})
            self.set_sensor_tfs()

        def stop_sensors(self):
            self.on = False
            while self.writers:                 # detach everything first, then destroy the render products
                try:
                    self.writers.pop().detach()
                except Exception as e:
                    print("[HORN] writer detach:", e)
            while self.rps:
                try:
                    self.rps.pop().destroy()
                except Exception as e:
                    print("[HORN] render product:", e)
            if self.stage.GetPrimAtPath(GRAPH):
                with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                    self.stage.RemovePrim(GRAPH)
            self.fps = None
            print("[HORN] SENSORS OFF")

        # ---------------------------------------------------------------- panel
        def build_ui(self):
            self.win = ui.Window("SENSOR HORN", width=330, height=150)
            with self.win.frame:
                with ui.VStack(spacing=5):
                    self.btn = ui.Button("", height=36, clicked_fn=self.toggle)
                    with ui.HStack(height=24, spacing=5):
                        ui.Label("Lidar mount", width=80)
                        self.combo = ui.ComboBox(MOUNTS.index(self.mount), "upright", "tilted (30 deg down)", "upside down")
                        self.combo.model.add_item_changed_fn(
                            lambda m, _: self.set_mount(MOUNTS[m.get_item_value_model().as_int]))
                    self.status = ui.Label("", height=18, word_wrap=True)
                    self.fps_label = ui.Label("", height=18)
            self.update_button()
            vp = ui.Workspace.get_window("Viewport")
            if vp and vp.width > 400:
                self.win.position_x, self.win.position_y = vp.position_x + 30, vp.position_y + 60

        def update_button(self):
            if not self.btn:
                return
            self.btn.text = "SENSORS: ON (press for OFF)" if self.on else "SENSORS: OFF (press for ON)"
            self.btn.style = {"background_color": 0xFF2E7D32 if self.on else 0xFF444444}
            m = sum(p[1] for p in self.parts())
            dom = os.environ.get("ROS_DOMAIN_ID", "0")
            ros = (f"ROS 2 on, domain {dom}" if (self.on and HORN["ros2"] and self.ros_ok) else
                   "ROS 2 NOT RUNNING: open Isaac Sim with start.sh" if (self.on and HORN["ros2"]) else "ROS 2 off" if self.on else "")
            self.status.text = (f"Horn {m:.2f} kg. Lidar 10 Hz, lenses {HORN['camera']['size_px']} px "
                                f"{HORN['camera']['rate_hz']:g} Hz. {ros}")

        def on_update(self, e):
            """Counts frames: the viewport FPS is shown while the sensors are ON."""
            import time
            if not self.on:
                if self.fps_label and self.fps_label.text:
                    self.fps_label.text = ""
                return
            now = time.time()
            if self.t0 is None:
                self.t0, self.frames = now, 0
                return
            self.frames += 1
            if now - self.t0 >= 1.0:
                self.fps = self.frames / (now - self.t0)
                self.t0, self.frames = now, 0
                playing = omni.timeline.get_timeline_interface().is_playing()
                if self.fps_label:
                    self.fps_label.text = f"Viewport: {self.fps:.0f} FPS" + ("" if playing else " (press Play)")
                    self.fps_label.style = {"color": 0xFF60FF60 if self.fps >= HORN["fps_warning"] else 0xFF4040FF}
                self.slow_s = self.slow_s + 1 if (playing and self.fps < HORN["fps_warning"]) else 0
                if self.slow_s == 5:
                    print(f"[HORN] viewport only {self.fps:.0f} FPS with sensors ON. Try a smaller HORN['camera']['size_px'] "
                          f"or rate_hz in scripts/modules/sensor_horn.py")

        def close(self):
            self.update_sub = None
            self.stop_sensors() if self.on else None
            if self.win:
                self.win.destroy()
            self.win = self.btn = self.status = self.fps_label = self.combo = None
            st = omni.usd.get_context().get_stage()
            if st and st.GetPrimAtPath(ROOT) and omni.timeline.get_timeline_interface().is_stopped():
                with Usd.EditContext(st, st.GetSessionLayer()):
                    st.RemovePrim(ROOT)

    return SensorHorn()


if HORN["enabled"]:
    builtins._sensor_horn = _horn_main(drone, HORN)
    print("[HORN] sensor horn ready. Sensors are OFF: press SENSORS ON in the SENSOR HORN window")
else:
    print("[HORN] disabled (HORN['enabled'] = False)")
