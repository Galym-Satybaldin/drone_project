# Drone Sim: VTOL quadplane physics + camera + controls (Isaac Sim 6.2).
# Loaded by autostart.py. To run it by hand in Script Editor:
#   exec(open("<project folder>/scripts/drone.py").read())
import builtins
import os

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

    # ---------- STAGE 4.2: hover like a real quadplane (PX4 / ArduPilot QuadPlane), not like a small quadcopter
    "max_speed": 5.0,              # hover: joystick at the edge = this speed, m/s
    "max_side_speed": 4.0,         # hover only, m/s: faster sideways air on the fins turns the nose (weathervaning)
    "max_yaw_thrust": 20.0,        # N per motor that yaw may use, so roll and pitch always keep enough
    "hover": {
        "pusher_forward": True,    # like PX4 VT_FWD_THRUST_EN: the pusher pushes forward, the body stays level
        "max_nose_down": 4.0,      # deg. Forward tilt is only used if the pusher alone is not enough
        "max_nose_up": 8.0,        # deg: braking and flying backward
        "max_roll": 9.0,           # deg: sideways
        "accel": 1.5,              # m/s2, speeding up forward (pusher)
        "decel": 1.2,              # m/s2, braking and backward / sideways (tilt)
        "jerk": 2.5,               # m/s3: how fast the acceleration may change (gentle starts and stops)
        "tilt_jerk": 4.0,          # m/s3: how fast the tilt command may change (about 23 deg/s)
        "vel": 1.0, "int": 0.3,    # speed error -> acceleration. "int" balances the drag
    },
    "max_tilt": 20.0,              # TRANSITION only: the most tilt it may use
    "max_jerk": 12.0,              # TRANSITION only: how fast its tilt command may change, m/s3
    "climb_speed": 2.0,            # m/s
    "yaw_rate": 30.0,              # deg/s
    "yaw_accel": 15.0,             # deg/s2. Reaction torque is weak, so yaw is slow (Izz 3.6 kg*m2)
    "alt_pid": {"pos": 1.2, "vel": 3.0, "int": 1.0},    # height -> climb speed -> acceleration
    # angle -> rotation speed -> angular acceleration. Each value: roll, pitch, yaw
    # Stage 4.2: slower and softer (rise about 0.7 s), like a big aircraft. Before: (3.5, 3.5, 1.2), (10, 10, 3), (4, 4, 0.5)
    "att_pid": {"angle": (2.5, 2.5, 1.2), "rate": (9.0, 9.0, 3.0), "int": (1.5, 1.5, 0.5)},
    "pos_hold": {"pos": 0.5, "max_speed": 1.0},     # after you release the joystick: position -> speed

    # ---------- AIR DRAG (used now, estimates). No wind yet. Wing lift and wing drag come in STAGE 2
    "air_density": 1.225,          # kg/m3
    "plate_drag": 1.2,             # [E] drag coefficient of a wing / fin when the air hits it from the side
    # drag coefficient * area, m2: along the nose, sideways, up/down. Fuselage, booms, legs, stopped lift
    # propellers. The wing and tail have their own drag below (Stage 1 used 0.08 for the nose direction)
    # STAGE 4.4: along the nose 0.016 [E] (was 0.035): slim VT240 fuselage + booms + motor pods + legs + parked props.
    # It gives best lift/drag (11.8) near the VT240 economical cruise 18 m/s
    # STAGE 4.6: the 4 parked lift propellers now have their own drag ("prop_parking" "parked_cda"), so the nose value
    # is 0.016 - 4 x 0.0008 = 0.0128 (the total for a parked VTOL is the same as Stage 4.4)
    "body_cda": (0.0128, 0.25, 0.10),
    "rotor_drag": 0.36,            # N per m/s for each lift propeller at hover thrust
    # STAGE 4.4: stopped lift propellers park ALONG their booms (blades front-to-back), like the real VT240
    "prop_parking": {
        "enabled": True,
        "gain": 4.0,               # 1/s: rotation speed = gain x angle error (smooth stop at the aligned angle)
        "max_rate": 90.0,          # deg/s
        "unparked_cda": 0.006,     # [E] m2 extra drag of ONE stopped propeller standing across the airflow
        "parked_cda": 0.0008,      # [E] m2 drag of ONE stopped propeller parked along its boom (thin blade edge-on,
                                   #     hub). STAGE 4.6: was hidden in body_cda; now only while the motor is stopped
    },

    # ---------- STAGE 2: plane mode.  [M] = measured from the 3D model (scripts/measure_geometry.py)
    #                                  [T] = calculated from the measured shape (thin-airfoil theory)
    #                                  [E] = ESTIMATE: replace it with your real value
    # STAGE 4.4: CUAV Raefly VT240 Pro, official specs [M]: span 2438 mm, max speed 30 m/s, economical cruise 18 m/s,
    #            stall 14.5 m/s at 13 kg (= 15.3 m/s at 14.5 kg), ArduPilot QuadPlane
    "cruise_speed": 18.0,          # [M] m/s, VT240 economical cruise
    "max_airspeed": 30.0,          # [M] m/s, VT240 max speed. Plane mode lifts the nose above it (overspeed protection)
    "wing": {
        "span": 2.432,             # [M] m
        "area": 0.662,             # [M] m2 (with the part inside the fuselage)
        "mean_chord": 0.273,       # [M] m
        # one row per slice (average of left and right):
        # y, leading edge x, chord, z [M] m | mounting angle [M] deg | zero-lift angle to the chord [T] deg | cm [T]
        "sections": (
            (0.130, 0.100, 0.313, 0.072, 0.38, -4.48, -0.117),
            (0.200, 0.098, 0.309, 0.074, 0.65, -4.92, -0.135),
            (0.300, 0.096, 0.303, 0.074, 0.54, -5.04, -0.138),
            (0.500, 0.090, 0.291, 0.074, 0.50, -5.82, -0.160),
            (0.600, 0.086, 0.282, 0.075, 0.42, -5.82, -0.158),
            (0.700, 0.080, 0.272, 0.076, 0.69, -5.56, -0.155),
            (0.850, 0.070, 0.256, 0.079, 1.33, -5.97, -0.172),
            (1.000, 0.058, 0.238, 0.082, 2.16, -6.55, -0.195),
            (1.150, 0.041, 0.215, 0.084, 1.98, -5.67, -0.169),
            (1.190, 0.024, 0.195, 0.088, 0.63, -3.89, -0.130),
            (1.210, -0.027, 0.142, 0.094, -2.03, -5.33, -0.145)),
        "dihedral": 1.2,           # [M] deg
        "camber_factor": 0.9,      # [E] real air gives a bit less camber effect than the theory
        "cl_max": 1.55, "cl_min": -0.8,    # [M-fit] section peak. Whole-wing CL max 1.50 -> VT240 stall speed 14.5 m/s at
                                           #     13 kg = 15.3 m/s at 14.5 kg. (4.4: 1.5; 4.6: 1.55 because the rounded
                                           #     gradual stall peak sits a bit lower)
        "cd0": 0.014,              # [E] airfoil drag
        "oswald": 0.8,             # [E] span efficiency (lift-induced drag)
        # STAGE 4.6: GRADUAL STALL (all wing, tail and fin strips). Was: lift fell from CL max to the flat-plate value
        # within 1.5 deg -> violent wing drop. Real cambered airfoils (NACA 4412 / Clark-Y type) keep about 70-75 % of
        # CL max 6 deg past the stall angle (trailing-edge stall)
        "stall_width": 2.5,        # [TYPICAL] deg: how smoothly the flow separates around the stall angle (was 1.5)
        "post_stall_decay": 14.0,  # [TYPICAL] deg: after the stall, lift falls towards the flat-plate value this slowly
    },
    "tail": {                      # horizontal tail with the elevator
        "area": 0.1227, "span": 0.730, "x": -0.709, "z": 0.143,   # [M] x, z = quarter chord
        "zero_lift_line": 3.64,    # [M+T] deg, leading edge up (as drawn in the CAD model)
        "rigging": -3.5,           # [E] STAGE 4.3/4.4 (elevator about -0.7 deg at 18 m/s cruise): tail incidence change, deg (- = leading edge down). Set the real
                                   #     aircraft the same way, so the elevator is near 0 in cruise
        "cl_max": 1.0, "cd0": 0.014,       # [E]
        "downwash_factor": 0.9,    # [E] 1 = full theory: 2 CL / (pi AR)
    },
    "fins": {                      # area, x, z of the quarter chord [M]; lift slope per rad [E]
        "lower": (0.0317, -0.698, -0.130, 2.3), "upper": (0.0221, -0.641, 0.090, 2.3),
        "cl_max": 0.9, "cd0": 0.014,       # [E]
    },
    "fuselage": {"cm_alpha": 0.10, "cn_beta": -0.015,     # [E] per rad, the body makes the plane less stable
        # STAGE 4.6: effects the wing / fin strips miss. Standard aircraft axes (beta + = wind from the right), per rad
        # and per (r b / 2V). Without them: Cl_beta -0.019, Cn_r -0.029 -> spiral dive, bank doubled in 4 s
        "cl_beta": -0.09,          # [TYPICAL] roll away from a sideslip: shoulder-mounted wing on the fuselage + wing
                                   #     tip shape. Total with the strips -0.108; small UAVs -0.05 .. -0.13 (Aerosonde -0.13).
                                   #     Gives a spiral that doubles the bank in about 26 s (scripts/stability_modes.py)
        "cn_r": -0.05,             # [TYPICAL] yaw damping of the fuselage, tail boom, lift booms, motor pods and legs
                                   #     (side area far from the centre of mass). Small UAVs: total Cn_r -0.06 .. -0.12
    },
    "surfaces": {
        "joints": ("aileron_left", "aileron_right", "elevator", "rudder"),
        "aileron_span": (0.683, 1.159),    # [M] from, to (y, m)
        "max_angle": 25.0,         # joint limit in the model, deg
        "servo_speed": 300.0,      # [E] deg/s
        "servo_delay": 0.04,       # [E] s
        # [T+E] degrees of extra airfoil angle per degree of surface (aileron, elevator, rudder)
        "effect": (0.55, 0.37, 0.40),
    },
    "pusher": {
        "link": "prop_pusher",
        "pos": (-0.912, -0.002, 0.0),      # [M]
        "spin": 1,                 # [M] blade shape: + around the nose axis
        # STAGE 4.6: ELECTRIC MOTOR + PROPELLER. Throttle = battery voltage share (ESC). The motor speed comes from
        # torque balance: motor torque (voltage - back EMF) / R  =  propeller torque CP(J). Then thrust = CT(J) rho n^2 D^4.
        # So the motor speeds up when the propeller unloads at high airspeed (like a real one), thrust falls gently
        # with speed, and the top speed comes from the motor power. Motor off: the propeller windmills (small drag).
        # (Stage 4.4 had a fixed-rpm curve with j0 0.72: thrust fell 2.5 N per m/s at cruise and over-damped the phugoid)
        "battery_voltage": 46.6,   # [SPEC] V, VT240 12S battery in flight
        "static_thrust": 49.0,     # [E-fit] N at full throttle, standing still. Fitted so full throttle level flight = 30 m/s
        "static_rpm_share": 0.85,  # [TYPICAL] static rpm / no-load rpm (sets the motor Kv and resistance from static_thrust)
        "diameter": 0.513,         # [M] m
        "ct0": 0.10,               # [TYPICAL] static thrust coefficient of a 20-inch electric propeller (APC data)
        "cp0": 0.045,              # [TYPICAL] static power coefficient
        "j_zero_thrust": 0.85,     # [TYPICAL] advance ratio J = V / (n D) of zero thrust: cruise propeller, about 20x14
        "j_zero_power": 0.89,      # [TYPICAL] J where the propeller needs no power = where a free (motor off) propeller
                                   #     windmills. A bit above j_zero_thrust -> windmilling gives a small DRAG
        "torque_per_thrust": 0.02, # [E] m
        "time_constant": 0.10,     # [E] s
        "throttle_speed": 0.25,    # Page Up / Page Down: change per second (1 = full throttle)
    },
    "plane_control": {
        "max_bank": 35.0,          # joystick left/right at the edge, deg
        "max_pitch": 12.0,         # joystick up/down at the edge, deg from the cruise pitch
        "joystick_up_is_nose_up": True,    # False = like an aircraft stick (push forward = nose down)
        "max_alpha": None,         # stall protection lowers the nose above this angle of attack, deg.
                                   # None = stall angle - "stall_margin" (STAGE 4.4: cruise at 18 m/s needs a higher angle)
        "stall_margin": 2.5,       # deg
        "gain_speed": 22.0,        # m/s: the surface gains below were tuned at this speed (more movement when slower)
        "angle": (3.0, 2.5),       # roll, pitch: angle error -> rotation speed
        "rate": (0.10, 0.25, 0.80),        # roll, pitch, yaw: rotation speed error -> surface angle
        "int": (0.10, 0.50),       # roll, pitch
        "ff": (0.10, 0.08),        # roll, pitch
        "sideslip": 0.5,           # rudder against sideslip (a perfect sensor is assumed)
        # STAGE 4.6: turn coordination (was: 7-13 deg of sideslip when rolling into a turn, rudder hitting its stops)
        "bank_rate": 15.0,         # [TYPICAL] deg/s: the bank target moves at most this fast (was 60). Normal roll-in of a
                                   #     light aircraft is 10-20 deg/s. Faster needs more yaw than the small rudder can
                                   #     give at 18 m/s (full rudder about 1.65 N m) -> the plane skids
        "ari": 0.80,               # [E] aileron-to-rudder mix: rudder (rad) per roll rate command (rad/s) at gain_speed.
                                   #     The rudder moves WITH the roll and cancels the adverse yaw of the wing.
                                   #     From the model: Cn_p -0.17 / rudder power 0.012 per rad -> about 1 rad per rad/s
        "yaw_ff": 0.36,            # [E] rudder (rad) per turn yaw rate (rad/s) at gain_speed: holds the turn against the
                                   #     yaw damping (Cn_r) without a skid. From the model: about 7 deg at 30 deg bank, 18 m/s
        "sideslip_int": 0.5,       # 1/s: slowly removes any sideslip that is left (like ArduPilot YAW2SRV_INT)
        "rudder_key": 10.0,        # Q / E, deg
        # STAGE 4.3: joystick up/down centred = HOLD ALTITUDE (height -> climb speed -> pitch)
        "alt_hold": {"pos": 0.4, "max_climb": 3.0, "vel": 0.6, "int": 0.15, "max_int": 4.0},
        # STAGE 4.7: TECS-style throttle (like ArduPilot TECS in FBWB / CRUISE). The throttle holds the SPEED TARGET:
        # it sets the total energy rate (speeding up + climbing), the pitch loop shares it between speed and height.
        # Page Up / Page Down move the speed target. In a turn the drag grows with the load factor n^2 -> more throttle
        "tecs": {
            "enabled": True,       # False = Page Up / Page Down move the throttle by hand (Stage 4.6)
            "min_speed": None,     # m/s, lowest speed target. None = "full_plane_speed" (17)
            "max_speed": 30.0,     # m/s, highest speed target (VT240 max speed)
            "speed_rate": 2.0,     # m/s per s while Page Up / Page Down is held
            "speed_gain": 0.3,     # 1/s: speed error -> wanted acceleration
            "max_accel": 1.0,      # m/s2
            "parasite_share": 0.5, # [E] share of the drag that grows with V^2 at cruise (best lift/drag near 18 m/s
                                   #     -> parasite and induced drag about equal). The rest grows with n^2 / V^2
            "damp": 0.5,           # energy rate error -> extra thrust (x m g / V)
            "int": 0.3,            # 1/s, integrator of the energy rate error (fixes the drag guess)
            "max_int": 15.0,       # N
            "accel_filter": 0.3,   # s, smoothing of the measured acceleration
            "slew": 1.0,           # throttle change per second at most (ArduPilot THR_SLEWRATE 100 %/s)
        },
    },
    # ---------- STAGE 4.7: PROTECTIONS (like ArduPilot QuadPlane). Button "PROTECTIONS ON/OFF" switches ALL of them:
    # bank limit, stall prevention, stall (angle of attack) protection, overspeed protection, Q-ASSIST
    "protections": {
        "enabled": True,
        "max_bank_off": 70.0,      # deg: joystick at the edge when protections are OFF (ON: plane_control max_bank 35)
        # STALL PREVENTION (ArduPilot STALL_PREVENTION): in a turn the stall speed grows to Vs x sqrt(n), n = 1 / cos(bank).
        # The bank is limited so that this stays below the airspeed:  n max = (V / (factor x Vs))^2
        "stall_prevention": True,
        "stall_speed_factor": 1.05,    # 5 % margin above the 1-g stall speed
        # Q-ASSIST (ArduPilot Q_ASSIST_SPEED / Q_ASSIST_ANGLE / Q_ASSIST_DELAY): in PLANE mode the lift motors spin up and
        # hold the drone up and level when it is too slow or its attitude is far from the autopilot target
        "q_assist": {
            "enabled": True,
            "speed": 16.0,         # m/s: below this. The user asked "about 15": the stall at 14.5 kg is 15.3 m/s and
                                   #     ArduPilot wants Q_ASSIST_SPEED above the stall, so 16
            "angle": 30.0,         # deg: roll or pitch error bigger than this
            "delay": 0.5,          # s: the condition must last this long
            "min_time": 2.0,       # s: assist lasts at least this long
            "exit_time": 1.0,      # s: fast enough (above full_plane_speed) and level this long -> hand back
            "fade_time": 1.5,      # s: lift motors slow down to zero, then plane flight alone
        },
    },
    # temporary test start. The tallest building is 148.3 m, so 150 m is NOT safe
    "launch": {"position": (-400.0, 5.4, 200.0), "heading": 0.0},

    # ---------- STAGE 3: transition between HOVER and PLANE (buttons HOVER / TRANSITION / PLANE)
    "transition": {
        "stall_speed": None,       # m/s. None = the value calculated from the wing (printed in the Console)
        "blend_start": None,       # m/s: the wing starts to help. None = 0.6 x stall speed
        "full_plane_speed": 17.0,  # [E] m/s: lift motors may stop only above this airspeed (stall 15.3 m/s + margin).
                                   #     None = 1.2 x stall speed (at most cruise - 1)
        "altitude": 160.0,         # TRANSITION climbs to this height first (the tallest building is 148.3 m)
        "min_alt": 30.0,           # PLANE button in hover: climbs to this height first if lower
        "climb_speed": 4.0,        # m/s, automatic climb
        "throttle": 1.0,           # pusher throttle while speeding up (1 = full)
        "throttle_rate": 0.5,      # how fast the pusher throttle rises, per second
        "lift_off_share": 0.25,    # lift motors stop when they carry less than this part of the weight
        "fade_time": 1.5,          # s, lift motors slow down smoothly to zero
        "timeout": 40.0,           # s: speeding up takes longer -> message on the panel
    },

    # ---------- STAGE 4.8: AUTONOMOUS MISSIONS (like ArduPilot QuadPlane AUTO). Missions are missions/*.json
    "mission": {
        "folder": os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.expanduser("~/drone_project")), "missions"),
        "max_bank": 30.0,          # deg: the most bank the navigation asks for (the plane limit 35 + stall prevention stay)
        "l1_period": 15.0,         # s, L1 guidance (ArduPilot NAVL1_PERIOD; smaller = tighter, more twitchy)
        "l1_damping": 0.75,        # ArduPilot NAVL1_DAMPING
        "accept_radius": 30.0,     # m: a waypoint counts as reached this close (or at the turn-ahead point)
        "back_distance": 130.0,    # m from home: start the back-transition (it slows from 18 to 9 m/s, then brakes)
        "home_speed": 5.0,         # m/s, hover flight to the home point after the back-transition
        "land_speed": (2.0, 0.8),  # m/s down: above 10 m / last 10 m
        "clearance": (20.0, 40.0), # m: vertical / horizontal distance to a building that START MISSION wants
        "trail_every": 0.5,        # s: the flown path (trail) in the 3D view gets a point this often
    },

    # ---------- STAGE 4: flight data log (a CSV file for every Play)
    "flight_log": {
        "enabled": True,
        "rate_hz": 20.0,           # rows per second of simulation time
        # <project folder>/logs. DRONE_PROJECT_ROOT is set by start.sh (scripts/config.sh) and scripts/paths.py
        "folder": os.path.join(os.environ.get("DRONE_PROJECT_ROOT", os.path.expanduser("~/drone_project")), "logs"),
    },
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
    import json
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
    # TOUCH = CRASH (2026-12-08): PhysX contact reports on every drone body. Any contact counts as a crash, except a
    # soft "support" contact from below (landing / standing: normal within ~45 deg of vertical, slower than this)
    CONTACT_SOFT_SPEED = 3.0         # m/s
    CONTACT_BUMP_SPEED = 1.0         # m/s: slower than this, any contact is a soft bump (resting on the gear), no crash
    PANEL_WING_SPEED = 10.0          # m/s: below this (and not in plane flight) the panel hides STALL and the angle of attack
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
    PANEL_W, PANEL_H, PANEL_H_OPEN = 330, 733, 867     # STAGE 4.7: +57 px (protections), 4.8: +99 px (missions)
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
    # A force model has: reset() and wrench(v_body, om) -> ([(force_body, point_body), ...], torque_body).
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
            self.across = np.zeros(4)        # STAGE 4.4: sin^2 of the blade angle to the boom (1 = across, 0 = parked)

        def start_hover(self):
            self.cmd, self.thrust = self.trim.copy(), self.trim.copy()

        def mix(self, total, torque):
            """Total thrust + torque -> 4 thrusts inside 0..max. Priority: roll/pitch, then thrust, then yaw."""
            one = self.inv[:, 0]
            rp = self.inv[:, 1] * torque[0] + self.inv[:, 2] * torque[1]
            yaw = self.inv[:, 3] * torque[2]
            yaw = yaw * min(1.0, CFG["max_yaw_thrust"] / max(float(np.max(np.abs(yaw))), 1e-9))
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

        def wrench(self, v_body, om):
            forces = [(np.array([0.0, 0.0, f]), q) for f, q in zip(self.thrust, self.pos)]
            return forces, np.array([0.0, 0.0, float(np.sum(-self.spin * self.k * self.thrust))])

    class AirDrag:
        """Body drag (grows with speed squared, at the centre of mass) + drag of the 4 spinning lift propellers.
        PAYLOADS (add_payload): each one has its own drag at its own position (a high mast also gives a pitch torque)."""

        def __init__(self, motors, com, extra=()):
            self.motors, self.com = motors, com
            self.cda = np.array(CFG["body_cda"], float)
            self.extra = [(np.asarray(cda, float), np.asarray(pos, float)) for cda, pos in extra]   # (CdA xyz, position)

        def reset(self):
            pass

        def wrench(self, v_body, om):
            body = -0.5 * CFG["air_density"] * self.cda * float(np.linalg.norm(v_body)) * v_body
            flat = np.array([v_body[0], v_body[1], 0.0])
            spin = np.sqrt(np.maximum(self.motors.thrust, 0.0) / self.motors.hover)    # propeller speed, 1 = hover
            forces = [(-CFG["rotor_drag"] * w * flat, q) for w, q in zip(spin, self.motors.pos)]
            # STAGE 4.4: a stopped propeller across the airflow has more drag than a parked one
            stop = np.clip(1.0 - 5.0 * spin, 0.0, 1.0)
            k = 0.5 * CFG["air_density"] * CFG["prop_parking"]["unparked_cda"] * float(np.linalg.norm(flat))
            forces += [(-k * c * s * flat, q) for c, s, q in zip(self.motors.across, stop, self.motors.pos)]
            k2 = 0.5 * CFG["air_density"] * CFG["prop_parking"]["parked_cda"] * float(np.linalg.norm(flat))
            forces += [(-k2 * s * flat, q) for s, q in zip(stop, self.motors.pos)]      # STAGE 4.6
            for cda, q in self.extra:                                                   # PAYLOADS
                v = v_body + np.cross(om, q - self.com)          # air speed at the payload
                forces.append((-0.5 * CFG["air_density"] * cda * float(np.linalg.norm(v)) * v, q))
            return [(body, self.com)] + forces, np.zeros(3)

    class Pusher:
        """Rear propeller: thrust falls with airspeed. Throttle 0..1 with a motor delay."""

        def __init__(self):
            self.c = CFG["pusher"]
            self.pos = np.array(self.c["pos"])
            self._k = self.motor()
            self.reset()

        def reset(self):
            self.throttle = self.power = self.thrust = self.rev = 0.0

        def motor(self):
            """Motor constants from the static thrust: Kv (rad/s per V) and resistance (ohm), plus the prop constants."""
            c, rho, D = self.c, CFG["air_density"], self.c["diameter"]
            n_s = math.sqrt(c["static_thrust"] / (c["ct0"] * rho * D ** 4))         # rev/s at full throttle, static
            kq = c["cp0"] * rho * D ** 5 / (2 * math.pi)                           # prop torque = kq (n^2 - u^2)
            kv = 2 * math.pi * n_s / (c["static_rpm_share"] * c["battery_voltage"])
            res = (1 - c["static_rpm_share"]) * c["battery_voltage"] / (kq * n_s * n_s * kv)
            return kv, res, kq

        def rev_at(self, power, speed):
            """Propeller rev/s at this throttle (0..1, after the motor delay) and forward airspeed."""
            c, D = self.c, self.c["diameter"]
            kv, res, kq = self._k
            V = max(speed, 0.0)
            u = V / (D * c["j_zero_power"])          # free (windmilling) propeller speed
            a = max(power, 0.0) * c["battery_voltage"] / (res * kv)
            b = 2 * math.pi / (res * kv * kv)
            n = (-b + math.sqrt(b * b + 4 * kq * (a + kq * u * u))) / (2 * kq)
            return max(n, u)                         # the ESC does not brake: never slower than windmilling

        def thrust_at(self, power, speed):
            """Thrust in N at this throttle (0..1, after the motor delay) and forward airspeed. Negative = windmill drag."""
            c, D, V = self.c, self.c["diameter"], max(speed, 0.0)
            n = self.rev_at(power, V)
            return c["ct0"] * CFG["air_density"] * D ** 4 * (n * n - (V / (D * c["j_zero_thrust"])) ** 2)

        def throttle_for(self, thrust, speed):
            lo, hi = 0.0, 1.0
            if self.thrust_at(0.0, speed) >= thrust:
                return 0.0
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if self.thrust_at(mid, speed) < thrust else (lo, mid)
            return hi

        def update(self, dt):
            self.power += (self.throttle - self.power) * (1 - math.exp(-dt / self.c["time_constant"]))

        def wrench(self, v_body, om):
            self.thrust = self.thrust_at(self.power, float(v_body[0]))
            return ([(np.array([self.thrust, 0.0, 0.0]), self.pos)],
                    np.array([-self.c["spin"] * self.c["torque_per_thrust"] * self.thrust, 0.0, 0.0]))

    class Servos:
        """Real angles of aileron L, aileron R, elevator, rudder (radians). + = trailing edge down (rudder: right)."""

        def __init__(self):
            self.max = math.radians(CFG["surfaces"]["max_angle"])
            self.reset()

        def reset(self):
            self.cmd, self.angle = np.zeros(4), np.zeros(4)

        def update(self, dt):
            c = CFG["surfaces"]
            self.cmd = np.clip(self.cmd, -self.max, self.max)
            step = (self.cmd - self.angle) * (1 - math.exp(-dt / c["servo_delay"]))
            lim = math.radians(c["servo_speed"]) * dt
            self.angle = self.angle + np.clip(step, -lim, lim)

    class Aero:
        """Lift, drag and torque of the wing, tail and fins, calculated for small strips.
        Each strip uses its own airspeed (with the rotation of the drone), so damping, roll from
        the ailerons and tip stall come from the physics. After the stall it becomes a flat plate."""

        def __init__(self, servos, com):
            self.servos, self.com = servos, com
            w, t, f, sf = CFG["wing"], CFG["tail"], CFG["fins"], CFG["surfaces"]
            self.S, self.b, self.mac = w["area"], w["span"], w["mean_chord"]
            self.ar = self.b ** 2 / self.S

            def slope(ar):                       # lift per radian of a wing with this aspect ratio
                return 2 * math.pi * ar / (2 + math.sqrt(4 + ar * ar))

            rows = []       # r, n, area, chord, zero-lift line, cm, slope, cl_max, cl_min, cd0, k, control, effect, sign
            q, half, n = np.array(w["sections"], float), w["span"] / 2, 12
            edge = half * np.sin(np.linspace(0, math.pi / 2, n + 1))      # smaller strips near the tip
            dih = math.radians(w["dihedral"])
            a0, a1 = sf["aileron_span"]
            for i in range(n):
                y0, y1 = edge[i], edge[i + 1]
                y = 0.5 * (y0 + y1)
                le, ch, z, inc, zl, cm = (float(np.interp(y, q[:, 0], q[:, j])) for j in range(1, 7))
                part = max(0.0, min(y1, a1) - max(y0, a0)) / (y1 - y0)    # part of the strip with an aileron
                for side, ctl in ((1.0, 0), (-1.0, 1)):
                    rows.append(((le - 0.25 * ch, side * y, z), (0.0, -side * math.sin(dih), math.cos(dih)),
                                 ch * (y1 - y0), ch, math.radians(inc - w["camber_factor"] * zl),
                                 w["camber_factor"] * cm, slope(self.ar), w["cl_max"], w["cl_min"], w["cd0"],
                                 1 / (math.pi * self.ar * w["oswald"]), ctl, part * sf["effect"][0]))
            self.nw = len(rows)
            ar_t = t["span"] ** 2 / t["area"]
            for side in (1.0, -1.0):
                rows.append(((t["x"], side * t["span"] / 4, t["z"]), (0.0, 0.0, 1.0), t["area"] / 2,
                             t["area"] / t["span"], math.radians(t["zero_lift_line"] + t.get("rigging", 0.0)), 0.0, slope(ar_t),
                             t["cl_max"], -t["cl_max"], t["cd0"], 1 / (math.pi * ar_t * 0.8), 2, sf["effect"][1]))
            self.nt = len(rows)
            for name, eff in (("lower", sf["effect"][2]), ("upper", 0.0)):
                ar, x, z, a = f[name]
                rows.append(((x, 0.0, z), (0.0, 1.0, 0.0), ar, 0.2, 0.0, 0.0, a, f["cl_max"], -f["cl_max"],
                             f["cd0"], 0.2, 3, eff))
            cols = list(zip(*rows))
            self.r, self.n = np.array(cols[0]), np.array(cols[1])
            (self.area, self.ch, self.zl, self.cm, self.a, self.clmax, self.clmin,
             self.cd0, self.k) = (np.array(c, float) for c in cols[2:11])
            self.ctl, self.eff = np.array(cols[11], int), np.array(cols[12], float)
            # centre of the smooth stall, placed so that the lift peak is exactly cl_max / cl_min
            # STAGE 4.6: gradual stall. The stall centre is placed so that the lift PEAK is exactly cl_max / cl_min
            self.width = math.radians(w["stall_width"]) / 4.4     # separation 10-90 % within stall_width
            self.decay = math.radians(w["post_stall_decay"])
            self.round = self.a * math.radians(w["stall_width"]) / 4.0   # rounding of the lift peak (CL units)
            self.hi, self.pk_hi = self.edge(self.clmax, self.zl, self.a, self.round)
            self.lo, self.pk_lo = (-x for x in self.edge(-self.clmin, -self.zl, self.a, self.round))
            fix = self.S / self.area[:self.nw].sum()     # strips must add up to the measured area
            self.area[:self.nw] *= fix
            self.reset()

        def reset(self):
            self.stall = self.cl = 0.0

        def post(self, e, geo, edge, top, side):
            """Lift after the stall on one side (side +1 = high angle, -1 = negative angle): 'top' up to the stall angle,
            then it falls slowly (post_stall_decay) towards the flat-plate value."""
            plate = CFG["plate_drag"] * np.sin(geo) * np.cos(geo)
            return plate + (top - plate) * np.exp(-np.maximum(0.0, side * (e - edge)) / self.decay)

        def curve(self, lin, e, geo, i, hi, lo):
            """CL = smooth minimum of the attached-flow line and the post-stall lift (both sides). The curve only bends
            DOWN before the peak, like a real airfoil."""
            k = self.round[i]
            up = self.post(e, geo, hi, self.a[i] * hi, 1.0)
            down = self.post(e, geo, lo, self.a[i] * lo, -1.0)
            m = np.minimum(lin, up)
            cl = m - k * np.log1p(np.exp(-np.abs(lin - up) / k))                     # smooth min(lin, up)
            mx = np.maximum(cl, down)
            return mx + k * np.log1p(np.exp(-np.abs(cl - down) / k))                 # smooth max(., down)

        def edge(self, peak, zl, a, k):
            """Stall angle (rad of airfoil angle) for each strip, so that the highest lift is exactly 'peak'."""
            e = np.linspace(0.0, 0.8, 800)[:, None]
            lo, hi = peak / a, peak / a + 0.25
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                up = self.post(e, e - zl, mid, a * mid, 1.0)
                lin = a * e
                cl = np.minimum(lin, up) - k * np.log1p(np.exp(-np.abs(lin - up) / k))
                big = cl.max(0) > peak
                lo, hi = np.where(big, lo, mid), np.where(big, mid, hi)
            return 0.5 * (lo + hi), e[cl.argmax(0), 0]          # stall edge, angle of the lift peak

        def strips(self, i, vc, vn, shift):
            """Forces along x and along the normal, for the strips i. shift = extra angle (downwash)."""
            v2 = vc * vc + vn * vn
            geo = np.arctan2(-vn, vc)
            e = geo + self.zl[i] + shift[i]
            width = self.width
            hi, lo = self.hi[i], self.lo[i]
            ph, pl = self.pk_hi[i] + width, self.pk_lo[i] - width      # separation grows past the lift peak
            sg = 1 / (1 + np.exp(-np.clip((e - ph) / width, -50, 50))) + 1 / (1 + np.exp(np.clip((e - pl) / width, -50, 50)))
            sg = np.minimum(sg, 1.0)                     # 0 = normal flow, 1 = stalled (drag, nose-down torque, panel)
            lin = self.a[i] * e
            sn, cs = np.sin(geo), np.cos(geo)
            plate = CFG["plate_drag"]
            cl = self.curve(lin, e, geo, i, hi, lo)
            cd = self.cd0[i] + (1 - sg) * self.k[i] * lin * lin + sg * plate * sn * sn
            q = 0.5 * CFG["air_density"] * v2 * self.area[i]
            v = np.sqrt(np.maximum(v2, 1e-9))
            fx = q * (-cl * vn - cd * vc) / v            # lift is at 90 deg to the local airflow
            fn = q * (cl * vc - cd * vn) / v
            # nose-down torque of the airfoil. STAGE 4.6: after the stall the camber torque stays and the centre of
            # pressure moves back towards half chord -> MORE nose-down (real airfoils: the nose drops at the stall).
            # Before 4.6 the camber torque faded out with the stall, so the nose tended to RISE
            cmq = q * self.ch[i] * (self.cm[i] - sg * 0.25 * plate * sn)
            return fx, fn, cmq, cl, sg

        def compute(self, v_body, om, surf):
            v = v_body + np.cross(om, self.r - self.com)
            vc, vn = v[:, 0], np.einsum("ij,ij->i", v, self.n)
            shift = self.eff * np.asarray(surf)[self.ctl]
            fx, fn, cmq = np.zeros(len(vc)), np.zeros(len(vc)), np.zeros(len(vc))
            w = slice(0, self.nw)
            fx[w], fn[w], cmq[w], cl, sg = self.strips(w, vc[w], vn[w], shift)
            aw = self.area[w] / self.S
            cl_w, stall = float(cl @ aw), float(sg @ aw)
            if v_body[0] > 2.0:                          # the wing turns the air at the tail downwards
                shift[self.nw:self.nt] -= CFG["tail"]["downwash_factor"] * 2 * cl_w / (math.pi * self.ar)
            o = slice(self.nw, len(vc))
            fx[o], fn[o], cmq[o], _, _ = self.strips(o, vc[o], vn[o], shift)
            F = fn[:, None] * self.n
            F[:, 0] += fx
            # fuselage: unstable torque, only in forward flight
            tq, sp = np.array([0.0, float(-cmq.sum()), 0.0]), float(np.linalg.norm(v_body))
            if v_body[0] > 2.0:
                q = 0.5 * CFG["air_density"] * sp * float(v_body[0]) * self.S
                c = CFG["fuselage"]
                tq[1] += q * self.mac * c["cm_alpha"] * float(v_body[2]) / sp        # nose up for +alpha
                tq[2] += q * self.b * c["cn_beta"] * float(v_body[1]) / sp
                # STAGE 4.6: roll from sideslip and yaw damping the strips miss. Faded in from 8 to 12 m/s, so hover
                # and the start of the transition are not changed
                fade = min(1.0, max(0.0, (float(v_body[0]) - 8.0) / 4.0))
                tq[0] += fade * q * self.b * c["cl_beta"] * (-float(v_body[1]) / sp)
                tq[2] += fade * q * self.b * c["cn_r"] * float(om[2]) * self.b / (2 * sp)
            return F, tq, cl_w, stall

        def wrench(self, v_body, om):
            F, tq, self.cl, self.stall = self.compute(v_body, om, self.servos.angle)
            return list(zip(F, self.r)), tq

    def find_trim(models, aero, pusher, com, mass, speed):
        """Level flight at this speed: angle of attack, elevator angle, pusher thrust. Also the static margin."""
        drag = [m for m in models if isinstance(m, AirDrag)][0]

        def left(x):
            al, de, T = x
            v = np.array([speed * math.cos(al), 0.0, -speed * math.sin(al)])
            F, tq, _, _ = aero.compute(v, np.zeros(3), np.array([0.0, 0.0, de, 0.0]))
            f = F.sum(0) + np.array([T, 0, 0]) + mass * G * np.array([-math.sin(al), 0, -math.cos(al)])
            m = tq + np.cross(aero.r - com, F).sum(0) + np.cross(pusher.pos - com, [T, 0, 0])
            for a, b in drag.wrench(v, np.zeros(3))[0]:
                f, m = f + a, m + np.cross(b - com, a)
            return np.array([f[0], f[2], m[1]])

        def jac(x):
            h = (1e-5, 1e-5, 1e-3)
            return np.column_stack([(left(x + d) - left(x - d)) / (2 * np.max(d)) for d in np.diag(h)])

        x = np.array([0.03, -0.05, 15.0])
        for _ in range(30):
            x = x - np.linalg.solve(jac(x), left(x))
        if np.abs(left(x)).max() > 1e-3 or abs(x[1]) > math.radians(20):
            raise ValueError("no level flight at cruise_speed: check the wing, tail and centre of mass")
        J = jac(x)
        return dict(alpha=float(x[0]), elevator=float(x[1]), thrust=float(x[2]), throttle=pusher.throttle_for(x[2], speed),
                    margin=float(J[2, 0] / J[1, 0] / aero.mac))

    # ======================= CONTROLLERS =======================
    # A controller has: reset(), start(state), update(state, pilot, dt). It only sets actuator commands.
    # TransitionController (STAGE 3) uses HOVER and PLANE together and blends them by airspeed.
    class HoverController:
        """Joystick = speed, reached by tilting. Altitude PID + attitude PID -> motor mixer."""

        def __init__(self, motors, mass, inertia, pusher, servos):
            self.motors, self.m, self.J = motors, mass, inertia
            self.pusher, self.servos = pusher, servos
            self.limiter = None              # HOVER LIMITER: fn(target speed xy world, st) -> target (DroneSim.set_hover_limiter)
            self.reset()

        def reset(self):
            self.int_v = np.zeros(2)         # extra acceleration that balances the air drag
            self.a = np.zeros(2)             # smooth horizontal acceleration from TILT (world) = tilt command
            self.v_ref = None                # smooth speed command (world), limited in acceleration and jerk
            self.a_ref = np.zeros(2)
            self.push_force = 0.0            # N, wanted from the pusher
            self.att_cmd = None              # (roll, pitch) deg that the attitude controller is asked for
            self.hold_xy = self.hold_z = self.yaw = None
            self.yaw_rate = self.vz_cmd = self.int_z = self.t_low = 0.0
            self.int_att = np.zeros(3)
            self.was_vertical = self.landed = False
            self.mode = "HOVER"

        def start(self, st):
            self.reset()
            self.hold_xy, self.hold_z, self.yaw = st["p"][:2].copy(), float(st["p"][2]), st["yaw"]
            self.motors.start_hover()

        @staticmethod
        def shape(v, a, target, a_up, a_down, jerk, dt):
            """One axis: the speed command v goes to target with acceleration and jerk limits.
            It slows its acceleration in time, so it stops at the target without overshoot."""
            e = target - v
            lim = a_up if e > 0 else a_down
            want = math.copysign(min(lim, math.sqrt(2.0 * jerk * abs(e)), 2.0 * abs(e)), e)
            a += float(np.clip(want - a, -jerk * dt, jerk * dt))
            return v + a * dt, a

        def tilt_command(self, st, stick, dt):
            """STAGE 4.2. Joystick -> smooth speed command -> acceleration.
            Forward: pusher, body stays level. Backward, sideways and braking: small tilt."""
            p, v, c = st["p"], st["v"], CFG["hover"]
            yaw = st["yaw"]
            cy, sy = math.cos(yaw), math.sin(yaw)
            to_h = lambda w: np.array([cy * w[0] + sy * w[1], -sy * w[0] + cy * w[1]])   # world -> heading
            to_w = lambda h: np.array([cy * h[0] - sy * h[1], sy * h[0] + cy * h[1]])    # heading -> world
            if self.v_ref is None:           # start from the real speed (also after TRANSITION / PLANE)
                self.v_ref, self.a_ref = v[:2].copy(), np.zeros(2)
            if np.any(stick):
                self.hold_xy = None
                target = stick * CFG["max_speed"]
                side = abs(float(-sy * target[0] + cy * target[1]))
                target = target * min(1.0, CFG["max_side_speed"] / max(side, 1e-6))    # same direction, less speed
            else:                            # joystick released: brake smoothly, then hold the position
                k = CFG["pos_hold"]
                if self.hold_xy is None and np.linalg.norm(v[:2]) < 0.3 and np.linalg.norm(self.v_ref) < 0.05:
                    self.hold_xy = p[:2].copy()
                target = np.zeros(2)
                if self.hold_xy is not None:
                    target = k["pos"] * (self.hold_xy - p[:2])
                    target *= min(1.0, k["max_speed"] / max(float(np.linalg.norm(target)), 1e-6))
            if self.limiter is not None:     # e.g. modules/lidar_brake.py: less speed towards an obstacle
                target = np.asarray(self.limiter(target, st), float)
            # speed command in heading axes: forward speeds up with the pusher, the rest with tilt
            vh, ah, th = to_h(self.v_ref), to_h(self.a_ref), to_h(target)
            push = c["pusher_forward"]
            # forward axis, + direction = pusher (speed up forward or brake a backward motion), - direction = tilt
            out = [self.shape(vh[0], ah[0], th[0], c["accel"] if push else c["decel"], c["decel"], c["jerk"], dt),
                   self.shape(vh[1], ah[1], th[1], c["decel"], c["decel"], c["jerk"], dt)]
            self.v_ref, self.a_ref = to_w(np.array([out[0][0], out[1][0]])), to_w(np.array([out[0][1], out[1][1]]))

            # speed controller (heading axes): feed-forward + P + I (I balances the drag)
            e = to_h(self.v_ref - v[:2])
            a = to_h(self.a_ref) + c["vel"] * e + self.int_v
            g_dn, g_up, g_side = (G * math.tan(math.radians(c[n])) for n in ("max_nose_down", "max_nose_up", "max_roll"))
            if push:
                f_push = max(float(a[0]), 0.0) * self.m                       # N
                vx = float((st["R"].T @ v)[0])
                f_max = self.pusher.thrust_at(1.0, vx)
                tilt_f = min(float(a[0]), 0.0) + max(f_push - f_max, 0.0) / self.m      # only the rest is tilt
                self.push_force = min(f_push, f_max)
            else:
                tilt_f, self.push_force = float(a[0]), 0.0
            tilt = np.array([np.clip(tilt_f, -g_up, g_dn), np.clip(a[1], -g_side, g_side)])
            limited = abs(tilt[0] - tilt_f) > 1e-6 or abs(tilt[1] - a[1]) > 1e-6
            if not limited:                  # no build-up while the tilt is at its limit
                self.int_v = self.int_v + c["int"] * e * dt
                self.int_v *= min(1.0, 1.0 / max(float(np.linalg.norm(self.int_v)), 1e-6))
            if not np.any(stick) and self.hold_xy is None:
                self.int_v *= max(0.0, 1.0 - dt)          # braking: the drag is going away
            d = to_w(tilt) - self.a
            self.a = self.a + d * min(1.0, c["tilt_jerk"] * dt / max(float(np.linalg.norm(d)), 1e-9))
            if self.push_force > 0.01:
                self.pusher.throttle = self.pusher.throttle_for(self.push_force, vx)

        def update(self, st, pilot, dt, tilt=None, lift=0.0):
            """tilt (STAGE 3): fixed horizontal acceleration command instead of the joystick (sets the attitude).
            lift (STAGE 3): wing lift in N that already carries part of the weight."""
            p, v, R, om = st["p"], st["v"], st["R"], st["om"]
            up = pilot["climb"]
            self.pusher.throttle = 0.0       # tilt_command may turn the pusher on (forward). Surfaces stay in the middle
            self.servos.cmd = np.zeros(4)
            if R[2, 2] < 0.2 or st.get("touch"):     # more than 78 deg of tilt, or touched something: motors off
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
            total = max(self.m * (G + az) - lift, 0.0) / max(R[2, 2], 0.5)        # more thrust when tilted

            # ---- joystick -> target speed -> tilt, keys -> target yaw
            if tilt is None:
                self.tilt_command(st, pilot["stick"], dt)
            else:                            # STAGE 3: the transition sets the attitude
                self.int_v[:] = 0.0
                self.v_ref = None            # hover starts again from the real speed
                d = np.asarray(tilt, float) - self.a
                self.a = self.a + d * min(1.0, CFG["max_jerk"] * dt / max(float(np.linalg.norm(d)), 1e-9))
            dr = math.radians(CFG["yaw_accel"]) * dt
            step = float(np.clip(pilot["yaw"] * math.radians(CFG["yaw_rate"]) - self.yaw_rate, -dr, dr))
            self.yaw_rate += step
            yaw_acc = step / dt              # STAGE 4.2: planned yaw acceleration, given to the motors directly
            lag = wrap(self.yaw - st["yaw"])
            if abs(lag) < math.radians(25) or lag * self.yaw_rate < 0:
                self.yaw = wrap(self.yaw + self.yaw_rate * dt)
            zb = np.array([self.a[0], self.a[1], G])
            zb /= np.linalg.norm(zb)
            yb = np.cross(zb, [math.cos(self.yaw), math.sin(self.yaw), 0.0])
            yb /= np.linalg.norm(yb)
            Rd = np.column_stack([np.cross(yb, zb), yb, zb])
            self.att_cmd = (math.degrees(math.atan2(Rd[2, 1], Rd[2, 2])), math.degrees(math.asin(float(np.clip(Rd[2, 0], -1, 1)))))
            E = R.T @ Rd
            ang = math.acos(float(np.clip((np.trace(E) - 1) / 2, -1, 1)))
            vee = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
            err = vee * (ang / (2 * math.sin(ang)) if 1e-4 < ang < 3.1 else 0.5)

            # ---- attitude PID: angle -> rotation speed -> torque
            k = CFG["att_pid"]
            e_rate = np.array(k["angle"]) * err + R.T @ np.array([0.0, 0.0, self.yaw_rate]) - om
            if not self.motors.saturated:
                self.int_att = np.clip(self.int_att + np.array(k["int"]) * e_rate * dt, -1.0, 1.0)
            acc = np.array(k["rate"]) * e_rate + self.int_att + R.T @ np.array([0.0, 0.0, yaw_acc])
            self.motors.mix(total, self.J @ acc + np.cross(om, self.J @ om))

        def start_from_ground(self, st):
            self.landed, self.t_low = False, 0.0
            self.int_att[:], self.a[:], self.int_v[:] = 0.0, 0.0, 0.0
            self.v_ref, self.a_ref = None, np.zeros(2)
            self.int_z = self.vz_cmd = self.yaw_rate = 0.0
            self.hold_xy, self.hold_z, self.yaw = st["p"][:2].copy(), float(st["p"][2]), st["yaw"]

    class PlaneController:
        """Joystick = bank + pitch (autopilot holds the angles), Page Up / Down = speed target (TECS, STAGE 4.7).
        Lift motors are off, except for Q-ASSIST (STAGE 4.7)."""

        def __init__(self, motors, pusher, servos, trim, zero_lift):
            self.motors, self.pusher, self.servos, self.trim = motors, pusher, servos, trim
            self.zero_lift = zero_lift       # angle of attack with no lift
            self.max_alpha = math.radians(8.0)   # set from the wing after it is built (STAGE 4.4)
            # STAGE 4.7: set in prepare(): hover controller and wing model for Q-ASSIST, mass, speeds (m/s):
            # 1-g stall, the wing starts to help, lift motors may stop
            self.hover = self.aero = None
            self.m, self.v_stall, self.v_blend, self.v_full = 14.5, 15.3, 9.2, 17.0
            self.reset()

        def reset(self):
            self.mode, self.hold_z = "PLANE", None
            self.int = np.zeros(2)
            self.int_h = 0.0                 # STAGE 4.3: altitude hold integrator, rad of pitch
            self.int_b = 0.0                 # STAGE 4.6: sideslip integrator, rad of rudder
            self.att_cmd = None              # (bank, pitch) deg the autopilot is asked for (flight log)
            self.overspeed = False
            self.bank = self.pitch = 0.0
            self.protect = False
            # STAGE 4.7
            self.bank_limit = None           # deg, bank allowed now (35 or less with stall prevention)
            self.v_f = None                  # smoothed airspeed for stall prevention
            self.v_dem = None                # TECS speed target, m/s (None = cruise speed)
            self.v_prev, self.vdot, self.int_e = None, 0.0, 0.0
            self.q = None                    # Q-ASSIST state while it is on: dict(why, t, t_ok, fade)
            self.q_t = 0.0                   # how long the assist condition has been true, s

        def start(self, st):
            self.reset()
            self.motors.reset()
            self.pusher.throttle = self.pusher.power = self.trim["throttle"]
            self.servos.cmd = np.array([0.0, 0.0, self.trim["elevator"], 0.0])
            self.servos.angle = self.servos.cmd.copy()

        def update(self, st, pilot, dt, assist=True):
            """assist=False: called by the TRANSITION (it runs the lift motors itself)."""
            P = CFG["protections"]
            on = bool(P["enabled"])
            if st["hit"] or self.mode.startswith("CRASHED") or not (
                    assist and on and P["q_assist"]["enabled"] and self.hover is not None):
                if self.q is not None:
                    self.motors.off()
                self.q, self.q_t = None, 0.0
                if not self.mode.startswith("CRASHED"):
                    self.mode = "PLANE"
                return self.fly(st, pilot, dt, on)
            why, need = self.q_need(st, dt)
            if self.q is None and need:
                self.q_begin(st, why)
            if self.q is None:
                self.mode = "PLANE"
                return self.fly(st, pilot, dt, on)
            self.q_fly(st, pilot, dt, why)

        # ---------------- STAGE 4.7: Q-ASSIST
        def q_need(self, st, dt):
            """Returns (reason now or None, True when it has lasted 'delay' s). Like ArduPilot Q_ASSIST_SPEED /
            Q_ASSIST_ANGLE / Q_ASSIST_DELAY."""
            qa, R = CFG["protections"]["q_assist"], st["R"]
            V = float(np.linalg.norm(R.T @ st["v"]))
            why = None
            if V < qa["speed"]:
                why = f"slow {V:.1f} m/s"
            elif self.att_cmd is not None:
                roll = math.atan2(R[2, 1], R[2, 2])
                pitch = math.asin(float(np.clip(R[2, 0], -1, 1)))
                err = max(abs(wrap(math.radians(self.att_cmd[0]) - roll)), abs(math.radians(self.att_cmd[1]) - pitch))
                if err > math.radians(qa["angle"]):
                    why = f"attitude error {math.degrees(err):.0f} deg"
            self.q_t = self.q_t + dt if why else 0.0
            return why, self.q_t >= qa["delay"]

        def q_begin(self, st, why):
            """Lift motors start: the hover controller starts from this state (like TRANSITION coming back from PLANE)."""
            hv = self.hover
            hv.start_from_ground(st)
            hv.hold_xy, hv.mode = None, "HOVER"
            pitch = math.asin(float(np.clip(st["R"][2, 0], -1, 1)))
            hv.a = -G * math.tan(float(np.clip(pitch, -0.6, 0.6))) * np.array([math.cos(st["yaw"]), math.sin(st["yaw"])])
            self.q = dict(why=why, t=0.0, t_ok=0.0, fade=None)
            print(f"[DRONE] Q-ASSIST on: {why}")

        def q_fly(self, st, pilot, dt, why):
            """Plane autopilot (wings level, height hold, TECS speed) + lift motors that carry what the wing does not
            and hold the attitude. The same mix as the TRANSITION (STAGE 3)."""
            qa, q, hv, R = CFG["protections"]["q_assist"], self.q, self.hover, st["R"]
            calm = dict(pilot, stick=np.zeros(2), raw=(0.0, 0.0), climb=0.0, yaw=0.0, nav=None)
            if hv.hold_z is not None:
                self.hold_z = hv.hold_z      # plane and lift motors hold the same height
            self.fly(st, calm, dt, True, assist=True)
            if self.mode.startswith("CRASHED"):
                self.q = None
                return
            surf, thr = self.servos.cmd.copy(), self.pusher.throttle
            vb = R.T @ st["v"]
            V = float(vb[0])
            F = self.aero.compute(vb, st["om"], self.servos.angle)[0]
            lift = max(float((R @ F.sum(0))[2]), 0.0)
            w = float(np.clip((V - self.v_blend) / (self.v_full - self.v_blend), 0.0, 1.0))
            if R[2, 2] > 0.2:                # upright enough for the lift motors to help
                yaw = st["yaw"]
                # nose up by the cruise angle of attack only as far as the wing flies (w). Slow = level: a nose-up
                # tilt with the pusher off would push the drone backwards (air from behind)
                tilt = -G * math.tan(w * self.trim["alpha"]) * np.array([math.cos(yaw), math.sin(yaw)])
                hv.update(st, calm, dt, tilt=tilt, lift=lift)
                hv.mode = "HOVER"            # never keep a hover "crash": the plane part keeps flying
            else:                            # nearly upside down: lift thrust would push down. Surfaces only
                self.motors.off()
            self.servos.cmd = w * surf       # the surfaces do more as the air gets faster
            self.pusher.throttle = thr
            # hand back: fast enough and no reason left for exit_time s -> the lift motors fade out
            q["t"] += dt
            if q["fade"] is None:
                ok = why is None and V >= self.v_full and q["t"] >= qa["min_time"]
                q["t_ok"] = q["t_ok"] + dt if ok else 0.0
                if q["t_ok"] >= qa["exit_time"]:
                    q["fade"] = 0.0
            elif why is not None:            # trouble again: lift motors back to full
                q["fade"], q["t_ok"] = None, 0.0
            else:
                q["fade"] += dt
            k = 1.0 if q["fade"] is None else max(0.0, 1.0 - q["fade"] / qa["fade_time"])
            self.motors.cmd = self.motors.cmd * k
            self.mode = f"PLANE + Q-ASSIST ({q['why']})" if q["fade"] is None else f"PLANE + Q-ASSIST ENDING {100 * k:.0f}%"
            if k <= 0.0:
                self.motors.off()
                self.q, self.q_t, self.mode = None, 0.0, "PLANE"
                print(f"[DRONE] Q-ASSIST off after {q['t']:.1f} s: plane flight again")

        # ---------------- STAGE 4.7: TECS-style throttle
        def tecs(self, V, vz, hdot_dem, roll, climb, dt):
            """Throttle for the speed target. Total energy rate (m/s) = V x dV/dt / g + climb rate.
            thrust = drag guess (n^2 in turns) + m g / V x (wanted energy rate + damping) + integrator."""
            T = CFG["plane_control"]["tecs"]
            vmin = T["min_speed"] or self.v_full
            if self.v_dem is None:
                self.v_dem = CFG["cruise_speed"]
            self.v_dem = float(np.clip(self.v_dem + climb * T["speed_rate"] * dt, vmin, T["max_speed"]))
            if self.v_prev is None:
                self.v_prev = V
            self.vdot += ((V - self.v_prev) / dt - self.vdot) * min(1.0, dt / T["accel_filter"])
            self.v_prev = V
            vdot_dem = float(np.clip(T["speed_gain"] * (self.v_dem - V), -T["max_accel"], T["max_accel"]))
            e = V * (vdot_dem - self.vdot) / G + (hdot_dem - vz)          # energy rate error, m/s
            n2 = 1.0 / max(math.cos(min(abs(roll), 1.2)) ** 2, 0.13)      # load factor^2 of a level turn
            V0, s = CFG["cruise_speed"], T["parasite_share"]
            drag = self.trim["thrust"] * (s * (V / V0) ** 2 + (1.0 - s) * n2 * (V0 / V) ** 2)
            k = self.m * G / V
            thrust = drag + k * (V * vdot_dem / G + hdot_dem + T["damp"] * e) + self.int_e
            want = self.pusher.throttle_for(max(thrust, 0.0), V)
            if 0.0 < want < 1.0 or (want >= 1.0) == (e < 0):              # no wind-up at the throttle stops
                self.int_e = float(np.clip(self.int_e + T["int"] * k * e * dt, -T["max_int"], T["max_int"]))
            lim = T["slew"] * dt
            return float(np.clip(want, self.pusher.throttle - lim, self.pusher.throttle + lim))

        def fly(self, st, pilot, dt, on, assist=False):
            """The plane autopilot. on = protections ON. assist = Q-ASSIST is on (wings go level faster)."""
            self.motors.off()
            if st["hit"] or self.mode.startswith("CRASHED"):
                self.mode = "CRASHED - press Stop"
                self.pusher.throttle, self.servos.cmd = 0.0, np.zeros(4)
                return
            c, P, R, om = CFG["plane_control"], CFG["protections"], st["R"], st["om"]
            vb = R.T @ st["v"]
            V = max(float(np.linalg.norm(vb)), 5.0)
            alpha, beta = math.atan2(-vb[2], vb[0]), math.asin(float(np.clip(vb[1] / V, -1, 1)))
            roll = math.atan2(R[2, 1], R[2, 2])                         # + = right wing down
            pitch = math.asin(float(np.clip(R[2, 0], -1, 1)))           # + = nose up
            self.v_f = V if self.v_f is None else self.v_f + (V - self.v_f) * min(1.0, dt / 0.5)

            # ---- joystick -> target bank and pitch (smooth)
            sx, sy = pilot["raw"]
            sy = sy if c["joystick_up_is_nose_up"] else -sy
            nav = pilot.get("nav")           # STAGE 4.8: mission navigation: dict(bank rad, alt m, speed m/s)
            if nav is not None:
                sx = sy = 0.0
                self.hold_z, self.v_dem = float(nav["alt"]), float(nav["speed"])
            # STAGE 4.7: bank limit. ON: 35 deg, less when slow (stall prevention). OFF: the joystick goes to 70 deg
            mb = c["max_bank"] if on else max(c["max_bank"], P["max_bank_off"])
            lim_b = math.radians(mb)
            if on and P["stall_prevention"]:
                n_max = (self.v_f / (P["stall_speed_factor"] * self.v_stall)) ** 2
                lim_b = min(lim_b, math.acos(1.0 / n_max) if n_max > 1.0 else 0.0)
            self.bank_limit = math.degrees(lim_b)
            lim = math.radians(c["bank_rate"] * (3.0 if assist else 1.0)) * dt
            want_b = math.radians(mb) * sx if nav is None else float(nav["bank"])
            self.bank += float(np.clip(want_b - self.bank, -lim, lim))
            self.bank = float(np.clip(self.bank, -lim_b, lim_b))
            lim = math.radians(30.0) * dt
            self.pitch += float(np.clip(math.radians(c["max_pitch"]) * sy - self.pitch, -lim, lim))
            b = float(np.clip(roll, -1.0, 1.0))
            # STAGE 4.3: angle of attack that gives lift = weight at THIS speed and bank (less when faster)
            a_need = self.zero_lift + (self.trim["alpha"] - self.zero_lift) * (CFG["cruise_speed"] / V) ** 2 / math.cos(b)
            a_need = min(a_need, self.max_alpha)
            h, vz = float(st["p"][2]), float(st["v"][2])
            if abs(sy) < 0.02 and abs(self.pitch) < math.radians(0.5):   # joystick centred: hold the altitude
                k = c["alt_hold"]
                if self.hold_z is None:      # just released: keep the height it reaches when the climb stops
                    self.hold_z, self.int_h = h + 0.5 * vz, 0.0
                vz_des = float(np.clip(k["pos"] * (self.hold_z - h), -k["max_climb"], k["max_climb"]))
                lim_i = math.radians(k["max_int"])
                self.int_h = float(np.clip(self.int_h + k["int"] * (vz_des - vz) / V * dt, -lim_i, lim_i))
                gamma = math.asin(float(np.clip(vz_des / V, -0.3, 0.3)))
                want = a_need + gamma + k["vel"] * (vz_des - vz) / V + self.int_h
                hdot_dem = vz_des
            else:                            # joystick up / down: nose up / down from level flight
                self.hold_z = None
                want = a_need + self.pitch
                hdot_dem = vz                # TECS: the pilot sets the climb, throttle only holds the speed
            over = alpha - self.max_alpha
            self.protect = on and over > 0                              # STAGE 4.7: OFF with the protections
            if self.protect:                                            # stall protection
                want = min(want, pitch - 1.5 * over)
            fast = float(vb[0]) - CFG["max_airspeed"]                   # STAGE 4.4: overspeed protection
            self.overspeed = on and fast > 0
            if self.overspeed:
                want = max(want, pitch + 0.03 * fast)
            self.att_cmd = (math.degrees(self.bank), math.degrees(want))
            if c["tecs"]["enabled"]:                                    # STAGE 4.7
                self.pusher.throttle = self.tecs(V, vz, hdot_dem, roll, pilot["climb"], dt)
            else:
                self.pusher.throttle = float(np.clip(
                    self.pusher.throttle + pilot["climb"] * CFG["pusher"]["throttle_speed"] * dt, 0, 1))

            # ---- angles -> rotation speeds (+ the rotation of a clean turn)
            turn = R.T @ np.array([0.0, 0.0, -G * math.tan(b) / V])
            up = float(np.clip(c["angle"][1] * (want - pitch), -0.8, 0.8))
            w = np.array([float(np.clip(c["angle"][0] * wrap(self.bank - roll), -1.2, 1.2)) + turn[0],
                          -up * math.cos(b) + turn[1], turn[2]])
            e = w - om

            # ---- rotation speeds -> surfaces. Less movement at high speed: the air force grows with V^2
            k = c["gain_speed"] / V
            k2 = float(np.clip(k * k, 0.3, 2.5))
            if np.max(np.abs(self.servos.cmd)) < 0.98 * self.servos.max:
                self.int = np.clip(self.int + np.array(c["int"]) * e[:2] * dt, -0.25, 0.25)
            ail = k2 * (c["rate"][0] * e[0] + self.int[0]) + c["ff"][0] * k * w[0]
            ele = self.trim["elevator"] + k2 * (c["rate"][1] * e[1] + self.int[1]) + c["ff"][1] * k * w[1]
            if abs(self.servos.cmd[3]) < 0.98 * self.servos.max:
                self.int_b = float(np.clip(self.int_b + c["sideslip_int"] * beta * dt, -0.2, 0.2))
            rud = (-k2 * c["rate"][2] * e[2] - c["sideslip"] * beta - math.radians(c["rudder_key"]) * pilot["yaw"]
                   + c["ari"] * k * w[0] - c["yaw_ff"] * k * turn[2] - self.int_b)    # STAGE 4.6: coordination
            self.servos.cmd = np.clip([ail, -ail, ele, rud], -self.servos.max, self.servos.max)

    class TransitionController:
        """STAGE 3: transition between hover and plane flight (the pilot only presses HOVER / TRANSITION / PLANE).
        Forward: (climb) -> pusher on, the lift motors hold the height and the attitude while the wing takes
        over as the speed grows -> lift motors fade out -> PLANE.
        Back: pusher off, the lift motors spin up and hold the height while the drone slows down -> HOVER."""

        def __init__(self, hover, plane, motors, pusher, servos, aero, mass, trim, speeds):
            self.hover, self.plane = hover, plane
            self.motors, self.pusher, self.servos, self.aero = motors, pusher, servos, aero
            self.m, self.trim = mass, trim
            self.v0, self.v1 = speeds        # the wing starts to help / the lift motors can stop
            self.reset()

        def reset(self):
            self.phase, self.req, self.came_from, self.finished = None, "TRANSITION", "HOVER", None
            self.mode, self.t, self.t_lift, self.climb_to, self.thr = "TRANSITION", 0.0, 0.0, None, 0.0
            self.protect = False

        @property
        def hold_z(self):
            return self.climb_to if self.phase == "CLIMB" else self.hover.hold_z

        @property
        def att_cmd(self):
            return self.hover.att_cmd if self.phase not in (None, "CRASHED") else None

        def start(self, st):
            """Play pressed in TRANSITION: start like hover (on the ground), then climb and go forward."""
            self.reset()
            self.hover.start(st)

        def request(self, kind, came_from):
            """kind = the button: TRANSITION / PLANE / HOVER. came_from = the flight mode before it."""
            self.req, self.came_from, self.finished = kind, came_from, None

        def wing(self, st):
            """Blend 0..1 by airspeed, wing + tail lift (N, up), forward airspeed."""
            vb = st["R"].T @ st["v"]
            F = self.aero.compute(vb, st["om"], self.servos.angle)[0]
            lift = float((st["R"] @ F.sum(0))[2])
            V = float(vb[0])
            return float(np.clip((V - self.v0) / (self.v1 - self.v0), 0.0, 1.0)), max(lift, 0.0), V

        def begin(self, st):
            kind, c = self.req, CFG["transition"]
            self.req = None
            if self.came_from == "PLANE":    # the lift motors were off: hover control starts from this state
                hv = self.hover
                hv.start_from_ground(st)
                hv.hold_xy, hv.mode = None, "HOVER"
                pitch = math.asin(float(np.clip(st["R"][2, 0], -1, 1)))
                hv.a = -G * math.tan(pitch) * np.array([math.cos(st["yaw"]), math.sin(st["yaw"])])
                self.thr = self.pusher.throttle
            self.came_from = "TRANSITION"
            if kind == "HOVER":
                self.phase, self.t = "BACK", 0.0
            elif self.phase not in ("FORWARD", "FADE"):
                goal = c["altitude"] if kind == "TRANSITION" else c["min_alt"]
                if st["p"][2] < goal - 1.0:
                    self.phase, self.climb_to, self.t = "CLIMB", float(goal), 0.0
                else:
                    self.start_forward()

        def start_forward(self):
            self.phase, self.t, self.t_lift, self.climb_to = "FORWARD", 0.0, 0.0, None
            self.plane.reset()

        def crash(self, text):
            self.phase, self.mode = "CRASHED", text
            self.motors.off()
            self.pusher.throttle, self.servos.cmd = 0.0, np.zeros(4)

        def update(self, st, pilot, dt):
            if self.phase == "CRASHED":
                return self.crash(self.mode)
            if self.req is not None:
                self.begin(st)
            c, hv, pl = CFG["transition"], self.hover, self.plane
            self.t += dt
            if self.phase == "CLIMB":        # like hover: holds the position, Q / E still turn the nose
                vz = c["climb_speed"] * float(np.clip((self.climb_to - st["p"][2]) / 4.0, 0.2, 1.0))
                hv.update(st, dict(pilot, stick=np.zeros(2), climb=vz / CFG["climb_speed"]), dt)
                self.mode = f"TRANSITION: CLIMB TO {self.climb_to:.0f} m  (Q / E = heading)"
                if hv.mode.startswith("CRASHED"):
                    return self.crash(hv.mode)
                if st["p"][2] > self.climb_to - 0.5:
                    self.start_forward()
                return
            if st["hit"]:
                return self.crash("CRASHED - press Stop")

            w, lift, V = self.wing(st)
            yaw = st["yaw"]
            # the lift motors hold wings level and the nose up by the cruise angle of attack (as in plane flight)
            tilt = -G * math.tan(self.trim["alpha"]) * np.array([math.cos(yaw), math.sin(yaw)])
            calm = dict(pilot, stick=np.zeros(2), raw=(0.0, 0.0), climb=0.0, yaw=0.0)
            pl.update(dict(st, hit=False), calm, dt, assist=False)     # surfaces, as the plane autopilot wants them
            surf = self.servos.cmd.copy()
            hv.update(st, calm, dt, tilt=tilt, lift=lift)
            if hv.mode.startswith("CRASHED"):
                return self.crash(hv.mode)
            self.servos.cmd = w * surf       # the surfaces do more as the air gets faster
            share = float(self.motors.cmd.sum()) / (self.m * G)

            if self.phase == "FORWARD":
                self.thr = min(c["throttle"], self.thr + c["throttle_rate"] * dt)
                self.mode = f"TRANSITION: SPEEDING UP {V:.1f} / {self.v1:.1f} m/s, lift motors {100 * share:.0f}%"
                if self.t > c["timeout"]:
                    self.mode = f"TRANSITION: TOO SLOW ({V:.1f} m/s) - more pusher thrust needed"
                self.t_lift = self.t_lift + dt if V >= self.v1 and share < c["lift_off_share"] else 0.0
                if self.t_lift > 0.5:
                    self.phase, self.t = "FADE", 0.0
            elif self.phase == "FADE":
                if V < self.v1 - 0.5:        # STAGE 4.4: too slow for the wing alone: lift motors back on
                    self.phase, self.t, self.t_lift = "FORWARD", 0.0, 0.0
                    self.pusher.throttle = self.thr
                    return
                k = max(0.0, 1.0 - self.t / c["fade_time"])
                self.motors.cmd = self.motors.cmd * k
                self.mode = f"TRANSITION: LIFT MOTORS OFF {100 * k:.0f}%"
                if k <= 0.0:                 # plane flight: the pilot flies with the plane controls
                    self.motors.off()
                    pl.reset()
                    self.thr = self.trim["throttle"]
                    self.phase, self.finished = None, "PLANE"
            elif self.phase == "BACK":
                self.thr = 0.0
                self.mode = f"TRANSITION: SLOWING DOWN {V:.1f} m/s, lift motors {100 * share:.0f}%"
                if V < self.v0:              # hover: brakes to a stop and holds the position
                    hv.hold_xy = None
                    self.servos.cmd = np.zeros(4)
                    self.phase, self.finished = None, "HOVER"
            self.pusher.throttle = self.thr

    class MissionController:
        """STAGE 4.8: autonomous mission, like ArduPilot QuadPlane AUTO:
        TAKEOFF (VTOL, straight up to takeoff_alt) -> CLIMB (straight up to transition_alt, nose to waypoint 1) ->
        TRANSITION -> NAV (plane, L1 guidance through the waypoints, smooth turn-ahead) -> RETURN (plane, to home at
        return_alt) -> BACK_TRANSITION -> HOME (hover to the home point) -> LAND -> DONE.
        The plane part goes through PlaneController, so the bank limit, stall prevention and Q-ASSIST stay on."""

        PLANE_PHASES = ("NAV", "RETURN")

        def __init__(self, hover, plane, trans):
            self.hover, self.plane, self.trans = hover, plane, trans
            self.mission, self.name = None, ""
            self.reset()

        def reset(self):
            self.phase = "IDLE" if self.mission is None else "READY"
            self.mode = "MISSION: choose one and press START MISSION"
            self.home, self.wps, self.i, self.reached = None, [], 0, 0
            self.A = None                    # start of the leg that is flown now (x, y, z)
            self.A_alt = None                # altitude at the start of the leg (the target goes smoothly to the next one)
            self.xt = self.along = self.leg_len = self.wp_dist = self.eta = 0.0
            self.alt_target = float("nan")
            self.abort_req, self.t_home = False, 0.0

        def load(self, data, name):
            self.mission, self.name = data, name
            self.reset()

        # ---- what the panel and the log read (from the controller that flies now)
        def _act(self):
            if self.phase in self.PLANE_PHASES:
                return self.plane
            if self.phase in ("TRANSITION", "BACK_TRANSITION"):
                return self.trans
            return self.hover

        @property
        def hold_z(self):
            return self._act().hold_z

        @property
        def att_cmd(self):
            return self._act().att_cmd

        @property
        def protect(self):
            return getattr(self._act(), "protect", False)

        @property
        def overspeed(self):
            return getattr(self._act(), "overspeed", False)

        @property
        def q(self):
            return self.plane.q if self.phase in self.PLANE_PHASES else None

        @property
        def bank_limit(self):
            return self.plane.bank_limit if self.phase in self.PLANE_PHASES else None

        @property
        def v_dem(self):
            return self.plane.v_dem if self.phase in self.PLANE_PHASES else None

        def start(self, st):
            """Play pressed (or START MISSION in HOVER): home = here, VTOL take-off."""
            self.reset()
            self.hover.start(st)
            if self.mission is None:
                return
            self.home = np.array(st["p"], float)
            self.wps = [np.array(w, float) for w in self.mission["waypoints"]]
            self.phase = "TAKEOFF"
            print(f"[DRONE] MISSION '{self.name}': {len(self.wps)} waypoints, home ({self.home[0]:.0f}, {self.home[1]:.0f})")

        def abort(self):
            """ABORT (RETURN HOME)."""
            if self.phase in ("NAV",):
                self.start_leg("RETURN", self.plane_pos)
            elif self.phase in ("TAKEOFF", "CLIMB"):
                self.phase = "HOME"
            elif self.phase == "TRANSITION":
                self.abort_req = True        # finish the transition, then fly home
            else:
                return
            print(f"[DRONE] MISSION ABORT: returning home ({self.phase})")

        def crash(self, text):
            self.phase, self.mode = "CRASHED", f"MISSION CRASHED: {text} - press Stop"
            self.hover.motors.off()
            self.plane.pusher.throttle, self.plane.servos.cmd = 0.0, np.zeros(4)

        def target(self):
            """The point the leg goes to: waypoint i, or home at return_alt."""
            if self.phase == "RETURN":
                return np.array([self.home[0], self.home[1], self.mission.get("return_alt", 180.0)])
            return self.wps[self.i]

        def start_leg(self, phase, A, alt=None):
            self.phase, self.A = phase, np.array(A, float)
            self.A_alt = float(alt if alt is not None else A[2])

        def yaw_to(self, st, xy):
            err = wrap(math.atan2(xy[1] - st["p"][1], xy[0] - st["p"][0]) - st["yaw"])
            return float(np.clip(err / 0.35, -1.0, 1.0)), err

        def nav(self, st):
            """L1 guidance (ArduPilot AP_L1_Control): aim at the point L1 metres ahead on the leg; lateral
            acceleration 2 V^2 sin(eta) / L1 -> bank. Waypoint switch at the turn-ahead point of the next turn."""
            mc, p, v = CFG["mission"], st["p"], st["v"]
            B = self.target()
            A = self.A[:2]
            AB = B[:2] - A
            L = float(np.linalg.norm(AB))
            u = AB / L if L > 1.0 else (B[:2] - p[:2]) / max(float(np.linalg.norm(B[:2] - p[:2])), 1e-6)
            ap = p[:2] - A
            along, xt = float(ap @ u), float(u[0] * ap[1] - u[1] * ap[0])     # xt + = left of the leg
            V = max(float(np.linalg.norm(v[:2])), 5.0)
            L1 = max(mc["l1_period"] * mc["l1_damping"] * V / math.pi, 30.0)
            s = along + (math.sqrt(L1 * L1 - xt * xt) if abs(xt) < L1 else 0.0)
            to = A + u * s - p[:2]
            eta = wrap(math.atan2(to[1], to[0]) - math.atan2(v[1], v[0]))
            eta = float(np.clip(eta, -math.pi / 2, math.pi / 2))
            bank = -math.atan(2.0 * V * V * math.sin(eta) / L1 / G)          # target on the left -> bank left (-)
            bmax = math.radians(mc["max_bank"])
            bank = float(np.clip(bank, -bmax, bmax))
            self.xt, self.along, self.leg_len = xt, along, L
            self.wp_dist = float(np.linalg.norm(B[:2] - p[:2]))
            # altitude target: from the leg start to the waypoint, smoothly along the leg (ArduPilot does the same)
            k = float(np.clip(along / L, 0.0, 1.0)) if L > 1.0 else 1.0
            a0 = self.A_alt if self.A_alt is not None else float(B[2])
            self.alt_target = a0 + (float(B[2]) - a0) * k
            # remaining path for the ETA
            rest, prev = self.wp_dist, B
            if self.phase == "NAV":
                for w in self.wps[self.i + 1:]:
                    rest += float(np.linalg.norm(w[:2] - prev[:2]))
                    prev = w
                rest += float(np.linalg.norm(self.home[:2] - prev[:2]))
            self.eta = rest / max(V, 1.0)
            # waypoint reached? (turn-ahead: start the turn so the circle ends on the next leg)
            if self.phase == "NAV":
                nxt = self.wps[self.i + 1] if self.i + 1 < len(self.wps) else np.array([*self.home[:2], 0.0])
                d2 = nxt[:2] - B[:2]
                turn = abs(wrap(math.atan2(d2[1], d2[0]) - math.atan2(u[1], u[0]))) if np.linalg.norm(d2) > 1 else 0.0
                R = V * V / (G * math.tan(bmax))
                roll_in = V * mc["max_bank"] / CFG["plane_control"]["bank_rate"]     # m flown while the bank builds up (and back)
                ahead = min(R * math.tan(min(turn, math.pi / 2) / 2) + (roll_in if turn > 0.1 else 0.0), 0.45 * L)   # U-turns: like 90 deg
                if L - along < max(mc["accept_radius"], ahead) or along > L:
                    self.reached += 1
                    print(f"[DRONE] MISSION waypoint {self.i + 1}/{len(self.wps)} reached "
                          f"({self.wp_dist:.0f} m away, cross-track {xt:+.1f} m)")
                    if self.i + 1 < len(self.wps):
                        self.A, self.A_alt, self.i = B.copy(), float(B[2]), self.i + 1
                    else:
                        self.start_leg("RETURN", B)
            return dict(bank=bank, alt=self.alt_target, speed=float(self.mission.get("speed", CFG["cruise_speed"])))

        @property
        def plane_pos(self):
            return self._last_p if getattr(self, "_last_p", None) is not None else self.home

        def update(self, st, pilot, dt):
            mc, hv, tc, pl = CFG["mission"], self.hover, self.trans, self.plane
            p = st["p"]
            self._last_p = np.array(p, float)
            calm = dict(pilot, stick=np.zeros(2), raw=(0.0, 0.0), climb=0.0, yaw=0.0, nav=None)
            m = self.mission
            ph = self.phase
            if ph in ("IDLE", "READY"):
                hv.update(st, calm, dt)
                return
            if ph == "CRASHED":
                return self.crash(self.mode)
            if ph == "DONE":
                hv.update(st, dict(calm, climb=-1.0), dt)        # stays landed, motors off
                self.mode = f"MISSION '{self.name}' COMPLETE - landed at home"
                return
            if ph in ("TAKEOFF", "CLIMB"):
                goal = m.get("takeoff_alt", 40.0) if ph == "TAKEOFF" else m.get("transition_alt", 175.0)
                vz = CFG["transition"]["climb_speed"] * float(np.clip((goal - p[2]) / 4.0, 0.2, 1.0))
                yaw, err = self.yaw_to(st, self.wps[0][:2]) if ph == "CLIMB" else (0.0, 0.0)
                hv.update(st, dict(calm, climb=vz / CFG["climb_speed"] if p[2] < goal - 0.3 else 0.0, yaw=yaw), dt)
                if hv.mode.startswith("CRASHED"):
                    return self.crash(hv.mode)
                self.alt_target = goal
                self.mode = f"MISSION {ph}: {p[2]:.0f} / {goal:.0f} m" + (f", nose to WP 1 ({math.degrees(err):+.0f} deg)" if ph == "CLIMB" else "")
                if ph == "TAKEOFF" and p[2] > goal - 0.5:
                    self.phase = "CLIMB"
                elif ph == "CLIMB" and p[2] > goal - 0.5 and abs(err) < math.radians(5):
                    tc.reset()
                    tc.request("PLANE", "HOVER")             # straight into FORWARD at this height
                    self.phase = "TRANSITION"
                return
            if ph == "TRANSITION":
                tc.update(st, calm, dt)
                self.mode = "MISSION " + tc.mode
                if tc.phase == "CRASHED":
                    return self.crash(tc.mode)
                if tc.finished == "PLANE":
                    tc.finished = None
                    self.start_leg("RETURN" if self.abort_req else "NAV", p)      # altitude starts from here
                    pl.v_dem = float(m.get("speed", CFG["cruise_speed"]))
                return
            if ph in self.PLANE_PHASES:
                cmd = self.nav(st)
                pl.update(st, dict(calm, nav=cmd), dt)
                if pl.mode.startswith("CRASHED"):
                    return self.crash(pl.mode)
                q = "  Q-ASSIST" if pl.q is not None else ""
                if self.phase == "NAV":
                    self.mode = (f"MISSION NAV: WP {self.i + 1}/{len(self.wps)}  {self.wp_dist:.0f} m  "
                                 f"ETA {self.eta:.0f} s  xt {self.xt:+.1f} m{q}")
                else:
                    self.mode = f"MISSION RETURN: home {self.wp_dist:.0f} m  ETA {self.eta:.0f} s{q}"
                    d_home = float(np.linalg.norm(self.home[:2] - p[:2]))     # fresh (wp_dist may still be the last waypoint)
                    if d_home < mc["back_distance"] and pl.q is None:
                        tc.request("HOVER", "PLANE")
                        self.phase = "BACK_TRANSITION"
                return
            if ph == "BACK_TRANSITION":
                tc.update(st, calm, dt)
                self.mode = "MISSION BACK-" + tc.mode
                if tc.phase == "CRASHED":
                    return self.crash(tc.mode)
                if tc.finished == "HOVER":
                    tc.finished = None
                    hv.hold_xy, self.phase, self.t_home = None, "HOME", 0.0
                return
            d = self.home[:2] - p[:2]
            dist = float(np.linalg.norm(d))
            self.wp_dist, self.alt_target = dist, float(hv.hold_z if hv.hold_z is not None else p[2])
            if ph == "HOME":
                if dist > 3.0:
                    stick = d / dist * min(1.0, dist / 15.0) * mc["home_speed"] / CFG["max_speed"]
                    hv.update(st, dict(calm, stick=stick), dt)
                else:
                    hv.hold_xy = self.home[:2].copy()
                    hv.update(st, calm, dt)
                slow = float(np.linalg.norm(st["v"][:2])) < 0.3
                self.t_home = self.t_home + dt if dist < 1.0 and slow else 0.0
                self.mode = f"MISSION HOME: {dist:.1f} m to the home point"
                if self.t_home > 1.5:
                    self.phase = "LAND"
            elif ph == "LAND":
                hv.hold_xy = self.home[:2].copy()
                h = float(p[2] - self.home[2])
                fast, slow_ = mc["land_speed"]
                hv.update(st, dict(calm, climb=-(fast if h > 10.0 else slow_) / CFG["climb_speed"]), dt)
                self.mode = f"MISSION LAND: {max(h, 0.0):.1f} m above home"
                if hv.landed:
                    self.phase = "DONE"
                    print(f"[DRONE] MISSION '{self.name}' complete: landed {dist:.2f} m from home")
            if hv.mode.startswith("CRASHED"):
                self.crash(hv.mode)

    class FlightLog:
        """STAGE 4: writes one CSV row every 1/rate_hz s of simulation time while Play runs.
        Rows are kept in memory and written to the file once per second, so the physics step stays fast."""
        COLUMNS = ("time_s", "mode", "transition_phase", "transition_pct", "status",
                   "x_m", "y_m", "z_m", "altitude_m", "climb_mps", "airspeed_mps", "ground_speed_mps",
                   "roll_deg", "pitch_deg", "yaw_deg", "angle_of_attack_deg", "roll_cmd_deg", "pitch_cmd_deg",
                   "thrust_FL_N", "thrust_FR_N", "thrust_RL_N", "thrust_RR_N",
                   "pusher_throttle_pct", "pusher_thrust_N", "lift_props_park_err_deg",
                   "aileron_L_deg", "aileron_R_deg", "elevator_deg", "rudder_deg",
                   "airspeed_target_mps", "bank_limit_deg", "q_assist", "protections",     # STAGE 4.7
                   "mission_phase", "mission_wp", "cross_track_m", "wp_dist_m", "mission_target_alt_m")   # STAGE 4.8

        def __init__(self):
            self.c = CFG.get("flight_log", {})
            self.f, self.path, self.rows, self.err = None, None, [], None
            self.t = self.next = self.n = 0

        @property
        def on(self):
            return self.f is not None

        def open(self):
            import datetime
            os.makedirs(self.c["folder"], exist_ok=True)
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.path = os.path.join(self.c["folder"], f"flight_{stamp}.csv")
            k = 1
            while os.path.exists(self.path):          # two Plays in the same second
                k += 1
                self.path = os.path.join(self.c["folder"], f"flight_{stamp}_{k}.csv")
            self.f = open(self.path, "w", buffering=1 << 16)
            self.f.write(",".join(self.COLUMNS) + "\n")
            self.t, self.next, self.n, self.rows = 0.0, 0.0, 0, []
            print("[DRONE] REC: logging to", self.path)

        def add(self, dt, flight_mode, phase, trans, tel, p):
            """Called on every physics step. Writes a row when 1/rate_hz s has passed."""
            if not self.c.get("enabled", True) or self.err:
                return
            try:
                if self.f is None:
                    self.open()
                else:
                    self.t += dt
                if self.t + 1e-6 < self.next:
                    return
                self.next += 1.0 / self.c["rate_hz"]
                t = tel
                status = t["mode"].replace(",", ";").replace("\n", " ")
                aoa = "" if t["alpha"] is None else f"{t['alpha']:.2f}"
                cmd = ",".join(f"{x:.2f}" for x in t["att_cmd"]) if t.get("att_cmd") else ","
                self.rows.append(
                    f"{self.t:.3f},{flight_mode},{phase},{trans:.1f},{status},"
                    f"{p[0]:.3f},{p[1]:.3f},{p[2]:.3f},{t['alt']:.3f},{t['vz']:.3f},{t['airspeed']:.3f},{t['speed']:.3f},"
                    f"{t['roll']:.2f},{t['pitch']:.2f},{t['yaw']:.2f},{aoa},{cmd},"
                    "{:.2f},{:.2f},{:.2f},{:.2f},".format(*t["thrust"])
                    + f"{100 * t['throttle']:.1f},{t['push']:.2f},"
                    + ("" if t.get("park") is None else f"{float(np.max(np.abs(t['park']))):.1f}") + ","
                    "{:.2f},{:.2f},{:.2f},{:.2f},".format(*t["surf"])
                    + ("" if t.get("v_dem") is None else f"{t['v_dem']:.1f}") + ","
                    + ("" if t.get("bank_limit") is None else f"{t['bank_limit']:.1f}") + ","
                    + f"{int(bool(t.get('assist')))},{int(bool(t.get('prot_on', True)))},"
                    + (",,,," if t.get("mission") is None else
                       "{},{},{},{:.1f},{}".format(*t["mission"])) + "\n")
                self.n += 1
                if len(self.rows) >= self.c["rate_hz"]:      # about once per second
                    self.flush()
            except Exception as e:                           # logging must never stop the flight
                self.err = repr(e)
                carb.log_error(f"[DRONE] REC stopped: {e!r}")
                self.close()

        def flush(self):
            if self.f and self.rows:
                self.f.write("".join(self.rows))
                self.rows = []

        def close(self):
            if self.f is None:
                return
            try:
                self.flush()
                self.f.close()
                print(f"[DRONE] REC saved: {self.n} rows, {self.t:.1f} s -> {self.path}")
            except Exception as e:
                carb.log_error(f"[DRONE] REC close: {e!r}")
            self.f = None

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
            self.motors = self.ctrl = self.pusher = self.servos = self.aero = self.trim = None
            self.launch_n = self.tidy_n = 0  # frame counters: launch steps, clean-up after Stop
            self.surf_sent = None
            self.models, self.controllers = [], {}
            self.flight_mode = "HOVER"       # STAGE 3: HOVER / TRANSITION / PLANE
            self.tel, self.bars, self.tel_labels = None, {}, {}
            self.rec, self.rec_label = FlightLog(), None   # STAGE 4
            self.surf_test = None            # STAGE 4.3: time in the surface test (None = off)
            self.props = None                # STAGE 4.4: lift propeller data for parking
            self.parking, self.park_sent, self.park_err = False, None, None
            self.spin_sent = None
            self.swing_to = 0.0
            self.swing = 0.0
            self.bottom = 0.0
            self.payloads = {}               # PAYLOADS: name -> mass, xyz, cda, inertia (see add_payload)
            self.hover_limiter = None        # HOVER LIMITER (see set_hover_limiter)
            self.reset()

        # ======================= ПОЛЁТ =======================
        def reset(self):
            self.keys.clear()
            self.touched = None              # TOUCH = CRASH: what the drone touched (path) in this flight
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
                self.end_launch()
                ses = st.GetSessionLayer().GetPrimAtPath(BASE)
                for n in ("physics:mass", "physics:diagonalInertia", "physics:centerOfMass", "physics:principalAxes"):
                    if ses and n in ses.properties:
                        ses.RemoveProperty(ses.properties[n])
                self.fit_mass(st, base)
                self.fit_payloads(st, base)
                self.setup_contacts(st)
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
            want = CFG["mass"] + sum(p["mass"] for p in self.payloads.values())      # config mass + PAYLOADS
            if abs(m_sum - want) > 0.01:
                print(f"[DRONE] mass is {m_sum:.2f} kg but the config + payloads say {want:.2f}. Press Stop and run again.")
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
            self.pusher, self.servos = Pusher(), Servos()
            self.aero = Aero(self.servos, com)
            self.models = [self.motors, AirDrag(self.motors, com, [(p["cda"], p["xyz"]) for p in self.payloads.values()]),
                           self.pusher, self.aero]
            self.trim = find_trim(self.models, self.aero, self.pusher, com, m_sum, CFG["cruise_speed"])
            # angle of attack sweep: stall speed and zero-lift angle of the whole wing
            sweep = np.radians(np.arange(-12, 20, 0.1))
            cls = [self.aero.compute(np.array([math.cos(x), 0, -math.sin(x)]) * 20, np.zeros(3), np.zeros(4))[2]
                   for x in sweep]
            top = int(np.argmax(cls))
            self.cl_max, self.alpha_stall = cls[top], math.degrees(sweep[top])
            self.v_stall = math.sqrt(2 * m_sum * G / (CFG["air_density"] * CFG["wing"]["area"] * self.cl_max))
            zero = float(np.interp(0.0, cls[:top], sweep[:top]))
            hover = HoverController(self.motors, m_sum, J, self.pusher, self.servos)
            plane = PlaneController(self.motors, self.pusher, self.servos, self.trim, zero)
            pc = CFG["plane_control"]
            plane.max_alpha = math.radians(pc["max_alpha"] if pc["max_alpha"] is not None
                                           else self.alpha_stall - pc["stall_margin"])
            tc = CFG["transition"]
            vs = tc["stall_speed"] or self.v_stall
            v1 = tc["full_plane_speed"] or min(1.2 * vs, CFG["cruise_speed"] - 1.0)
            v0 = tc["blend_start"] or 0.6 * vs
            if not 0 < v0 < v1:
                raise ValueError("transition: blend_start must be lower than full_plane_speed")
            hover.limiter = self.hover_limiter
            self.controllers = {"HOVER": hover, "PLANE": plane,
                                "TRANSITION": TransitionController(hover, plane, self.motors, self.pusher, self.servos, self.aero,
                                                       m_sum, self.trim, (v0, v1))}
            old = getattr(self, "_mission_keep", None)              # STAGE 4.8 (a loaded mission survives prepare)
            self.controllers["MISSION"] = MissionController(hover, plane, self.controllers["TRANSITION"])
            if old:
                self.controllers["MISSION"].load(*old)
            if stopped:
                self.start_pos = [float(x) for x in M0.ExtractTranslation()]
                self.buildings = self.find_buildings(st)
            print(f"[DRONE] TRANSITION: the wing starts to help at {v0:.1f} m/s, lift motors stop above {v1:.1f} m/s "
                  f"(stall {vs:.1f} m/s). TRANSITION climbs to {tc['altitude']:.0f} m first")
            plane.hover, plane.aero, plane.m = hover, self.aero, m_sum          # STAGE 4.7: Q-ASSIST, TECS
            plane.v_stall, plane.v_blend, plane.v_full = vs, v0, v1
            pr = CFG["protections"]
            print(f"[DRONE] PROTECTIONS {'ON' if pr['enabled'] else 'OFF'}: bank {pc['max_bank']:.0f} deg (less when slow: "
                  f"stall prevention), stall + overspeed protection, Q-ASSIST below {pr['q_assist']['speed']:.0f} m/s "
                  f"or attitude error over {pr['q_assist']['angle']:.0f} deg")
            self.ctrl = self.controllers[self.flight_mode]
            print("[DRONE] Lift motors (position in base_link axes: X nose, Y left, Z up):")
            for n, f in zip(self.motors.names, self.motors.trim):
                print(f"[DRONE]   {n} {CFG['motors'][n][0]:<17} {np.round(pos[n], 4)} m  spin {CFG['motors'][n][1]:<3}  "
                      f"hover thrust {f:.1f} N")
            self.setup_plane(com, m_sum)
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
                    jp = st.GetPrimAtPath(f"{DRONE}/Physics/{CFG['pusher']['link']}_joint")
                    dr = UsdPhysics.DriveAPI.Apply(jp, "angular")
                    for at, x in ((dr.CreateStiffnessAttr, 0.0), (dr.CreateDampingAttr, 0.0002),
                                  (dr.CreateMaxForceAttr, 0.2), (dr.CreateTargetVelocityAttr, 0.0)):
                        at(x)
                    for n in CFG["surfaces"]["joints"]:      # position drives = servos
                        dr = UsdPhysics.DriveAPI.Apply(st.GetPrimAtPath(f"{DRONE}/Physics/{n}_joint"), "angular")
                        for at, x in ((dr.CreateStiffnessAttr, 0.5), (dr.CreateDampingAttr, 0.01),
                                      (dr.CreateMaxForceAttr, 2.0), (dr.CreateTargetPositionAttr, 0.0)):
                            at(x)
            self.spin_sent = self.surf_sent = None
            if stopped:
                self.props = self.measure_props(st, M0)
            if stopped:
                cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
                r = cache.ComputeWorldBound(d).ComputeAlignedRange()
                self.bottom = r.GetMin()[2] - M0.ExtractTranslation()[2]
            else:
                self.bottom = -0.25      # измерено заранее; во время полёта габариты неточны
            print(f"[DRONE] mass {m_sum:.2f} kg, center of mass {np.round(self.params['com'], 4)}, "
                  f"lowest point {self.bottom:.3f} m from body center")
            for n, p in self.payloads.items():
                print(f"[DRONE]   payload {n}: {p['mass']:.3f} kg at {np.round(p['xyz'], 3)} m, drag area {np.round(p['cda'], 4)} m2")
            return True

        def setup_plane(self, com, mass):
            """Prints the measured geometry and the calculated flight values."""
            w, t, f, tr = CFG["wing"], CFG["tail"], CFG["fins"], self.trim
            print(f"[DRONE] WING  span {w['span']:.3f} m, mean chord {w['mean_chord']:.3f} m, area {w['area']:.3f} m2, "
                  f"aspect ratio {self.aero.ar:.1f}, dihedral {w['dihedral']} deg")
            print(f"[DRONE] TAIL  area {t['area']:.4f} m2, span {t['span']:.3f} m.  "
                  f"FINS  lower {f['lower'][0]:.4f} m2, upper {f['upper'][0]:.4f} m2")
            xq = float(self.aero.r[:self.aero.nw, 0] @ self.aero.area[:self.aero.nw]) / w["area"]
            print(f"[DRONE] centre of mass is {100 * (xq - com[0]):.1f} cm behind the wing quarter chord "
                  f"({25 + 100 * (xq - com[0]) / w['mean_chord']:.0f}% of the mean chord)")
            kv, res, _ = self.pusher._k
            print(f"[DRONE] PUSHER motor {kv * 60 / (2 * math.pi):.0f} rpm/V, {res:.2f} ohm at {CFG['pusher']['battery_voltage']} V: "
                  f"static {self.pusher.thrust_at(1.0, 0.0):.0f} N, full throttle at 30 m/s {self.pusher.thrust_at(1.0, 30.0):.1f} N, "
                  f"windmilling at 18 m/s {self.pusher.thrust_at(0.0, 18.0):+.1f} N")
            print(f"[DRONE] CRUISE {CFG['cruise_speed']:.1f} m/s: angle of attack {math.degrees(tr['alpha']):+.1f}, elevator "
                  f"{math.degrees(tr['elevator']):+.1f} deg, thrust {tr['thrust']:.1f} N, throttle {100 * tr['throttle']:.0f}%, "
                  f"lift/drag {mass * G / tr['thrust']:.1f}")
            print(f"[DRONE] STALL  max wing CL {self.cl_max:.2f} at {self.alpha_stall:.1f} deg -> {self.v_stall:.1f} m/s.  "
                  f"Static margin at cruise {100 * tr['margin']:.1f}% (more than 0 = stable)")

        # ======================= STAGE 3: MODE BUTTONS =======================
        def set_mode(self, m):
            """HOVER / TRANSITION / PLANE buttons. In flight the change goes through TransitionController (smooth transition)."""
            if not self.ctrl or self.launch_n:
                return
            if m == "AUTO":                  # STAGE 4.8: old name of TRANSITION (AUTO = mission mode in ArduPilot)
                m = "TRANSITION"
            tl = omni.timeline.get_timeline_interface()
            auto, cur = self.controllers["TRANSITION"], self.flight_mode
            if tl.is_stopped():
                if m == "MISSION":
                    return
                if m == "PLANE":             # there is no runway: start in the air at cruise speed
                    self.launch()
                    return
                if self.tidy_n:
                    self.tidy_n = 0
                    self.end_launch()
                self.flight_mode, self.ctrl = m, self.controllers[m]
                self.reset()
                print(f"[DRONE] mode {m}")
                if m == "TRANSITION":              # take off, climb and go into plane flight
                    tl.play()
                return
            if cur == "TRANSITION" and auto.phase == "CRASHED":
                return
            if cur == "MISSION":             # STAGE 4.8
                print("[DRONE] MISSION is flying: use ABORT (RETURN HOME), or Stop")
                self.mission_msg = "Mission flying: use ABORT (RETURN HOME), or Stop"
                return
            if m == "HOVER":
                if cur == "HOVER":
                    return
                if cur == "TRANSITION" and auto.phase == "CLIMB":      # still slow: hover holds this height
                    self.flight_mode, self.ctrl = "HOVER", self.controllers["HOVER"]
                    self.controllers["HOVER"].hold_z = float(self.last[0][2]) if self.last else None
                    return
            elif cur == "PLANE":             # TRANSITION / PLANE while flying as a plane: nothing to do
                return
            auto.request(m, cur)
            self.flight_mode, self.ctrl = "TRANSITION", auto
            print(f"[DRONE] {m} pressed: transition from {cur}")

        # ======================= TEST LAUNCH =======================
        def launch(self):
            """TEMPORARY (until STAGE 3): starts in plane flight at cruise speed. Steps run in poll_input()."""
            if not self.ctrl:
                return
            omni.timeline.get_timeline_interface().stop()
            self.launch_n, self.tidy_n = 1, 0

        def run_launch(self):
            if self.tidy_n:                  # a few frames after Stop
                self.tidy_n -= 1
                if not self.tidy_n and omni.timeline.get_timeline_interface().is_stopped():
                    self.end_launch()
            if not self.launch_n:
                return
            self.launch_n += 1
            if self.launch_n == 8:
                self.place_for_launch()
            elif self.launch_n == 14:
                self.launch_n = 0
                self.flight_mode, self.ctrl = "PLANE", self.controllers["PLANE"]
                self.reset()
                omni.timeline.get_timeline_interface().play()
                print(f"[DRONE] LAUNCH: plane mode, {CFG['cruise_speed']} m/s at {CFG['launch']['position'][2]} m")

        def place_for_launch(self):
            """Start position and speed, only in the session layer (never saved to the scene file)."""
            st = omni.usd.get_context().get_stage()
            prim, c = st.GetPrimAtPath(DRONE), CFG["launch"]
            h, al, V = math.radians(c["heading"]), self.trim["alpha"], CFG["cruise_speed"]
            par = UsdGeom.Xformable(prim.GetParent()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            pos = par.GetInverse().Transform(Gf.Vec3d(*c["position"]))
            rot = (Gf.Rotation(Gf.Vec3d(0, 1, 0), -math.degrees(al)) * Gf.Rotation(Gf.Vec3d(0, 0, 1), c["heading"])).GetQuat()
            with Usd.EditContext(st, st.GetSessionLayer()):
                prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(pos))
                prim.GetAttribute("xformOp:orient").Set(Gf.Quatf(rot))
                UsdPhysics.RigidBodyAPI(st.GetPrimAtPath(BASE)).GetVelocityAttr().Set(
                    Gf.Vec3f(V * math.cos(h), V * math.sin(h), 0.0))

        def end_launch(self):
            """Removes the launch position and speed: the drone is at its normal start again, in HOVER."""
            st = omni.usd.get_context().get_stage()
            ses = st.GetSessionLayer()
            for path, names in ((DRONE, ("xformOp:translate", "xformOp:orient")), (BASE, ("physics:velocity",))):
                spec = ses.GetPrimAtPath(path)
                for n in names:
                    if spec and n in spec.properties:
                        spec.RemoveProperty(spec.properties[n])
            self.flight_mode = "HOVER"
            if self.controllers:
                self.ctrl = self.controllers["HOVER"]
                self.reset()

        # ======================= PAYLOADS (sensor horn, onboard computer, ...) =======================
        def add_payload(self, name, mass, xyz, drag_area=0.0, inertia=(0.0, 0.0, 0.0), update=True):
            """Adds a payload fixed to the body, or replaces the one with the same name. Used by modules
            (for example modules/sensor_horn.py), so they never change drone.py.
              name       any text
              mass       kg
              xyz        centre of mass of the payload in base_link axes (X nose, Y left, Z up), m
              drag_area  drag coefficient x area, m2: (along the nose, sideways, up/down), or one number for all 3.
                         It acts at xyz, so drag high above the centre of mass also pitches the nose up.
              inertia    its own inertia (Ixx, Iyy, Izz) around its centre of mass, kg*m2. 0 = a small point mass
              update     False = only store it (adding several parts: the last call with True applies them all)
            The mass goes into base_link (session layer only, never saved), with the new total centre of mass and
            inertia. Then prepare() runs again: controllers, cruise trim, stall and transition speeds use the new values.
            Only while the simulation is stopped. Returns True if the drone is ready with it."""
            if not omni.timeline.get_timeline_interface().is_stopped():
                print(f"[DRONE] payload {name}: press Stop first")
                return False
            if mass < 0:
                raise ValueError("payload mass must be 0 or more")
            self.payloads[name] = dict(mass=float(mass), xyz=np.array(xyz, float),
                                       cda=np.array(np.broadcast_to(np.asarray(drag_area, float), (3,))),
                                       inertia=np.array(inertia, float))
            return self.prepare() if update else True

        def setup_contacts(self, st):
            """TOUCH = CRASH: contact reports on every rigid body of the drone (session layer, never saved)."""
            try:
                from pxr import PhysxSchema
                n = 0
                with Usd.EditContext(st, st.GetSessionLayer()):
                    for q in Usd.PrimRange(st.GetPrimAtPath(DRONE)):
                        if q.HasAPI(UsdPhysics.RigidBodyAPI):
                            api = PhysxSchema.PhysxContactReportAPI.Apply(q)
                            api.CreateThresholdAttr().Set(0.0)
                            n += 1
                self.contact_ok = n > 0
            except Exception as e:
                print("[DRONE] contact reports not available (touching only counts as a crash at a sudden stop):", e)
                self.contact_ok = False

        def read_contacts(self, p, v):
            """Path of the thing the drone touches (not a soft landing), or None. Reads this physics step's contacts."""
            if not getattr(self, "contact_ok", False):
                return None
            try:
                from omni.physx.bindings._physx import ContactEventType
                heads, data = get_physx_simulation_interface().get_contact_report()
            except Exception:
                return None
            speed = float(np.linalg.norm(v))
            if speed < CONTACT_BUMP_SPEED:
                return None
            for h in heads:
                if h.type == ContactEventType.CONTACT_LOST:
                    continue
                a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
                a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
                m0, m1 = a0.startswith(DRONE), a1.startswith(DRONE)
                if m0 == m1:
                    continue
                other = a1 if m0 else a0
                for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                    d = data[k]
                    below = abs(float(d.normal.z)) > 0.7 and float(d.position.z) < p[2]
                    if below and speed < CONTACT_SOFT_SPEED:
                        continue                 # landing on the ground / a roof
                    self.touch_info = (f"normal ({d.normal.x:+.2f}, {d.normal.y:+.2f}, {d.normal.z:+.2f}), "
                                       f"point z {d.position.z:.2f} (drone {p[2]:.2f})")
                    return other
            return None

        def set_hover_limiter(self, fn):
            """HOVER LIMITER for modules (e.g. modules/lidar_brake.py). fn(target, st) gets the wanted horizontal
            speed in world axes (m/s, from the joystick or position hold) and the drone state, and returns the speed
            to use instead (the same or less). None = no limiter. Works at once, also while flying, and stays
            after prepare(). The hover controller is also used by TRANSITION and MISSION: fn decides where it acts."""
            self.hover_limiter = fn
            for c in (getattr(self, "controllers", None) or {}).values():
                if isinstance(c, HoverController):
                    c.limiter = fn

        def remove_payload(self, name):
            """Takes a payload away again (only while stopped). Returns True if the drone is ready without it."""
            if not omni.timeline.get_timeline_interface().is_stopped():
                print(f"[DRONE] payload {name}: press Stop first")
                return False
            return self.payloads.pop(name, None) is None or self.prepare()

        def fit_payloads(self, st, base):
            """Adds the payloads to base_link (session layer only): mass, centre of mass, inertia and its axes."""
            if not self.payloads:
                return
            api = UsdPhysics.MassAPI(base)
            m0 = api.GetMassAttr().Get() or 0.0
            c0 = api.GetCenterOfMassAttr().Get()
            c0 = np.array(c0 if c0 is not None else (0.0, 0.0, 0.0), float)
            d0, q0 = api.GetDiagonalInertiaAttr().Get(), api.GetPrincipalAxesAttr().Get()
            q0 = Gf.Quatd(q0) if q0 is not None and q0.GetLength() > 0.5 else Gf.Quatd(1)
            ax = np.array([Gf.Rotation(q0).TransformDir(Gf.Vec3d(*e)) for e in np.eye(3).tolist()])   # rows = axes
            parts = [(m0, c0, ax.T @ np.diag([float(x) for x in d0 or (0, 0, 0)]) @ ax)]
            parts += [(p["mass"], p["xyz"], np.diag(p["inertia"])) for p in self.payloads.values()]
            m = sum(x[0] for x in parts)
            c = sum(mi * ci for mi, ci, _ in parts) / m
            J = sum(I + mi * ((ci - c) @ (ci - c) * np.eye(3) - np.outer(ci - c, ci - c)) for mi, ci, I in parts)
            d, V = np.linalg.eigh(J)                 # principal inertia and axes (columns)
            if np.linalg.det(V) < 0:
                V[:, 2] *= -1
            q = Gf.Matrix4d().SetRotate(Gf.Matrix3d(*V.T.flatten().tolist())).ExtractRotationQuat()
            with Usd.EditContext(st, st.GetSessionLayer()):
                api.GetMassAttr().Set(float(m))
                api.CreateCenterOfMassAttr().Set(Gf.Vec3f(*c.tolist()))
                api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(*d.tolist()))
                api.CreatePrincipalAxesAttr().Set(Gf.Quatf(q))
            print(f"[DRONE] payloads {', '.join(self.payloads)}: +{m - m0:.3f} kg in base_link (session layer)")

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
            x, y = r * math.sin(ang) - l, r * math.cos(ang) + f       # for plane mode: right, up
            return dict(stick=stick, raw=(max(-1.0, min(1.0, x)), max(-1.0, min(1.0, y))), climb=("U" in k) - ("D" in k), yaw=("TL" in k) - ("TR" in k))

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
                if self.flight_mode == "PLANE":      # the launch speed
                    h = math.radians(CFG["launch"]["heading"])
                    v = CFG["cruise_speed"] * np.array([math.cos(h), math.sin(h), 0.0])
                self.vel = v
            else:
                v = (cw - self.last[2]) / dt                             # speed of the centre of mass
                dR = self.last[1].T @ R
                om = np.array([dR[2, 1]-dR[1, 2], dR[0, 2]-dR[2, 0], dR[1, 0]-dR[0, 1]]) / (2 * dt)
            hit = float(np.linalg.norm(v - self.vel)) > 4.0              # sudden stop = crash
            touch = self.read_contacts(p, v)                              # TOUCH = CRASH (contact reports)
            if touch and not getattr(self, "touched", None):
                print(f"[DRONE] TOUCH: the drone touched {touch} at {np.round(p, 1).tolist()}, {np.linalg.norm(v):.1f} m/s -> CRASH ({getattr(self, 'touch_info', '')})")
                self.touched = touch
            hit = hit or bool(touch)
            self.last, self.vel = (p, R, cw), v

            self.read_keys()                 # keys are polled on EVERY physics step
            self.ctrl.update(dict(p=p, v=v, R=R, om=om, yaw=yaw, hit=hit, touch=touch), self.pilot(yaw), dt)
            auto = self.controllers.get("TRANSITION")
            if self.ctrl is auto and auto.finished:          # STAGE 3: the transition is over
                self.flight_mode, self.ctrl = auto.finished, self.controllers[auto.finished]
                auto.finished = None
                print("[DRONE] transition done:", self.flight_mode)
            test = self.run_surface_test(dt)
            for x in (self.motors, self.pusher, self.servos):
                x.update(dt)
            vb = R.T @ v
            for model in self.models:        # every force acts where it is really produced
                forces, torque = model.wrench(vb, om)
                for f, q in forces:
                    self.push(R @ f, p + R @ q)
                self.twist(R @ torque, cw)

            self.ticks += 1
            self.park_props(R)
            if self.ticks % 3 == 0:
                self.spin_props()
            self.move_surfaces()
            air = float(np.linalg.norm(vb))
            self.tel = dict(mode=self.ctrl.mode + test, alt=p[2], target=self.ctrl.hold_z, speed=float(np.linalg.norm(v[:2])),
                            vz=v[2], roll=math.degrees(math.atan2(R[2, 1], R[2, 2])),
                            pitch=math.degrees(math.asin(float(np.clip(R[2, 0], -1, 1)))),
                            yaw=math.degrees(yaw), thrust=self.motors.thrust.copy(), airspeed=air,
                            alpha=math.degrees(math.atan2(-vb[2], vb[0])) if air > 3.0 else None,
                            throttle=self.pusher.throttle, push=self.pusher.thrust, stall=self.aero.stall,
                            protect=getattr(self.ctrl, "protect", False), surf=np.degrees(self.servos.angle),
                            overspeed=getattr(self.ctrl, "overspeed", False),
                            park=None if self.park_err is None else self.park_err.copy(),
                            att_cmd=getattr(self.ctrl, "att_cmd", None),
                            # STAGE 4.7
                            assist=getattr(self.ctrl, "q", None) is not None, prot_on=bool(CFG["protections"]["enabled"]),
                            bank_limit=getattr(self.ctrl, "bank_limit", None) if self.flight_mode in ("PLANE", "MISSION") else None,
                            v_dem=getattr(self.ctrl, "v_dem", None) if self.flight_mode in ("PLANE", "MISSION") else None,
                            mission=self.mission_tel())
            self.update_trail(p)
            self.rec.add(dt, self.flight_mode, *self.transition(), self.tel, p)

        def transition(self):
            """STAGE 4: TRANSITION phase and how far the change to plane flight is, in %:
            the part of the weight that the lift motors do NOT carry (HOVER = 0, PLANE = 100)."""
            if self.flight_mode == "PLANE":
                return "", 100.0
            if self.flight_mode == "HOVER":
                return "", 0.0
            if self.flight_mode == "MISSION":        # STAGE 4.8: mission phase, share of the weight on the wing
                share = float(self.motors.thrust.sum()) / (self.params["m"] * G)
                return self.controllers["MISSION"].phase, float(np.clip(100.0 * (1.0 - share), 0.0, 100.0))
            auto = self.controllers["TRANSITION"]
            share = float(self.motors.thrust.sum()) / (self.params["m"] * G)
            return auto.phase or "", float(np.clip(100.0 * (1.0 - share), 0.0, 100.0))

        # ======================= STAGE 4.3: SURFACE TEST =======================
        SURF_STEPS = (("ailerons", (1, -1, 0, 0)), ("elevator", (0, 0, 1, 0)), ("rudder", (0, 0, 0, 1)))

        def test_surfaces(self):
            """Button: moves ailerons, then elevator, then rudder to +-max and back (2 s each), so you can see them.
            Only in HOVER (in PLANE / TRANSITION it would upset the flight). After Stop it starts Play in HOVER."""
            if not self.ctrl or self.launch_n:
                return
            tl = omni.timeline.get_timeline_interface()
            if not tl.is_stopped() and self.flight_mode != "HOVER":
                print("[DRONE] TEST SURFACES works only in HOVER (press HOVER first)")
                return
            if tl.is_stopped():
                self.set_mode("HOVER")
                tl.play()
            self.surf_test = 0.0
            print("[DRONE] TEST SURFACES: ailerons, elevator, rudder, 2 s each. + = trailing edge down / right")

        def run_surface_test(self, dt):
            """Called every physics step after the controller. Returns text for the panel."""
            if self.surf_test is None:
                return ""
            if self.flight_mode != "HOVER" or self.surf_test >= 6.0:
                self.surf_test = None
                return ""
            self.surf_test += dt
            i = min(int(self.surf_test / 2.0), 2)
            name, mask = self.SURF_STEPS[i]
            a = self.servos.max * math.sin(math.pi * (self.surf_test - 2.0 * i))       # 0 -> + -> 0 -> - -> 0
            self.servos.cmd = a * np.array(mask, float)
            return f"   TEST: {name} {math.degrees(a):+.0f} deg"

        # ======================= STAGE 4.4: PROPELLER PARKING =======================
        def measure_props(self, st, M0):
            """Blade direction of each lift propeller at rest (from the 3D mesh) and the rest pose of its link."""
            try:
                inv, xc, out = M0.GetInverse(), UsdGeom.XformCache(), []
                for n in self.motors.names:
                    link = CFG["motors"][n][0]
                    prim = st.GetPrimAtPath(f"{BASE}/{link}")
                    pts = []
                    for q in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
                        if q.IsA(UsdGeom.Mesh):
                            P = np.array(UsdGeom.Mesh(q).GetPointsAttr().Get(), float)
                            M = np.array(xc.GetLocalToWorldTransform(q) * inv)
                            pts.append((np.c_[P, np.ones(len(P))] @ M)[:, :2])
                    P = np.vstack(pts)
                    P -= P.mean(0)
                    ev = np.linalg.eigh(P.T @ P)[1][:, -1]                  # long direction of the blades
                    rest = np.array(xc.GetLocalToWorldTransform(prim) * inv)[:3, :3].T
                    out.append(dict(path=f"{BASE}/{link}", joint=f"{link}_joint", rest=rest,
                                    blade0=math.degrees(math.atan2(ev[1], ev[0]))))
                print("[DRONE] lift propellers at rest: blade angle to the boom (deg) "
                      + ", ".join(f"{n} {((p['blade0'] + 90) % 180) - 90:+.0f}" for n, p in zip(self.motors.names, out)))
                return out
            except Exception as e:
                print("[DRONE] propeller parking off: blades not measured:", repr(e))
                return None

        @staticmethod
        def link_rot(path):
            t = get_physx_interface().get_rigidbody_transformation(path)
            if not t.get("ret_val"):
                return None
            x, y, z, w = [float(v) for v in t["rotation"]]
            return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                             [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

        def park_props(self, R):
            """Lift motors stopped: turn each propeller slowly to the nearest angle along its boom, then hold it.
            The joint axes are +Z of the body, so + joint speed = + blade angle."""
            c = CFG["prop_parking"]
            m = self.motors
            stopped = float(np.max(m.cmd)) == 0.0 and float(np.max(m.thrust)) < 0.3
            if not (stopped and c["enabled"] and self.props):
                if self.parking:             # motors start again: spin_props takes the propellers back
                    self.parking, self.park_sent, self.spin_sent = False, None, None
                self.park_err = None
                return
            if not self.parking:
                self.parking, self.spin_sent = True, None
            err, vel = [], []
            for p in self.props:
                Rl = self.link_rot(p["path"])
                if Rl is None:
                    return
                q = R.T @ Rl @ p["rest"].T                                  # turn of the link since rest, body axes
                blade = p["blade0"] + math.degrees(math.atan2(q[1, 0], q[0, 0]))
                e = ((blade + 90.0) % 180.0) - 90.0                          # 0 = along the boom (front-to-back)
                err.append(e)
                vel.append(0.0 if abs(e) < 0.3 else float(np.clip(-c["gain"] * e, -c["max_rate"], c["max_rate"])))
            self.park_err = np.array(err)
            m.across = np.sin(np.radians(self.park_err)) ** 2
            vel = np.array(vel)
            if self.park_sent is None or np.max(np.abs(vel - self.park_sent)) > 0.5:
                self.park_sent = vel
                self.set_drives([p["joint"][:-6] for p in self.props], "drive:angular:physics:targetVelocity", vel)

        def spin_props(self):
            """Visual propeller speed, proportional to thrust (joint velocity drives)."""
            vis = CFG["prop_visual_rev_per_s"] * 360.0
            w = np.append(self.motors.spin * self.motors.thrust / self.motors.max,
                          CFG["pusher"]["spin"] * self.pusher.power) * vis
            if self.parking:                 # STAGE 4.4: lift propellers are parked: only the pusher spins
                w = w[4:]
            if self.spin_sent is not None and len(self.spin_sent) == len(w) and np.max(np.abs(w - self.spin_sent)) < 10.0:
                return
            self.spin_sent = w
            links = [CFG["motors"][n][0] for n in self.motors.names] + [CFG["pusher"]["link"]]
            self.set_drives(links[-len(w):], "drive:angular:physics:targetVelocity", w)

        def move_surfaces(self):
            """The visible ailerons, elevator and rudder follow the servo angles."""
            a = np.degrees(self.servos.angle)
            if self.surf_sent is None or np.max(np.abs(a - self.surf_sent)) > 0.1:
                self.surf_sent = a
                self.set_drives(CFG["surfaces"]["joints"], "drive:angular:physics:targetPosition", a)

        @staticmethod
        def set_drives(links, name, values):
            st = omni.usd.get_context().get_stage()
            with Usd.EditContext(st, st.GetSessionLayer()):
                for n, x in zip(links, values):
                    st.GetPrimAtPath(f"{DRONE}/Physics/{n}_joint").GetAttribute(name).Set(float(x))

        def wing_flying(self, t):
            """True when the stall warning and the angle of attack mean something: plane flight (PLANE, or a MISSION
            plane phase) or airspeed above PANEL_WING_SPEED (10 m/s). In a hover or a vertical climb they are noise."""
            if self.flight_mode == "PLANE":
                return True
            if self.flight_mode == "MISSION" and self.controllers["MISSION"].phase in MissionController.PLANE_PHASES:
                return True
            return float(t.get("airspeed") or 0.0) > PANEL_WING_SPEED

        def update_panel(self):
            if not self.label:
                return
            t = self.tel
            if self.info.startswith("Error") or t is None:
                txt = [f"MODE: {self.flight_mode}   {self.info}", "Altitude -   Speed -", "Roll -   Pitch -   Yaw -",
                       "Airspeed -   Angle of attack -", "Throttle -", "Ailerons -   Elevator -   Rudder -"]
            else:
                # the wing only matters in plane flight or when fast: no "STALL!" / AoA -89 deg in a vertical climb
                wing = self.wing_flying(t)
                txt = [f"MODE: {t['mode']}",
                       f"Altitude {t['alt']:.1f} m" + (f" (target {t['target']:.1f})" if t['target'] is not None
                                                      else f" (climb {t['vz']:+.1f} m/s)") + f"   Speed {t['speed']:.1f} m/s",
                       f"Roll {t['roll']:+.1f}   Pitch {t['pitch']:+.1f}   Yaw {t['yaw']:+.0f} deg",
                       f"Airspeed {t['airspeed']:.1f} m/s" + ("" if t.get("v_dem") is None else f" (target {t['v_dem']:.0f})")
                       + "   AoA "
                       + ("-" if t['alpha'] is None or not wing else f"{t['alpha']:+.1f} deg"),
                       f"Throttle {100 * t['throttle']:.0f}%   Pusher thrust {t['push']:.1f} N",
                       "Ail L {:+.0f}  R {:+.0f}   Elev {:+.0f}   Rudder {:+.0f} deg".format(*(t['surf'] + 0.0))]
                if wing and "CRASHED" not in t["mode"]:
                    txt[0] += ("   STALL!" if t["stall"] > 0.3 else "   STALL PROTECTION" if t["protect"] else
                               "   OVERSPEED" if t.get("overspeed") else "")
            self.update_rec()
            self.update_prot()
            self.update_mission_label()
            for lab, x in zip((self.label, *self.tel_labels.values()), txt):
                if lab.text != x:
                    lab.text = x
            for i, (bar, lab) in enumerate(self.bars.values()):
                f = float(t["thrust"][i]) if t else 0.0
                part = f / self.motors.max
                bar.width = ui.Percent(max(0.5, min(100.0, 100 * part)))
                lab.text = f"{f:5.1f} N  {100 * part:3.0f}%"

        # ======================= STAGE 4.8: MISSIONS =======================
        @staticmethod
        def find_buildings(st):
            """[name, xmin, ymin, zmin, xmax, ymax, zmax] of every /World/City/Building* (for the route check)."""
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
            out = []
            city = st.GetPrimAtPath("/World/City")
            for prim in (city.GetChildren() if city else []):
                if prim.GetName().startswith("Building"):
                    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                    out.append([prim.GetName(), *[round(float(v), 2) for v in r.GetMin()], *[round(float(v), 2) for v in r.GetMax()]])
            return out

        def mission_files(self):
            folder = CFG["mission"]["folder"]
            try:
                return sorted(f for f in os.listdir(folder) if f.endswith(".json"))
            except OSError:
                return []

        def check_route(self, data, home):
            """Safety check of the whole route against the buildings. Returns a list of warnings (empty = OK)."""
            cv, ch = CFG["mission"]["clearance"]
            wps = [np.array(w, float) for w in data["waypoints"]]
            out, seen = [], set()
            tr = data.get("transition_alt", 175.0)
            first = wps[0][:2] - home[:2]
            first = first / max(float(np.linalg.norm(first)), 1e-6)
            legs = [("take-off + climb at home", home[:2], home[:2], tr),
                    ("transition", home[:2], home[:2] + first * 400.0, tr)]
            prev = home[:2]
            for i, w in enumerate(wps):
                legs.append((f"leg to WP {i + 1}", prev if i else home[:2] + first * 400.0, w[:2],
                             min(w[2], wps[i - 1][2]) if i else min(w[2], tr)))
                prev = w[:2]
            legs.append(("return home", prev, home[:2], data.get("return_alt", 180.0)))
            for name, a, b, alt in legs:
                n = max(2, int(np.linalg.norm(b - a) / 10.0) + 1)
                for f in np.linspace(0.0, 1.0, n):
                    q = a + (b - a) * f
                    for bd in self.buildings:
                        if (bd[1] - ch <= q[0] <= bd[4] + ch and bd[2] - ch <= q[1] <= bd[5] + ch
                                and alt < bd[6] + cv and (name, bd[0]) not in seen):
                            seen.add((name, bd[0]))
                            out.append(f"{name} at {alt:.0f} m passes {bd[0]} (top {bd[6]:.0f} m): {alt - bd[6]:.0f} m clearance, "
                                       f"wanted {cv:.0f} m")
            for i, w in enumerate(wps):
                if max(abs(w[0]), abs(w[1])) > 500.0:
                    out.append(f"WP {i + 1} is outside the city ground (1 x 1 km)")
            return out

        def start_mission(self, path=None):
            """START MISSION button (or a test with a file path). Returns True when the mission starts."""
            if not self.ctrl or self.launch_n:
                return False
            if path is None:
                files = self.mission_files()
                if not files:
                    self.mission_msg = "No missions in the missions/ folder"
                    return False
                k = self.mission_combo.model.get_item_value_model().as_int if self.mission_combo else 0
                path = os.path.join(CFG["mission"]["folder"], files[min(k, len(files) - 1)])
            try:
                data = json.load(open(path))
                assert len(data["waypoints"]) >= 1 and all(len(w) == 3 for w in data["waypoints"])
            except Exception as e:
                self.mission_msg = f"Mission file error: {e}"
                print("[DRONE] MISSION:", self.mission_msg)
                return False
            name = data.get("name", os.path.splitext(os.path.basename(path))[0])
            tl = omni.timeline.get_timeline_interface()
            playing = not tl.is_stopped()
            if playing and self.flight_mode != "HOVER":
                self.mission_msg = "Press HOVER and wait (or Stop) before START MISSION"
                print("[DRONE] MISSION:", self.mission_msg)
                return False
            home = np.array(self.last[0] if playing and self.last else self.start_pos, float)
            warn = self.check_route(data, home)
            for w in warn:
                print("[DRONE] MISSION WARNING:", w)
            self.mission_msg = (f"WARNING: {len(warn)} route problem(s), see Console" if warn else f"'{name}': route clears the buildings")
            mc = self.controllers["MISSION"]
            mc.load(data, name)
            self._mission_keep = (data, name)
            self.draw_route(data, home)
            self.trail, self.trail_t = [], 0.0
            if playing:
                self.flight_mode, self.ctrl = "MISSION", mc
                pose = self.last
                mc.start(dict(p=pose[0], yaw=math.atan2(pose[1][1, 0], pose[1][0, 0])))
            else:
                if self.tidy_n:
                    self.tidy_n = 0
                    self.end_launch()
                self.flight_mode, self.ctrl = "MISSION", mc
                self.reset()
                tl.play()
            print(f"[DRONE] START MISSION '{name}' ({os.path.basename(path)})")
            return True

        def abort_mission(self):
            if self.flight_mode == "MISSION":
                self.controllers["MISSION"].abort()
                self.mission_msg = "ABORT: returning home"

        def mission_tel(self):
            if self.flight_mode != "MISSION":
                return None
            mc = self.controllers["MISSION"]
            plane = mc.phase in mc.PLANE_PHASES
            return (mc.phase, mc.i + 1 if mc.wps else "", f"{mc.xt:.2f}" if plane else "", mc.wp_dist,
                    "" if mc.alt_target != mc.alt_target else f"{mc.alt_target:.1f}")

        VIZ = "/World/MissionViz"

        def draw_route(self, data, home):
            """Planned route (yellow line), waypoints (orange balls), home (green). Session layer: never saved."""
            st = omni.usd.get_context().get_stage()
            wps = [np.array(w, float) for w in data["waypoints"]]
            tr, ret = data.get("transition_alt", 175.0), data.get("return_alt", 180.0)
            pts = [(home[0], home[1], home[2]), (home[0], home[1], tr), *[tuple(w) for w in wps],
                   (home[0], home[1], ret), (home[0], home[1], home[2])]
            with Usd.EditContext(st, st.GetSessionLayer()):
                st.RemovePrim(self.VIZ)
                UsdGeom.Xform.Define(st, self.VIZ)
                self.curve(st, self.VIZ + "/Route", pts, 1.5, (1.0, 0.85, 0.1))
                for i, w in enumerate(wps):
                    sp = UsdGeom.Sphere.Define(st, f"{self.VIZ}/WP_{i + 1}")
                    sp.CreateRadiusAttr(5.0)
                    sp.AddTranslateOp().Set(Gf.Vec3d(*map(float, w)))
                    sp.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.45, 0.0)])
                sp = UsdGeom.Sphere.Define(st, self.VIZ + "/Home")
                sp.CreateRadiusAttr(3.0)
                sp.AddTranslateOp().Set(Gf.Vec3d(float(home[0]), float(home[1]), 0.5))
                sp.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.9, 0.2)])
                self.curve(st, self.VIZ + "/Trail", [tuple(map(float, home)), tuple(map(float, home))], 1.0, (0.1, 0.8, 1.0))

        @staticmethod
        def curve(st, path, pts, width, color):
            c = UsdGeom.BasisCurves.Define(st, path)
            c.CreateTypeAttr("linear")
            c.CreatePointsAttr([Gf.Vec3f(*map(float, q)) for q in pts])
            c.CreateCurveVertexCountsAttr([len(pts)])
            c.CreateWidthsAttr([width])
            c.SetWidthsInterpolation(UsdGeom.Tokens.constant)
            c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            return c

        def update_trail(self, p):
            """Flown path (light blue line) in the 3D view while a mission flies."""
            if self.flight_mode != "MISSION" or getattr(self, "trail", None) is None:
                return
            self.trail_t += 1.0 / 60.0
            if self.trail and self.trail_t < CFG["mission"]["trail_every"]:
                return
            self.trail_t = 0.0
            self.trail.append(Gf.Vec3f(*map(float, p)))
            st = omni.usd.get_context().get_stage()
            prim = st.GetPrimAtPath(self.VIZ + "/Trail")
            if prim and len(self.trail) >= 2:
                with Usd.EditContext(st, st.GetSessionLayer()):
                    c = UsdGeom.BasisCurves(prim)
                    c.GetPointsAttr().Set(self.trail)
                    c.GetCurveVertexCountsAttr().Set([len(self.trail)])

        def update_mission_label(self):
            lab = getattr(self, "mission_label", None)
            if not lab:
                return
            mc = self.controllers.get("MISSION") if self.controllers else None
            if self.flight_mode == "MISSION" and mc is not None and mc.phase not in ("IDLE", "READY"):
                if mc.phase in ("NAV", "RETURN"):
                    nxt = f"WP {mc.i + 1}/{len(mc.wps)}" if mc.phase == "NAV" else "HOME"
                    x = f"{mc.phase}  next {nxt}  {mc.wp_dist:.0f} m  ETA {mc.eta:.0f} s"
                else:
                    x = f"{mc.phase}" + (f"  home {mc.wp_dist:.0f} m" if mc.phase in ("HOME", "LAND") else "")
            else:
                x = getattr(self, "mission_msg", "") or "Choose a mission, then START MISSION"
            if lab.text != x:
                lab.text = x

        # ======================= STAGE 4.7: PROTECTIONS =======================
        def toggle_protections(self):
            """Button: ALL protections ON / OFF at once (bank limit, stall prevention, stall + overspeed protection,
            Q-ASSIST). OFF is for showing what happens without them."""
            pr = CFG["protections"]
            pr["enabled"] = not pr["enabled"]
            print(f"[DRONE] PROTECTIONS {'ON' if pr['enabled'] else 'OFF'}")
            self.update_prot()

        def update_prot(self):
            btn, lab = getattr(self, "prot_btn", None), getattr(self, "prot_label", None)
            if not btn or not lab:
                return
            on, t = CFG["protections"]["enabled"], self.tel
            x = "PROTECTIONS: ON  (click = OFF)" if on else "PROTECTIONS: OFF  (click = ON)"
            if btn.text != x:
                btn.text = x
                btn.style = {"background_color": 0xFF2E7D32 if on else 0xFF2828B0}
            if t and t.get("assist"):
                y, col = "Q-ASSIST: lift motors hold the drone up and level", 0xFF20A0FF
            elif not on:
                y, col = "No bank limit, stall prevention or Q-ASSIST!", 0xFF4040FF
            elif t and t.get("bank_limit") is not None:
                y, col = f"Bank limit {t['bank_limit']:.0f} deg   Q-ASSIST below {CFG['protections']['q_assist']['speed']:.0f} m/s", 0xFF60C060
            else:
                y, col = "Bank limit, stall prevention, Q-ASSIST ready", 0xFF60C060
            if lab.text != y:
                lab.text = y
                lab.style = {"color": col}

        def update_rec(self):
            """STAGE 4: red REC while a flight log is written, grey when not."""
            r, lab = self.rec, self.rec_label
            if not lab:
                return
            if r.on:
                x, col = f"[REC]  {r.t:5.1f} s   {os.path.basename(r.path)}", 0xFF3030FF
            elif r.err:
                x, col = "REC ERROR - see Console", 0xFF3030FF
            elif not r.c.get("enabled", True):
                x, col = "REC off (flight_log disabled in CONFIG)", 0xFF808080
            else:
                x, col = "REC: starts with Play" + (f"   last: {os.path.basename(r.path)}" if r.path else ""), 0xFF808080
            if lab.text != x:
                lab.text = x
                lab.style = {"color": col}

        def on_stop(self, _=None):
            self.rec.close()
            self.parking, self.park_sent, self.park_err = False, None, None
            self.reset()
            self.spin_sent = self.surf_sent = None
            self.info = "Press Play to fly"
            if not self.launch_n:            # not the Stop of a new launch
                self.tidy_n = 4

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
            self.run_launch()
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

        def view_off(self):
            """Camera direction minus nose direction (0 while there is no flight data)."""
            return wrap(self.view_yaw - math.radians(self.tel["yaw"])) if self.tel else 0.0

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
                side = abs(math.sin(ang - (self.view_off() if self.cam_sub is not None else 0.0))) * spd * CFG["max_speed"]
                tgt = spd * CFG["max_speed"] * min(1.0, CFG["max_side_speed"] / max(side, 1e-6))
                txt = f"TARGET {tgt:.1f} m/s  {DIRS[round(math.degrees(ang) / 45) % 8]}\nrelative to {ref}"
            else:
                txt = f"STOP + HOLD POSITION\nrelative to {ref}"
            plane = self.flight_mode == "PLANE"
            if plane:
                c, x, y = CFG["plane_control"], spd * math.sin(ang), spd * math.cos(ang)
                y = y if c["joystick_up_is_nose_up"] else -y
                bank, pit = c["max_bank"] * x, c["max_pitch"] * y
                txt = ("WINGS LEVEL" if abs(bank) < 1 else f"BANK {'RIGHT' if bank > 0 else 'LEFT'} {abs(bank):.0f} deg") \
                    + "\n" + ("HOLD ALTITUDE" if abs(pit) < 0.5 else f"NOSE {'UP' if pit > 0 else 'DOWN'} {abs(pit):.0f} deg")
            auto = self.flight_mode == "TRANSITION"
            if auto:
                txt = "AUTOMATIC TRANSITION\njoystick not used"
            if self.joy_label.text != txt:
                self.joy_label.text = txt
            k = self.keys | self.kb
            alt = 0 if auto else ("U" in k) - ("D" in k)
            txt = "ALT + THROTTLE: TRANSITION" if auto else \
                ("THROTTLE: " if plane else "ALT: ") + ("UP" if alt > 0 else "DOWN" if alt < 0 else "HOLD")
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
                    with ui.HStack(spacing=5, height=30):        # STAGE 3
                        for m in ("HOVER", "TRANSITION", "PLANE"):
                            ui.Button(m, clicked_fn=lambda m=m: self.set_mode(m))
                    self.prot_btn = ui.Button("", height=30, clicked_fn=self.toggle_protections)     # STAGE 4.7
                    self.prot_label = ui.Label("", height=18)
                    with ui.HStack(spacing=5, height=26):        # STAGE 4.8: missions
                        ui.Label("Mission", width=52)
                        names = [os.path.splitext(f)[0] for f in self.mission_files()] or ["(no missions in missions/)"]
                        self.mission_combo = ui.ComboBox(0, *names)
                    with ui.HStack(spacing=5, height=30):
                        ui.Button("START MISSION", clicked_fn=self.start_mission)
                        ui.Button("ABORT (RETURN HOME)", clicked_fn=self.abort_mission)
                    self.mission_label = ui.Label("", height=18)
                    ui.Button("LAUNCH AT CRUISE SPEED (TEST)", height=30, clicked_fn=self.launch)
                    ui.Button("TEST SURFACES (6 s, in HOVER)", height=30, clicked_fn=self.test_surfaces)
                    self.rec_label = ui.Label("", height=18, style={"color": 0xFF808080})   # STAGE 4
                    self.label = ui.Label("", height=18)
                    self.tel_labels = {"alt": ui.Label("", height=18), "att": ui.Label("", height=18)}
                    for n in ("air", "thr", "surf"):
                        self.tel_labels[n] = ui.Label("", height=18)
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
            print("[DRONE] HOVER: joystick = speed (by tilting). Altitude: Page Up / Page Down or arrows (W / S too). Yaw: Q / E. "
                  f"X11 key polling: {'ON' if self.x11.dpy else 'OFF'}")
            print(f"[DRONE] MISSIONS: {len(self.mission_files())} in {CFG['mission']['folder']} (START MISSION on the panel)")
            print("[DRONE] Modes: HOVER / TRANSITION (take off, climb, go into plane flight) / PLANE. "
                  "HOVER in plane flight = slow down on the lift motors.")
            print("[DRONE] Ready." if ok else "[DRONE] NOT ready.")

        def close(self):
            self.phys_sub = self.stop_sub = self.cam_sub = self.input_sub = None
            self.rec.close()
            self.keys.clear()
            self.kb.clear()
            if self.filter_sub is not None:
                self.inp.unsubscribe_to_input_events(self.filter_sub)
                self.filter_sub = None
            self.x11.close()
            self.drag, self.joy = False, (0.0, 0.0)
            if self.launch_n or self.tidy_n:
                self.launch_n = self.tidy_n = 0
                if omni.timeline.get_timeline_interface().is_stopped():
                    self.end_launch()
            self.alt_label = self.ctrl = self.rec_label = None
            self.bars, self.tel_labels = {}, {}
            self.label = self.lock_btn = self.joy_label = self.knob = self.joy_area = self.backup = None
            self.prot_btn = self.prot_label = None
            self.mission_combo = self.mission_label = None
            for w in (self.win, self.joy_win):
                if w:
                    w.destroy()
            self.win = self.joy_win = None

    cleanup()
    builtins._drone_sim = DroneSim()
    builtins._drone_sim.start()


_drone_sim_main(globals(), _DRONE_SIM_CONFIG)
