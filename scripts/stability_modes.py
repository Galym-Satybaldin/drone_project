"""Linear stability analysis of the plane, from the drone's OWN force model (drone.py), at a level-flight trim.
Gives the classic modes (phugoid, short period, dutch roll, roll, spiral) and the stability derivatives
(Cl_beta, Cn_beta, Cl_p, Cn_r, ...) in the standard aircraft axes (x forward, y right, z down).

Usage (Isaac Sim python, no window):
    <ISAAC_SIM>/bin/python3 stability_modes.py [DRONE_PY] [SPEED] [JSON_CONFIG_CHANGES]
e.g.  <ISAAC_SIM>/bin/python3 stability_modes.py drone.py 18 '{"wing.dihedral_effect": -0.08}'
Prints to stdout and to logs/stability_modes.txt
"""
import os, sys, shutil, math, builtins, json, io, contextlib
import paths   # project paths from project.cfg
import isaacsim
from isaacsim import SimulationApp
SRC = sys.argv[1] if len(sys.argv) > 1 else paths.script("drone.py")
SPEEDS = [float(x) for x in (sys.argv[2] if len(sys.argv) > 2 else "18").split(",")]
CHANGES = json.loads(sys.argv[3]) if len(sys.argv) > 3 else [{}]
if isinstance(CHANGES, dict):
    CHANGES = [CHANGES]
app = SimulationApp({"headless": True}, experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
TMP = paths.tmp_scene(f"stab_{os.getpid()}")
out = []
def say(*a):
    out.append(" ".join(map(str, a)))
try:
    import numpy as np, omni.usd

    def up(n):
        for _ in range(n):
            app.update()
    up(30)
    shutil.copy(paths.SCENE, TMP)
    omni.usd.get_context().open_stage(TMP)
    up(120)
    code = open(SRC).read().replace("                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n",
                                    "                self.dpy = None\n")
    ns = {}
    exec(code, ns)
    up(30)
    c, CFG = builtins._drone_sim, ns["_DRONE_SIM_CONFIG"]
    G = CFG["gravity"]

    def setcfg(k, v):
        d = CFG
        ks = k.split(".")
        for kk in ks[:-1]:
            d = d[kk]
        d[ks[-1]] = v

    def Rm(phi, th, psi=0.0):
        """Rotation body->world for this project's axes (x nose, y left, z up); pitch + = nose up, roll + = right wing down."""
        cx, sx, cy, sy, cz, sz = math.cos(phi), math.sin(phi), math.cos(-th), math.sin(-th), math.cos(psi), math.sin(psi)
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def vmax():
        keep = CFG["cruise_speed"]
        best = None
        for V in np.arange(26.0, 36.01, 0.25):
            CFG["cruise_speed"] = float(V)
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    c.prepare()
                if c.pusher.thrust_at(1.0, float(V)) >= c.trim["thrust"]:
                    best = float(V)
            except Exception:
                pass
        CFG["cruise_speed"] = keep
        return best

    for change in CHANGES:
        for k, v in change.items():
            setcfg(k, v)
        if os.environ.get("VMAX"):
            say(f"=== {change}: full-throttle level speed {vmax()} m/s")
        for V in SPEEDS:
            CFG["cruise_speed"] = V
            with contextlib.redirect_stdout(io.StringIO()):
                c.prepare()
            tr, m, J, com = c.trim, c.params["m"], np.asarray(c.params["J"]), c.params["com"]
            aero, pusher = c.aero, c.pusher
            drag = [x for x in c.models if type(x).__name__ == "AirDrag"][0]
            c.motors.reset()
            surf0 = np.array([0.0, 0.0, tr["elevator"], 0.0])
            pusher.power = pusher.throttle = tr["throttle"]

            def FM(vb, om, surf=surf0):
                F, M = np.zeros(3), np.zeros(3)
                Fa, tq, _, _ = aero.compute(vb, om, surf)
                F += Fa.sum(0)
                M += tq + np.cross(aero.r - com, Fa).sum(0)
                for model in (drag, pusher):
                    fs, t = model.wrench(vb, om)
                    for f, q in fs:
                        F += f
                        M += np.cross(np.asarray(q) - com, f)
                    M += t
                return F, M

            al = tr["alpha"]
            x0 = np.array([V * math.cos(al), 0.0, -V * math.sin(al), 0, 0, 0, 0.0, al])   # u v w p q r phi theta

            def f(x):
                vb, om, phi, th = x[:3], x[3:6], x[6], x[7]
                R = Rm(phi, th)
                F, M = FM(vb, om)
                dv = F / m + R.T @ np.array([0, 0, -G]) - np.cross(om, vb)
                dom = np.linalg.solve(J, M - np.cross(om, J @ om))
                h = 1e-4                      # attitude rates from R' = R [om]x
                W = np.array([[0, -om[2], om[1]], [om[2], 0, -om[0]], [-om[1], om[0], 0]])
                R2 = R @ (np.eye(3) + W * h)
                phi2 = math.atan2(R2[2, 1], R2[2, 2])
                th2 = math.asin(float(np.clip(R2[2, 0], -1, 1)))
                return np.r_[dv, dom, (phi2 - phi) / h, (th2 - th) / h]

            r0 = f(x0)
            A = np.zeros((8, 8))
            for i in range(8):
                d = np.zeros(8)
                d[i] = 1e-4 if i >= 3 else 1e-3
                A[:, i] = (f(x0 + d) - f(x0 - d)) / (2 * d[i])
            lon, lat = [0, 2, 4, 7], [1, 3, 5, 6]
            say(f"=== {change} V {V} m/s: trim alpha {math.degrees(al):.2f}, elevator {math.degrees(tr['elevator']):.2f}, "
                f"throttle {100 * tr['throttle']:.1f}%, residual {np.abs(r0[:6]).max():.1e}")
            for name, idx in (("LONGITUDINAL", lon), ("LATERAL", lat)):
                ev = np.linalg.eigvals(A[np.ix_(idx, idx)])
                for e in sorted(ev, key=lambda z: -abs(z)):
                    if abs(e.imag) > 1e-6:
                        if e.imag < 0:
                            continue
                        wn = abs(e)
                        say(f"  {name:12s} oscillation: period {2 * math.pi / e.imag:6.2f} s, damping ratio {-e.real / wn:+.3f}")
                    else:
                        t = math.log(2) / abs(e.real) if e.real != 0 else float("inf")
                        say(f"  {name:12s} real: {e.real:+.4f} 1/s -> {'DOUBLES' if e.real > 0 else 'halves'} in {t:.1f} s")
            # derivatives, standard axes: beta = asin(v_right / V), p, r (right / nose right) positive
            q = 0.5 * CFG["air_density"] * V * V
            S, b, cbar = CFG["wing"]["area"], CFG["wing"]["span"], CFG["wing"]["mean_chord"]
            vb0, om0 = x0[:3], np.zeros(3)

            def coeffs(vb, om):
                F, M = FM(vb, om)
                return np.array([-F[1] / (q * S), M[0] / (q * S * b), -M[1] / (q * S * cbar), -M[2] / (q * S * b)])  # CY Cl Cm Cn
            db = 0.01
            Rb = np.array([[math.cos(db), math.sin(db), 0], [-math.sin(db), math.cos(db), 0], [0, 0, 1]])
            dB = (coeffs(Rb @ vb0, om0) - coeffs(Rb.T @ vb0, om0)) / (2 * db)    # + beta = wind from the right
            dp = 0.02
            dP = (coeffs(vb0, np.array([dp, 0, 0])) - coeffs(vb0, np.array([-dp, 0, 0]))) / (2 * dp * b / (2 * V))
            dr = 0.02
            dR = (coeffs(vb0, np.array([0, 0, -dr])) - coeffs(vb0, np.array([0, 0, dr]))) / (2 * dr * b / (2 * V))
            sp = dB[1] * dR[3] - dB[3] * dR[1]
            say(f"  derivatives /rad: Cl_beta {dB[1]:+.4f}  Cn_beta {dB[3]:+.4f}  CY_beta {dB[0]:+.3f} | Cl_p {dP[1]:+.3f}  "
                f"Cn_p {dP[3]:+.4f} | Cl_r {dR[1]:+.3f}  Cn_r {dR[3]:+.4f} | spiral criterion Clb*Cnr - Cnb*Clr = {sp:+.5f} "
                f"({'stable' if sp > 0 else 'DIVERGENT'})")
            dT = (pusher.thrust_at(tr["throttle"], V + 0.5) - pusher.thrust_at(tr["throttle"], V - 0.5))
            say(f"  stall: wing CL max {c.cl_max:.3f} at {c.alpha_stall:.1f} deg -> {c.v_stall:.2f} m/s | pusher: static "
                f"{pusher.thrust_at(1, 0):.1f} N, windmill at 18 m/s {pusher.thrust_at(0, 18):+.2f} N")
            ws = np.radians(np.arange(0, 25.1, 1.0))
            cls = []
            for a_ in ws:
                vb_ = 18 * np.array([math.cos(a_), 0, -math.sin(a_)])
                cls.append(aero.compute(vb_, np.zeros(3), np.zeros(4))[2])
            say("  wing CL vs alpha 0..25 deg: " + " ".join(f"{x:.2f}" for x in cls))
            say(f"  pusher dT/dV at cruise throttle: {dT:+.2f} N per m/s (constant power would be {-tr['thrust'] / V:+.2f})")
except Exception:
    import traceback
    say(traceback.format_exc())
finally:
    txt = "\n".join(out)
    print(txt)
    open(paths.log("stability_modes.txt"), "w").write(txt + "\n")
    if os.path.exists(TMP):
        os.remove(TMP)
    app.close()
