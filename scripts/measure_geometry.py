"""Measures the wing and tail surfaces of the drone from the 3D model (no simulator needed).
Run:  scripts/usdpy.sh scripts/measure_geometry.py
Axes of base_link: X = nose, Y = left, Z = up. Angles in degrees, lengths in metres."""
import json
import paths   # project paths from project.cfg
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

SCENE = paths.SCENE
B = "/World/stl_drone/Geometry/base_link"
st = Usd.Stage.Open(SCENE)
xc = UsdGeom.XformCache()
inv = xc.GetLocalToWorldTransform(st.GetPrimAtPath(B)).GetInverse()


def tris(name):
    for p in Usd.PrimRange(st.GetPrimAtPath(f"{B}/{name}"), Usd.TraverseInstanceProxies()):
        if p.IsA(UsdGeom.Mesh):
            M, g = xc.GetLocalToWorldTransform(p) * inv, UsdGeom.Mesh(p)
            P = np.array([list(M.Transform(Gf.Vec3d(*map(float, q)))) for q in g.GetPointsAttr().Get()])
            return P[np.array(g.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)]
    raise RuntimeError("no mesh in " + name)


def cut(T, axis, value):
    """Exact line segments where the triangles cross the plane axis = value: array (n, 2 points, 3)."""
    d = T[:, :, axis] - value
    d = np.where(d == 0, 1e-12, d)
    seg = []
    for tri, e in zip(T[(d.min(1) < 0) & (d.max(1) > 0)], d[(d.min(1) < 0) & (d.max(1) > 0)]):
        q = [tri[i] + (tri[j] - tri[i]) * (e[i] / (e[i] - e[j])) for i, j in ((0, 1), (1, 2), (2, 0)) if e[i] * e[j] < 0]
        if len(q) == 2:
            seg.append(q)
    return np.array(seg)


def outline(T, axis, value, up, n=80):
    """Upper and lower outline of one slice, read from the exact segments. f = 0 at the nose, 1 at the tail."""
    g = cut(T, axis, value)
    if len(g) < 4:
        return None
    x, z = g[:, :, 0], g[:, :, up]
    le, te = x.max(), x.min()
    f = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n + 1)))[1:-1]
    hi, lo = [], []
    for xq in le - f * (le - te):
        m = (x.min(1) <= xq) & (x.max(1) >= xq) & (np.ptp(x, axis=1) > 1e-9)
        zq = z[m, 0] + (z[m, 1] - z[m, 0]) * (xq - x[m, 0]) / (x[m, 1] - x[m, 0])
        hi.append(zq.max() if len(zq) else np.nan)
        lo.append(zq.min() if len(zq) else np.nan)
    hi, lo = np.array(hi), np.array(lo)
    ok = np.isfinite(hi)
    i = np.unravel_index(np.argmax(x), x.shape)
    j = np.abs(x - te) < 1e-4
    return dict(le=le, te=te, c=le - te, zle=z[i], zte=0.5 * (z[j].max() + z[j].min()), f=f[ok], hi=hi[ok], lo=lo[ok])


def section(T, axis, value, up):
    """Chord, incidence, thickness, camber + thin-airfoil theory (zero-lift angle, cm at quarter chord)."""
    o = outline(T, axis, value, up)
    if o is None:
        return None
    c, f = o["c"], o["f"]
    line = o["zle"] + (o["zte"] - o["zle"]) * f
    camber, thick = ((o["hi"] + o["lo"]) / 2 - line) / c, (o["hi"] - o["lo"]) / c
    # smooth camber line z = f (1-f) * polynomial, so it is exactly 0 at both ends
    m = (f > 0.03) & (f < 0.97)
    k = np.polyfit(f[m], camber[m] / (f[m] * (1 - f[m])), 3, w=f[m] * (1 - f[m]))
    th = (np.arange(400) + 0.5) * np.pi / 400
    ft = 0.5 * (1 - np.cos(th))
    slope = (1 - 2 * ft) * np.polyval(k, ft) + ft * (1 - ft) * np.polyval(np.polyder(k), ft)
    al0 = -np.mean(slope * (np.cos(th) - 1))
    a1, a2 = 2 * np.mean(slope * np.cos(th)), 2 * np.mean(slope * np.cos(2 * th))
    mx = np.polyval(k, ft) * ft * (1 - ft)
    return dict(s=value, le=o["le"], te=o["te"], c=c, zle=o["zle"], zte=o["zte"],
                inc=np.degrees(np.arctan2(o["zle"] - o["zte"], c)), t=thick.max(), cam=mx[np.abs(mx).argmax()],
                xcam=ft[np.abs(mx).argmax()], al0=np.degrees(al0), cm=np.pi / 4 * (a2 - a1))


def table(title, T, axis, up, stations):
    print(f"\n{title}\n    pos      LE       TE     chord   zLE    incidence  thick%  camber% (at)   zero-lift   cm(c/4)")
    out = []
    for v in stations:
        r = section(T, axis, v, up)
        if r:
            out.append(r)
            print(f"  {r['s']:+.3f}  {r['le']:+.3f}  {r['te']:+.3f}  {r['c']:.3f}  {r['zle']:+.3f}  {r['inc']:+6.2f}    "
                  f"{100 * r['t']:5.1f}   {100 * r['cam']:+5.1f} ({100 * r['xcam']:2.0f}%)  {r['al0']:+6.2f}    {r['cm']:+.3f}")
    return out


def area(rows):
    s, c = np.array([r["s"] for r in rows]), np.array([r["c"] for r in rows])
    S = np.trapezoid(c, s)
    mac = np.trapezoid(c * c, s) / S
    xq = np.trapezoid(c * np.array([r["le"] - 0.25 * r["c"] for r in rows]), s) / S
    return S, mac, xq


# IMPORTANT: the "guide" parts (wing_left, stabilizer, ...) are simplified convex collision shapes, so their
# airfoil is wrong. Use the detailed visual mesh (base_link) + the visual control surfaces.
def box(T, lo, hi):
    c = T.mean(1)
    return T[((c > lo) & (c < hi)).all(1)]


visual = tris("base_link")
wing = np.concatenate([box(visual, (-.23, -1.3, .03), (.12, 1.3, .13)), tris("aileron_left"), tris("aileron_right")])
tail = np.concatenate([box(visual, (-.86, -.4, .122), (-.6, .4, .16)), tris("elevator")])
lower = np.concatenate([box(visual, (-.86, -.03, -.24), (-.55, .03, -.036)), tris("rudder")])
upper = box(visual, (-.86, -.03, .05), (-.55, .03, .128))
w = table("WING (slices along Y, both halves + ailerons)", wing, 1, 2,
          [-1.21, -1.19, -1.15, -1.0, -.85, -.7, -.6, -.5, -.3, -.2, -.13, .13, .2, .3, .5, .6, .7, .85, 1.0, 1.15, 1.19, 1.21])
t = table("TAILPLANE (stabilizer + elevator, slices along Y)", tail, 1, 2,
          [-.365, -.35, -.3, -.24, -.18, -.1, -.03, .03, .1, .18, .24, .3, .35, .365])
fl = table("LOWER FIN + RUDDER (slices along Z)", lower, 2, 1,
           [-.228, -.21, -.195, -.17, -.14, -.11, -.08, -.05, -.035])
fu = table("UPPER FIN (slices along Z)", upper, 2, 1, [.037, .05, .07, .09, .11, .128])
print("\nCONTROL SURFACES (chord behind the hinge, span, area; hinge axis in base_link axes)")
for n, ax in (("aileron_left", 1), ("aileron_right", 1), ("elevator", 1), ("rudder", 2)):
    T = tris(n)
    P = T.reshape(-1, 3)
    j = st.GetPrimAtPath(f"/World/stl_drone/Physics/{n}_joint")
    jj = UsdPhysics.Joint(j)
    v = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[UsdPhysics.RevoluteJoint(j).GetAxisAttr().Get()]
    a = np.array(Gf.Rotation(Gf.Quatd(jj.GetLocalRot0Attr().Get())).TransformDir(Gf.Vec3d(*v)))
    h = np.array([float(q) for q in jj.GetLocalPos0Attr().Get()])
    span = np.ptp(P[:, ax])
    c = h[0] - P[:, 0].min()
    te = np.array([P[:, 0].min(), h[1], h[2]]) - h
    move = np.cross(a, te)           # how the trailing edge moves for a positive joint angle
    print(f"  {n:14s} hinge {np.round(h, 3)} chord {c:.3f} span {span:.3f} area {c * span:.4f}  axis {np.round(a, 3)}  "
          f"+angle moves trailing edge: {'XYZ'[np.abs(move).argmax()]}{'+' if move[np.abs(move).argmax()] > 0 else '-'}"
          f"   from {P[:, ax].min():+.3f} to {P[:, ax].max():+.3f}")
span = 2 * 1.216
out = [r for r in w if abs(r["s"]) >= 0.13]
left, right = [r for r in w if r["s"] > 0], [r for r in w if r["s"] < 0]
Sl, ml, xl = area(left)
Sr, mr, xr = area(right)
cc = (left[0]["c"] + right[-1]["c"]) / 2
gap = left[0]["s"] - right[-1]["s"]
S = Sl + Sr + cc * gap
dih = [np.degrees(np.arctan2(r[-1]["zle"] - r[0]["zle"], abs(r[-1]["s"] - r[0]["s"]))) for r in (left, right[::-1])]
print("\nSUMMARY")
print(f"  wing: span {np.ptp(wing.reshape(-1, 3)[:, 1]):.3f}  area left {Sl:.4f} right {Sr:.4f} centre {cc * gap:.4f} -> total {S:.4f} m2"
      f"  MAC {(ml + mr) / 2:.4f}  quarter chord x {(xl + xr) / 2:+.4f}  dihedral L/R {np.round(dih, 2)}")
for nm, rows in (("tailplane", t), ("lower fin + rudder", fl), ("upper fin", fu)):
    Sx, mx, xx = area(rows)
    print(f"  {nm}: area {Sx:.4f} m2  MAC {mx:.4f}  quarter chord x {xx:+.4f}  span {rows[-1]['s'] - rows[0]['s']:.3f}"
          f"  mean incidence {np.mean([r['inc'] for r in rows]):+.2f}")
def mean(rows, key):
    """Average over the span, weighted by chord."""
    v, c, s = (np.array([r[k] for r in rows]) for k in (key, "c", "s"))
    return np.trapezoid(v * c, s) / np.trapezoid(c, s)


core = [r for r in left if r["s"] < 1.17]
print(f"  wing average (y < 1.17 m): incidence {mean(core, 'inc'):+.2f}  thickness {100 * mean(core, 't'):.1f}%  camber "
      f"{100 * mean(core, 'cam'):.1f}%  zero-lift angle to the chord {mean(core, 'al0'):+.2f}  cm(c/4) {mean(core, 'cm'):+.3f}")
print(f"  tailplane average: incidence {mean(t, 'inc'):+.2f}  camber {100 * mean(t, 'cam'):+.1f}%  zero-lift angle "
      f"{mean(t, 'al0'):+.2f}  -> its zero-lift line is at {mean(t, 'inc') - mean(t, 'al0'):+.2f} deg to the X axis")
