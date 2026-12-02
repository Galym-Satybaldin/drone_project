#!/usr/bin/env python3
"""Split STL_DRONE.stl into links and write the URDF.
Needs: numpy scipy trimesh networkx fast-simplification
Usage: build_urdf.py STL_DRONE.stl [--mass 14.5] [--scale 0.001]
Component ids and coordinates (mm, CAD frame) are specific to this STL.
CAD frame has the nose along -X; output is ROS: X forward, Y left, Z up."""
import argparse, os
import numpy as np, trimesh, fast_simplification
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

ap = argparse.ArgumentParser()
ap.add_argument('stl'); ap.add_argument('--mass', type=float, default=14.5, help='TOTAL mass, kg')
ap.add_argument('--scale', type=float, default=0.001, help='STL units to metres')
ap.add_argument('--base-faces', type=int, default=0, help='simplify base visual to N faces (0 = full detail; lossy)')
a = ap.parse_args()
PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIM = np.radians(25)          # assumed control surface travel

# ---------- load + connected pieces
dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
n = int(np.fromfile(a.stl, '<u4', 1, offset=80)[0])
raw = np.fromfile(a.stl, dt, n, offset=84)
uv, inv = np.unique(raw['v'].reshape(-1, 3), axis=0, return_inverse=True)
F = inv.reshape(-1, 3); uv = uv.astype(float)
g = coo_matrix((np.ones(2*n), (np.r_[F[:, 0], F[:, 1]], np.r_[F[:, 1], F[:, 2]])), shape=(len(uv),)*2)
k, lab = connected_components(g, directed=False); fl = lab[F[:, 0]]
assert (n, k) == (1038016, 651), 'different STL: component ids must be re-identified'
def comp(*ids):
    m = trimesh.Trimesh(uv, F[np.isin(fl, ids)], process=False); m.remove_unreferenced_vertices(); return m

# ---------- rotors: hub bore centre (circle fit) and shaft axis (flat hub faces)
def rotor(c, ax0, bore):
    m = comp(c); ax0 = np.array(ax0, float); mid = m.bounds.mean(0)
    d = m.triangles_center - mid
    hub = np.linalg.norm(d - np.outer(d @ ax0, ax0), axis=1) < 20
    fn, ar = m.face_normals, m.area_faces
    s = hub & (np.abs(fn @ ax0) > .9995)
    q = fn[s]*np.sign(fn[s] @ ax0)[:, None]; w8 = ar[s]
    key, ki = np.unique(np.round(q, 3), axis=0, return_inverse=True)      # dominant flat face direction,
    top = key[np.argmax(np.bincount(ki.ravel(), w8))]; top = top/np.linalg.norm(top)  # not a blade-biased mean
    z = q @ top > np.cos(np.radians(.1))
    axis = (q[z]*w8[z][:, None]).sum(0); axis /= np.linalg.norm(axis)
    u = np.cross(axis, [0, 1, 0]); u /= np.linalg.norm(u); w = np.cross(axis, u)
    f = m.faces[hub & (np.abs(fn @ axis) < .02) & (ar > 1e-6)]
    ids, iv = np.unique(f, return_inverse=True); f = iv.reshape(-1, 3)
    kk, l = connected_components(coo_matrix((np.ones(2*len(f)), (np.r_[f[:, 0], f[:, 1]], np.r_[f[:, 1], f[:, 2]])), shape=(len(ids),)*2), directed=False)
    best = None
    for j in range(kk):
        Q = m.vertices[ids[l == j]]
        if len(Q) < 16: continue
        q = np.c_[Q @ u, Q @ w]
        sol = np.linalg.lstsq(np.c_[2*q, np.ones(len(q))], (q**2).sum(1), rcond=None)[0]
        R = np.sqrt(sol[2] + sol[:2] @ sol[:2]); e = np.abs(np.linalg.norm(q - sol[:2], axis=1) - R).max()
        if abs(R - bore) < .05 and e < .05: best = sol[:2]
    assert best is not None, f'hub bore not found on {c}'
    return m, best[0]*u + best[1]*w + (mid @ axis)*axis, axis

links = {}   # name -> dict(mesh, origin(CAD), axis(CAD), type, mass)
for name, c in [('front_left', 2), ('front_right', 0), ('rear_left', 629), ('rear_right', 628)]:
    m, o, x = rotor(c, [0, 0, 1], 2.0)
    links[f'prop_{name}'] = dict(mesh=m, o=o, axis=x, type='continuous', mass=.040)
m, o, x = rotor(650, [1, 0, 0], 9.0)
links['prop_pusher'] = dict(mesh=m, o=o, axis=-x, type='continuous', mass=.060)   # axis = forward

# ---------- hinges
def le_line(m, sp):
    """Fit the leading edge (min x) as a line along span axis sp; returns x(s)."""
    v = m.vertices; lo, hi = v[:, sp].min(), v[:, sp].max(); pts = []
    for s in np.linspace(lo + .1*(hi-lo), hi - .1*(hi-lo), 15):
        nrm = np.zeros(3); nrm[sp] = 1; org = np.zeros(3); org[sp] = s
        pts.append([s, m.section(nrm, org).vertices[:, 0].min()])
    p = np.array(pts); co = np.polyfit(p[:, 0], p[:, 1], 1)
    print('  LE fit residual mm: %.3f' % np.abs(np.polyval(co, p[:, 0]) - p[:, 1]).max())
    return co, (lo + hi)/2
for name, c in [('aileron_left', 618), ('aileron_right', 617)]:
    m = comp(c); co, mid = le_line(m, 1)
    # 0.5 mm ahead of the LE = middle of the 1 mm hinge gap; z=133.1 = middle of the narrow LE face
    ax = -np.array([co[0], 1, 0]); ax /= np.linalg.norm(ax)
    links[name] = dict(mesh=m, o=np.array([np.polyval(co, mid) - .5, mid, 133.1]), axis=-ax, type='revolute', mass=.060)
m = comp(647); co, mid = le_line(m, 2)
ax = np.array([co[0], 0, 1]); ax /= np.linalg.norm(ax)
links['rudder'] = dict(mesh=m, o=np.array([np.polyval(co, mid), 47.95, mid]), axis=ax, type='revolute', mass=.015)

# ---------- cut the elevator out of the horizontal tail
HX, Y0, Y1, GAP = 1406.91, -202.9, 295.2, .5
tail = comp(642)
def cut(m, y, keep):  # keep=+1 keeps y above the plane
    return trimesh.intersections.slice_mesh_plane(m, [0, keep, 0], [0, y, 0], cap=False)
def cap(m, y, ny):
    """Close the cut face (star shaped section, x >= hinge plane) with a fan; outward normal ny."""
    v = m.vertices; p = v[(np.abs(v[:, 1]-y) < 1e-4) & (v[:, 0] >= HX-.02)]
    p = p[np.unique(np.round(p[:, [0, 2]], 4), axis=0, return_index=True)[1]]
    ctr = p.mean(0); p = p[np.argsort(np.arctan2(p[:, 2]-ctr[2], p[:, 0]-ctr[0]))]
    N = len(p); f = np.c_[np.full(N, N), np.arange(N), (np.arange(N)+1) % N]
    cm = trimesh.Trimesh(np.vstack([p, ctr]), f, process=False)
    if cm.face_normals[0][1]*ny < 0: cm.invert()
    return cm
def rear(m):  # triangles of the elevator side of the slot
    x = m.triangles_center[:, 0]
    return (x > HX+.01) | ((np.abs(x-HX) <= .01) & (m.face_normals[:, 0] < 0))
mid_ = cut(cut(tail, Y0, 1), Y1, -1)
front_mid = mid_.submesh([~rear(mid_)], append=True, repair=False)
el = cut(cut(mid_, Y0+GAP, 1), Y1-GAP, -1)
el = el.submesh([rear(el)], append=True, repair=False)
el = trimesh.util.concatenate([el, cap(el, Y0+GAP, -1), cap(el, Y1-GAP, 1)])
L, R = cut(tail, Y0, -1), cut(tail, Y1, 1)
stab = trimesh.util.concatenate([front_mid, L, R, cap(L, Y0, 1), cap(R, Y1, -1)])
el.merge_vertices(digits_vertex=4)
print('elevator bounds', el.bounds.round(2).tolist(), 'watertight', el.is_watertight, 'vol cm3 %.1f' % (el.volume/1e3))
links['elevator'] = dict(mesh=el, o=np.array([HX, 46.1, 186.1]), axis=np.array([0, 1., 0]), type='revolute', mass=.030)

# ---------- base
moving = [0, 2, 628, 629, 650, 617, 618, 647, 642]
base = trimesh.util.concatenate([comp(*[i for i in range(k) if i not in moving]), stab])
hubs = np.array([links['prop_'+q]['o'] for q in ('front_left', 'front_right', 'rear_left', 'rear_right')])
ORG = np.array([hubs[:, 0].mean(), hubs[:, 1].mean(), links['prop_pusher']['o'][2]])
RZ = np.diag([-1., -1., 1.])  # 180 deg about Z
def conv(m, o):
    q = m.copy(); q.vertices = ((m.vertices - o) @ RZ)*a.scale; return q
def vec(p): return ' '.join('%.6f' % (x if abs(x) > 5e-7 else 0) for x in p)

nb = len(base.faces)
low = base
if a.base_faces:
    v2, f2 = fast_simplification.simplify(base.vertices.astype('f4'), base.faces.astype('i4'), target_count=a.base_faces)
    low = trimesh.Trimesh(v2, f2, process=False)
    smp = trimesh.sample.sample_surface(base, 60000, seed=1)[0]
    dd = cKDTree(trimesh.sample.sample_surface(low, 3000000, seed=2)[0]).query(smp)[0]
    print('base faces %d -> %d; point-sampled deviation mm: median %.2f p99 %.2f max %.2f (includes sample spacing)' % (nb, len(f2), np.median(dd), np.percentile(dd, 99), dd.max()))
conv(low, ORG).export(f'{PKG}/meshes/visual/base_link.stl')

# ---------- base collision: convex hulls
c1 = comp(1).vertices; wings = {'left': comp(4).vertices, 'right': comp(3).vertices}; H = {}
H['fuselage'] = c1[c1[:, 0] < 1180]
H['tailboom'] = c1[(c1[:, 0] >= 1150) & (c1[:, 2] > 15) & (c1[:, 2] < 105)]
H['fin_lower'] = c1[(c1[:, 0] > 1170) & (c1[:, 2] < 20)]
H['fin_upper'] = c1[(c1[:, 0] > 1170) & (c1[:, 2] > 85)]
H['stabilizer'] = stab.vertices[stab.vertices[:, 0] < HX]
for s, v in wings.items():
    yc = links['prop_front_'+s]['o'][1]
    H['wing_'+s] = v[(v[:, 0] > 520) & (v[:, 0] < 815)]
    b = v[np.abs(v[:, 1]-yc) < 32]
    H[f'boom_front_{s}'] = b[b[:, 0] < 530]; H[f'boom_rear_{s}'] = b[b[:, 0] > 810]
H['leg_left'] = comp(23).vertices; H['leg_right'] = comp(24).vertices
H['pusher_motor'] = comp(648, 649).vertices
for q, v in H.items():
    conv(trimesh.convex.convex_hull(v), ORG).export(f'{PKG}/meshes/collision/{q}.stl')

# ---------- URDF
def inert(mass, com, I):
    w = np.linalg.eigvalsh(I); assert w[0] > 0 and w[0]+w[1] >= w[2]*(1-1e-9), w
    return (f'    <inertial>\n      <origin xyz="{vec(com)}"/>\n      <mass value="{mass:.4f}"/>\n'
            f'      <inertia ixx="{I[0,0]:.6e}" ixy="{I[0,1]:.6e}" ixz="{I[0,2]:.6e}" iyy="{I[1,1]:.6e}" iyz="{I[1,2]:.6e}" izz="{I[2,2]:.6e}"/>\n    </inertial>\n')
def mesh_tag(p): return f'<geometry><mesh filename="package://stl_drone_description/meshes/{p}"/></geometry>'
def visual(nm, mat): return f'    <visual>\n      {mesh_tag("visual/"+nm+".stl")}\n      <material name="{mat}"/>\n    </visual>\n'

bm = a.mass - sum(l['mass'] for l in links.values()); assert bm > 0, 'mass too small'
# base inertia: thin-shell approximation (area weighted), about its own centroid.
# Base COM set so that the 14.5 kg drone balances at the wing latches (X=-0.0383 m); Z is ASSUMED.
bs = conv(base, ORG); w = bs.area_faces/bs.area_faces.sum(); r = bs.triangles_center; r = r - w @ r
Ib = bm*((w @ (r**2).sum(1))*np.eye(3) - (r*w[:, None]).T @ r)
out = ['<?xml version="1.0"?>\n<!-- Generated by scripts/build_urdf.py. X forward, Y left, Z up, metres.\n'
       '     ESTIMATED, replace with real data: all masses, inertias, base centre of mass, joint limits/effort/velocity/damping. -->\n'
       '<robot name="stl_drone">\n  <material name="light"><color rgba="0.82 0.82 0.84 1"/></material>\n'
       '  <material name="dark"><color rgba="0.12 0.12 0.12 1"/></material>\n  <material name="surface"><color rgba="0.85 0.25 0.15 1"/></material>\n\n']
out.append('  <link name="base_link">\n' + inert(bm, [-0.031642, 0.000010, 0.039976], Ib) + visual('base_link', 'light') +
           ''.join(f'    <collision name="{q}">{mesh_tag("collision/"+q+".stl")}</collision>\n' for q in H) + '  </link>\n\n')
for nm, l in links.items():
    m = conv(l['mesh'], l['o']); m.export(f'{PKG}/meshes/visual/{nm}.stl')
    if m.volume < 0: m.invert()
    com = m.center_mass; I = m.moment_inertia*(l['mass']/m.volume)
    ax = RZ @ l['axis']; o = ((l['o'] - ORG) @ RZ)*a.scale
    prop = nm.startswith('prop')
    if prop:
        d = m.vertices; rad = np.linalg.norm(d - np.outer(d @ ax, ax), axis=1).max()
        rpy = '0 1.570796 0' if 'pusher' in nm else '0 0 0'
        col = f'    <collision><origin xyz="0 0 0" rpy="{rpy}"/><geometry><cylinder radius="{rad:.4f}" length="0.015"/></geometry></collision>\n'
    else:
        conv(trimesh.convex.convex_hull(l['mesh'].vertices), l['o']).export(f'{PKG}/meshes/collision/{nm}.stl')
        col = f'    <collision>{mesh_tag("collision/"+nm+".stl")}</collision>\n'
    lim = '' if prop else f'    <limit lower="{-LIM:.4f}" upper="{LIM:.4f}" effort="2.0" velocity="5.0"/>\n'
    dyn = '1e-5' if prop else '0.01'
    out.append(f'  <link name="{nm}">\n' + inert(l['mass'], com, I) + visual(nm, 'dark' if prop else 'surface') + col + '  </link>\n'
      f'  <joint name="{nm}_joint" type="{l["type"]}">\n    <parent link="base_link"/>\n    <child link="{nm}"/>\n'
      f'    <origin xyz="{vec(o)}" rpy="0 0 0"/>\n    <axis xyz="{vec(ax)}"/>\n{lim}    <dynamics damping="{dyn}" friction="0.0"/>\n  </joint>\n\n')
    print('%-18s %-10s xyz %s axis %s vol %.1fcm3 com(mm) %s' % (nm, l['type'], vec(o), vec(ax), m.volume*1e6, (com*1e3).round(2)))
out.append('</robot>\n')
open(f'{PKG}/urdf/stl_drone.urdf', 'w').write(''.join(out))
print('total mass', a.mass, 'base', round(bm, 3), 'inertia diag', np.diag(Ib).round(4))
