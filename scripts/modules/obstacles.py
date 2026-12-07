"""UNMAPPED OBSTACLES (for the planning article): random trees (cones), poles and a small stage/tent in the city.
They have collisions, so the drone crashes if it flies into one, but the mission planner does NOT know them:
drone.py only knows /World/City/Building* (find_buildings), and these live under /World/Obstacles on the
SESSION layer (never saved into the scene file, gone after a restart).

OBSTACLES window: ON/OFF, NEW SEED, the area (where they go) and the count. Same seed + same settings = the same
obstacles (repeatable), so scripts/eval_missions.py can fly every method against exactly the same obstacles.

Areas:
  takeoff   around the home point (takeoff and landing pad), ring from pad_clear to takeoff_radius
  route     under the planned mission route (home -> waypoints -> home), up to route_width to each side;
            on the ground or on a roof (an unmapped mast or tree on a roof is the dangerous case for a plane)
  random    anywhere in the city
  mixed     half takeoff, half route (the "easy" evaluation scenario, 12 obstacles)
  wide      HARD scenario (2026-12-08, 40 obstacles): half spread over a disk out to 300 m around the pad, half along
            the LOW routes (the straight lines from the pad towards waypoint 1 and towards the last waypoint, first
            300 m), taller: trees 5-30 m, poles 8-40 m. This is where a low / early transition would fly.
Other code (tests, eval) can use:  builtins._obstacles.place(seed=.., count=.., area=.., mission=..),
  .clear(), .items (list of dicts), .clearance(p) -> distance from a point to the nearest obstacle surface (m).
"""
import builtins
import math

OBST = {
    "count": 12,
    "seed": 0,
    "area": "mixed",                  # takeoff | route | random | mixed
    "mix": {"tree": 0.55, "pole": 0.35, "tent": 0.10},   # share of each kind
    "tree_height": (5.0, 25.0),       # m, cone
    "tree_radius_share": (0.18, 0.30),  # base radius = height x this
    "pole_height": (8.0, 30.0),       # m, cylinder (street light, mast)
    "pole_radius": (0.15, 0.30),      # m
    "tent_size": ((4.0, 8.0), (4.0, 8.0), (3.0, 5.0)),   # m: x, y, height (box: a small stage or tent)
    "pad_clear": 2.0,                 # m: nothing closer than this to the home point (drone wing tips are 1.27 m out)
    "takeoff_radius": 30.0,           # m
    "route_width": 8.0,               # m to each side of the route line
    "city_half": 480.0,               # m: random area is +-this around the city centre
    "building_gap": 1.0,              # m: an obstacle is either fully on a roof or this far from walls
    "root": "/World/Obstacles",
    "wide": {"radius": 300.0, "low_len": 300.0, "width": 15.0,      # HARD scenario (area "wide")
             "tree_height": (5.0, 30.0), "pole_height": (8.0, 40.0)},
    "layer": "session",               # session (never saved) or root (the scene file's layer: Ctrl+S would save them)
}


def make_route(mission, home):
    """Planned path in the xy plane: home -> every waypoint -> home (what the mission planner flies)."""
    pts = [list(home[:2])] + [list(w[:2]) for w in mission["waypoints"]] + [list(home[:2])]
    return pts


def generate(seed, count, area, home, buildings, route=None, cfg=OBST):
    """Pure python (no USD): the list of obstacles. Same inputs = same list.
    Each: dict(kind, x, y, z0, h, r (cone/pole), sx, sy (tent))."""
    import numpy as np
    rng = np.random.RandomState(int(seed))
    home = np.asarray(home, float)
    if area == "wide":                                     # HARD: taller obstacles
        cfg = dict(cfg, tree_height=cfg["wide"]["tree_height"], pole_height=cfg["wide"]["pole_height"])
    kinds = list(cfg["mix"])
    probs = np.array([cfg["mix"][k] for k in kinds], float); probs /= probs.sum()

    def ground_at(x, y, half):
        """z of the surface under a footprint (+-half): 0 (ground), a roof, or None (half on a roof = wall)."""
        g = cfg["building_gap"]
        for b in buildings:
            _, xa, ya, za, xb, yb, zb = b
            inside = xa <= x - half and x + half <= xb and ya <= y - half and y + half <= yb
            touch = xa - g < x + half and x - half < xb + g and ya - g < y + half and y - half < yb + g
            if inside:
                return float(zb)
            if touch:
                return None
        return 0.0

    def where(a):
        if a == "takeoff":
            ang = rng.uniform(0, 2 * math.pi)
            return None, ang                               # radius chosen once the size is known
        if a == "disk":                                    # uniform over the disk around the pad
            ang = rng.uniform(0, 2 * math.pi)
            rad = math.sqrt(rng.uniform(cfg["pad_clear"] ** 2, cfg["wide"]["radius"] ** 2))
            return home[:2] + rad * np.array([math.cos(ang), math.sin(ang)]), None
        if a == "lowroute":                                # near the low departure / arrival lines
            end = np.array(route[1] if rng.uniform() < 0.5 else route[-2], float)
            d = end - home[:2]
            d = d / max(float(np.linalg.norm(d)), 1e-6)
            P = home[:2] + rng.uniform(0.0, cfg["wide"]["low_len"]) * d
            return P + rng.uniform(-cfg["wide"]["width"], cfg["wide"]["width"]) * np.array([-d[1], d[0]]), None
        if a == "route":
            seg = np.array(route, float)
            lens = np.hypot(*(seg[1:] - seg[:-1]).T)
            k = rng.choice(len(lens), p=lens / lens.sum())
            t = rng.uniform(0, 1)
            P = seg[k] + t * (seg[k + 1] - seg[k])
            d = (seg[k + 1] - seg[k]) / max(lens[k], 1e-6)
            side = rng.uniform(-cfg["route_width"], cfg["route_width"])
            return P + side * np.array([-d[1], d[0]]), None
        return rng.uniform(-cfg["city_half"], cfg["city_half"], 2), None

    out = []
    tries = 0
    while len(out) < count and tries < count * 200:
        tries += 1
        if area == "mixed":
            a = "takeoff" if len(out) % 2 == 0 else "route"
        elif area == "wide":
            a = "disk" if len(out) % 2 == 0 else "lowroute"
        else:
            a = area
        if a in ("route", "lowroute") and not route:
            a = "takeoff" if a == "route" else "disk"
        kind = kinds[rng.choice(len(kinds), p=probs)]
        if kind == "tree":
            h = rng.uniform(*cfg["tree_height"]); r = h * rng.uniform(*cfg["tree_radius_share"])
            ob, half = dict(kind=kind, h=h, r=r), r
        elif kind == "pole":
            h = rng.uniform(*cfg["pole_height"]); r = rng.uniform(*cfg["pole_radius"])
            ob, half = dict(kind=kind, h=h, r=r), r
        else:
            (sx0, sx1), (sy0, sy1), (h0, h1) = cfg["tent_size"]
            sx, sy, h = rng.uniform(sx0, sx1), rng.uniform(sy0, sy1), rng.uniform(h0, h1)
            ob, half = dict(kind=kind, h=h, sx=sx, sy=sy, r=0.5 * math.hypot(sx, sy)), 0.5 * max(sx, sy)
        P, ang = where(a)
        if P is None:                                      # takeoff ring: from the pad edge out to takeoff_radius
            rad = rng.uniform(cfg["pad_clear"] + ob["r"], cfg["takeoff_radius"] + ob["r"])
            P = home[:2] + rad * np.array([math.cos(ang), math.sin(ang)])
        if math.hypot(*(P - home[:2])) < cfg["pad_clear"] + ob["r"]:
            continue                                       # never on the drone at the start
        z0 = ground_at(P[0], P[1], half)
        if z0 is None:
            continue
        if any(math.hypot(P[0] - o["x"], P[1] - o["y"]) < ob["r"] + o["r"] + 0.5 for o in out):
            continue                                       # no overlaps (keeps them easy to tell apart)
        ob.update(x=float(P[0]), y=float(P[1]), z0=z0, area=a)
        out.append(ob)
    return out


def clearance(p, items):
    """Distance (m) from point p (x, y, z) to the nearest obstacle surface (0 inside). inf = no obstacles."""
    best = float("inf")
    for o in items:
        dx, dy, dz = p[0] - o["x"], p[1] - o["y"], p[2] - o["z0"]
        if o["kind"] == "tent":
            ex = max(abs(dx) - 0.5 * o["sx"], 0.0); ey = max(abs(dy) - 0.5 * o["sy"], 0.0)
            ez = max(-dz, dz - o["h"], 0.0)
            d = math.sqrt(ex * ex + ey * ey + ez * ez)
        else:
            rho = math.hypot(dx, dy)
            if o["kind"] == "pole":
                er = max(rho - o["r"], 0.0); ez = max(-dz, dz - o["h"], 0.0)
                d = math.hypot(er, ez)
            else:                                          # cone: triangle (0,0) (r,0) (0,h) in the (rho, z) plane
                d = _dist_triangle(rho, dz, o["r"], o["h"])
        best = min(best, d)
    return best


def _dist_triangle(px, pz, r, h):
    if pz >= 0 and px >= 0 and px / r + pz / h <= 1.0:
        return 0.0
    def seg(ax, az, bx, bz):
        vx, vz = bx - ax, bz - az
        t = max(0.0, min(1.0, ((px - ax) * vx + (pz - az) * vz) / (vx * vx + vz * vz)))
        return math.hypot(px - ax - t * vx, pz - az - t * vz)
    return min(seg(0, 0, r, 0), seg(r, 0, 0, h), seg(0, 0, 0, h))


old = getattr(builtins, "_obstacles", None)
if old is not None:
    try:
        old.close()
    except Exception as e:
        print("[OBST] old copy did not close cleanly:", e)
builtins._obstacles = None


def _obst_main(drone, OBST):
    import json
    import os
    import numpy as np
    import omni.ui as ui
    import omni.usd
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    COLORS = {"tree": (0.13, 0.45, 0.15), "pole": (0.55, 0.55, 0.58), "tent": (0.90, 0.45, 0.10)}
    AREAS = ["mixed", "takeoff", "route", "random", "wide"]

    class Obstacles:
        def __init__(self):
            self.drone = drone
            self.on = False
            self.seed, self.count, self.area = OBST["seed"], OBST["count"], OBST["area"]
            self.items = []
            self.win = self.btn = self.label = self.combo = self.count_field = None
            self.build_ui()

        # ---------------------------------------------------------------- placement
        def mission_route(self, mission=None):
            """The route of `mission` (a dict, or a path to a json file), else the mission chosen in the panel."""
            home = np.array(self.drone.start_pos, float)
            if isinstance(mission, str):
                mission = json.load(open(mission))
            if mission is None:
                keep = getattr(self.drone, "_mission_keep", None)
                if keep:
                    mission = keep[0]
                else:
                    files = self.drone.mission_files()
                    k = 0
                    cb = getattr(self.drone, "mission_combo", None)
                    if cb:
                        k = cb.model.get_item_value_model().as_int
                    if files:
                        folder = os.path.join(paths.PROJECT_ROOT, "missions")
                        mission = json.load(open(os.path.join(folder, files[min(k, len(files) - 1)])))
            return make_route(mission, home) if mission else None

        def place(self, seed=None, count=None, area=None, mission=None):
            """Remove the old obstacles and place new ones. Returns the list."""
            if seed is not None: self.seed = int(seed)
            if count is not None: self.count = int(count)
            if area is not None: self.area = area
            home = np.array(self.drone.start_pos, float)
            route = self.mission_route(mission) if self.area in ("route", "mixed", "wide") else None
            self.items = generate(self.seed, self.count, self.area, home, self.drone.buildings or [], route)
            self.build()
            self.on = True
            n = {k: sum(o["kind"] == k for o in self.items) for k in COLORS}
            print(f"[OBST] {len(self.items)} unmapped obstacles, seed {self.seed}, area {self.area}: "
                  + ", ".join(f"{v} {k}" for k, v in n.items()))
            self.update_ui()
            return self.items

        def build(self):
            st = omni.usd.get_context().get_stage()
            root = OBST["root"]
            self.remove_prims(st)
            layer = st.GetSessionLayer() if OBST["layer"] == "session" else st.GetRootLayer()
            with Usd.EditContext(st, layer):
                rx = UsdGeom.Xform.Define(st, root)
                # /World may have its own transform: undo it, so obstacle x, y, z are true world coordinates
                # (the same as drone.start_pos, drone.last and drone.buildings)
                parent = st.GetPrimAtPath(root).GetParent()
                M = UsdGeom.Xformable(parent).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) if parent.IsA(UsdGeom.Xformable) \
                    else Gf.Matrix4d(1.0)
                rx.AddTransformOp().Set(M.GetInverse())
                for i, o in enumerate(self.items):
                    path = f"{root}/{o['kind'].capitalize()}_{i:02d}"
                    if o["kind"] == "tree":
                        g = UsdGeom.Cone.Define(st, path)
                        g.CreateRadiusAttr(o["r"]); g.CreateHeightAttr(o["h"]); g.CreateAxisAttr("Z")
                        ext = [(-o["r"], -o["r"], -o["h"] / 2), (o["r"], o["r"], o["h"] / 2)]
                    elif o["kind"] == "pole":
                        g = UsdGeom.Cylinder.Define(st, path)
                        g.CreateRadiusAttr(o["r"]); g.CreateHeightAttr(o["h"]); g.CreateAxisAttr("Z")
                        ext = [(-o["r"], -o["r"], -o["h"] / 2), (o["r"], o["r"], o["h"] / 2)]
                    else:
                        g = UsdGeom.Cube.Define(st, path)
                        g.CreateSizeAttr(1.0)
                        ext = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]
                    g.CreateExtentAttr(ext)
                    x = UsdGeom.Xformable(g)
                    x.AddTranslateOp().Set(Gf.Vec3d(o["x"], o["y"], o["z0"] + o["h"] / 2))
                    if o["kind"] == "tent":
                        x.AddScaleOp().Set(Gf.Vec3f(o["sx"], o["sy"], o["h"]))
                    g.CreateDisplayColorAttr([Gf.Vec3f(*COLORS[o["kind"]])])
                    UsdPhysics.CollisionAPI.Apply(g.GetPrim())     # static collider (no rigid body): it never moves
                    g.GetPrim().GetAttribute("physics:collisionEnabled").Set(True)

        def remove_prims(self, st):
            for layer in (st.GetSessionLayer(), st.GetRootLayer()):
                if layer.GetPrimAtPath(OBST["root"]):
                    with Usd.EditContext(st, layer):
                        st.RemovePrim(OBST["root"])

        def clear(self):
            st = omni.usd.get_context().get_stage()
            if st is not None:
                self.remove_prims(st)
            self.items, self.on = [], False
            print("[OBST] obstacles removed")
            self.update_ui()

        def clearance(self, p):
            return clearance(p, self.items)

        # ---------------------------------------------------------------- panel
        def toggle(self):
            self.read_ui()
            self.clear() if self.on else self.place()

        def new_seed(self):
            self.read_ui()
            self.place(seed=self.seed + 1)

        def read_ui(self):
            if self.combo:
                self.area = AREAS[self.combo.model.get_item_value_model().as_int]
            if self.count_field:
                self.count = max(1, min(200, self.count_field.model.as_int))

        def build_ui(self):
            self.win = ui.Window("OBSTACLES (unmapped)", width=330, height=125)
            with self.win.frame:
                with ui.VStack(spacing=5):
                    with ui.HStack(height=30, spacing=5):
                        self.btn = ui.Button("", clicked_fn=self.toggle)
                        ui.Button("NEW SEED", width=90, clicked_fn=self.new_seed)
                    with ui.HStack(height=22, spacing=5):
                        ui.Label("area", width=35)
                        self.combo = ui.ComboBox(AREAS.index(self.area) if self.area in AREAS else 0, *AREAS)
                        ui.Label("count", width=40)
                        self.count_field = ui.IntField(width=50)
                        self.count_field.model.set_value(self.count)
                    self.label = ui.Label("", height=18)
            vp = ui.Workspace.get_window("Viewport")
            if vp and vp.width > 400:
                self.win.position_x, self.win.position_y = vp.position_x + 30, vp.position_y + 340
            self.update_ui()

        def update_ui(self):
            if not self.btn:
                return
            self.btn.text = "OBSTACLES: ON (press for OFF)" if self.on else "OBSTACLES: OFF (press for ON)"
            self.btn.style = {"background_color": 0xFF2E7D32 if self.on else 0xFF444444}
            self.label.text = (f"{len(self.items)} placed, seed {self.seed}, area {self.area} (planner does not know them)"
                               if self.on else f"seed {self.seed}: press ON to place them")

        def close(self):
            try:
                self.clear()
            except Exception:
                pass
            if self.win:
                self.win.destroy()
            self.win = self.btn = self.label = self.combo = self.count_field = None

    return Obstacles()


if drone is None:
    print("[OBST] no drone: obstacles not loaded")
else:
    builtins._obstacles = _obst_main(drone, OBST)
    print("[OBST] unmapped obstacles ready (OFF). Press OBSTACLES ON in the OBSTACLES window")
