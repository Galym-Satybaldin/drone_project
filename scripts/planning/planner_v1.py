"""PLANNER V1 (2026-12-08): energy-aware, transition-aware mission planner. Pure python (no Isaac Sim), so it can be
tested on its own:   python3 scripts/planning/planner_v1.py   (prints the plan for every mission in missions/)

It takes a mission file (waypoints) and the KNOWN map (buildings) and returns a new mission for the same
MissionController in drone.py. The idea (see docs/planning_plan.md):
  1. Hover is expensive (the lift motors used 91% of the energy in the baseline), plane flight is cheap.
     So climb in hover only as high as needed, transition early and low, and climb the rest as a plane.
  2. "As high as needed" from the known map: the transition corridor (straight, about 170 m from the pad towards
     waypoint 1), the climb-out after it, every leg, the return leg and the back-transition / hover-home corridor
     must clear every building by `clear_v` above / `clear_h` to the side (the same 20 m / 40 m as START MISSION).
  3. Plane turns: radius R = V^2 / (g tan(bank)) = 57 m at 18 m/s and 30 deg. Every corner must have room for it
     (Dubins-style check: turn-ahead distance R tan(turn/2) on both legs, U-turn rows at least 2R apart).
  4. Never lower than `min_alt` (30 m). Unmapped obstacles are NOT in the map: in flight the method in
     eval_missions.py (PlannerV1) raises the transition / return altitude above what the lidar sees around the
     pad during the vertical climb, and uses the lidar brake (+ climb over) in the hover leg home.
"""
import json
import math
import os

PLAN = {
    "min_alt": 30.0,           # m: lowest transition / return altitude
    "clutter_prior": 50.0,     # m: ASSUMPTION about unmapped clutter (trees, poles, masts are lower than ~45 m).
                               #    Plane flight never goes lower than this where the lidar has not looked
    "lidar_margin": 10.0,      # m above the highest unmapped thing the lidar saw near the pad
    "hover_m_per_m": 45.0,     # cost: 1 m of hover height (climb + slow landing, ~800 J) = 45 m of plane path (~17 J/m)
    "climb_gradient": 0.12,    # m up (or down) per m flown as a plane: 2.2 m/s at 18 m/s (alt hold max 3 m/s)
    "cruise_floor": 60.0,      # m: lowest plane altitude on the waypoint legs
    "clear_v": 20.0,           # m above a building (CFG["mission"]["clearance"])
    "clear_h": 40.0,           # m to the side of a building (plane legs)
    "clear_h_low": 15.0,       # m to the side in the straight, slow, low corridors: transition and final approach
    "clear_h_new": 20.0,       # m to the side on the inserted straight climb / descent legs (measured cross-track on
                               #     straight legs: mean < 3 m, max < 10 m, test_missions.py)
    "corner_radius": 60.0,     # m: around an inserted corner (turn overshoot < 30 m) nothing within clear_v
    "transition_len": 170.0,   # m: straight flight from the pad until plane speed (baseline log: ~150 m)
    "back_distance": 130.0,    # m: back-transition starts this far from home (CFG["mission"]["back_distance"])
    "speed": 18.0,             # m/s cruise
    "bank": 30.0,              # deg: navigation bank (CFG["mission"]["max_bank"])
    "alt_step": 5.0,           # m: altitude search step
}


def turn_radius(cfg=PLAN):
    return cfg["speed"] ** 2 / (9.81 * math.tan(math.radians(cfg["bank"])))


def _seg_box_hits(A, B, b, pad):
    """Along-distances s (from A, in m) where segment A->B (xy) is inside building box b inflated by pad.
    Returns (s_in, s_out) or None (Liang-Barsky clipping)."""
    x0, y0 = A[0], A[1]
    dx, dy = B[0] - A[0], B[1] - A[1]
    L = math.hypot(dx, dy)
    if L < 1e-6:
        return None
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - (b[1] - pad)), (dx, (b[4] + pad) - x0), (-dy, y0 - (b[2] - pad)), (dy, (b[5] + pad) - y0)):
        if abs(p) < 1e-12:
            if q < 0:
                return None
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return None
    return t0 * L, t1 * L


def leg_tops(A, B, buildings, cfg=PLAN):
    """[(s_in, s_out, top)] for every building near the leg A->B (inside clear_h to the side)."""
    out = []
    for b in buildings:
        h = _seg_box_hits(A, B, b, cfg["clear_h"])
        if h:
            out.append((h[0], h[1], b[6]))
    return out


def profile_ok(tops, alt_at):
    """Every building along the leg is at least clear_v below the altitude profile alt_at(s)."""
    for s0, s1, top in tops:
        for s in (s0, 0.5 * (s0 + s1), s1):
            if alt_at(s) < top + PLAN["clear_v"] - 1e-6:
                return False
    return True


def _leg_ok(A, B, a0, a1, buildings, cfg, flat=0.0):
    """Leg A->B with altitude a0 at A, flat for `flat` m, then linear to a1 at B: clears every building?"""
    L = math.hypot(B[0] - A[0], B[1] - A[1])
    f = min(flat, 0.95 * L)
    def alt(s):
        return a0 if s <= f else a0 + (a1 - a0) * (s - f) / max(L - f, 1e-6)
    return profile_ok(leg_tops(A, B, buildings, cfg), alt)


def _turn(a, b, c):
    h1 = math.atan2(b[1] - a[1], b[0] - a[0])
    h2 = math.atan2(c[1] - b[1], c[0] - b[0])
    return abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)


def plan(mission, home, buildings, cfg=PLAN, sensed_top=None):
    """Returns (new mission dict, info dict). home = (x, y, z) of the pad (drone start).
    sensed_top: highest unmapped thing the lidar saw near the pad (m), or None (before the flight)."""
    home = [float(v) for v in home]
    hp = home[:2]
    wps = [[float(v) for v in w] for w in mission["waypoints"]]
    g = cfg["climb_gradient"]
    info = {"warnings": [], "turn_radius_m": turn_radius(cfg), "inserted": []}
    Rt = info["turn_radius_m"]
    pts = [w[:2] for w in wps]

    def need(A, B):
        return max([t for _, _, t in leg_tops(A, B, buildings, cfg)], default=-1e9) + cfg["clear_v"]

    # 1. waypoint altitudes: every leg between waypoints as low as the buildings allow (>= cruise_floor)
    alts = [cfg["cruise_floor"]] * len(wps)
    for i in range(len(wps) - 1):
        n = need(pts[i], pts[i + 1])
        alts[i], alts[i + 1] = max(alts[i], n), max(alts[i + 1], n)

    # 2. transition altitude: lowest of the floor (prior on unmapped clutter), lidar and the map
    floor = max(cfg["min_alt"], cfg["clutter_prior"], (sensed_top + cfg["lidar_margin"]) if sensed_top is not None else 0.0)
    tl = cfg["transition_len"]

    low = dict(cfg, clear_h=cfg["clear_h_low"])
    new_c = dict(cfg, clear_h=cfg["clear_h_new"])

    def corner_ok(P, alt):
        r = cfg["corner_radius"]
        return all(b[6] + cfg["clear_v"] <= alt for b in buildings
                   if max(b[1] - P[0], 0, P[0] - b[4]) ** 2 + max(b[2] - P[1], 0, P[1] - b[5]) ** 2 < r * r)

    def lowest(A, B, a1, flat, start, c=low):
        """Lowest altitude a0 >= start at A so the leg (flat, then linear to a1) clears the buildings."""
        a0 = start
        while not _leg_ok(A, B, a0, max(a1, a0), buildings, c, flat):
            a0 += cfg["alt_step"]
            if a0 > 400:
                return None
        return a0

    # direct: pad -> WP1 (transition, then climb at most g)
    L1 = math.hypot(pts[0][0] - hp[0], pts[0][1] - hp[1])
    T = lowest(hp, pts[0], alts[0], tl, floor, cfg)
    K = cfg["hover_m_per_m"]
    out_route = None
    if T is not None and alts[0] - T <= g * max(L1 - tl, 0.0):
        out_route = (L1 + K * T, T, None)
    if True:
        # climb-out waypoint C: transition towards C at the floor, climb to alts[0] on the way, then to WP1
        for k in range(36):
            th = math.radians(10 * k)
            u = (math.cos(th), math.sin(th))
            Tc = lowest(hp, (hp[0] + (tl + 30) * u[0], hp[1] + (tl + 30) * u[1]), floor, 1e9, floor)   # transition corridor
            if Tc is None:
                continue
            ok = False
            for extra in range(50, 1001, 50):                      # a longer climb-out if a building is in the way
                d = tl + extra
                C = (hp[0] + d * u[0], hp[1] + d * u[1])
                aC = max(alts[0], need(C, pts[0]))
                if aC - Tc > g * (d - tl):
                    continue
                if _leg_ok(hp, C, Tc, aC, buildings, new_c, tl) and corner_ok(C, aC):
                    ok = True
                    break
            if not ok or math.hypot(pts[0][0] - C[0], pts[0][1] - C[1]) < 3 * Rt:
                continue
            cost = d + math.hypot(pts[0][0] - C[0], pts[0][1] - C[1]) + K * Tc
            if out_route is None or cost < out_route[0]:
                out_route = (cost, Tc, (C[0], C[1], aC))
        if out_route is None:
            out_route = (L1, T if T is not None else 175.0, None)
            info["warnings"].append("no low climb-out found: direct departure")
    T = out_route[1]
    info["transition_alt"] = T

    # 3. return: back-transition + hover home at R (>= floor). If the last waypoint is too high to come down on the
    #    way home, a descent waypoint D (at R) is added
    last = pts[-1]
    Lr = math.hypot(hp[0] - last[0], hp[1] - last[1])
    bd = cfg["back_distance"]
    in_route = None
    R = floor                                          # direct: last waypoint -> home, down to the floor
    if alts[-1] - R <= g * max(Lr - bd - 100.0, 0.0) and _leg_ok(last, hp, alts[-1], R, buildings, cfg, 0.0):
        in_route = (Lr + K * R, R, None, None)
    if True:
        # final approach: D at `fin` m from home on heading th, flat at Rd from D to home (back-transition + hover).
        # Before D the plane comes down at most g: straight from the last waypoint, or via a loop waypoint E
        for k, fin in [(k, f) for k in range(36) for f in (bd + 70.0, bd + 120.0)]:
            th = math.radians(10 * k)
            u = (math.cos(th), math.sin(th))
            D = (hp[0] + fin * u[0], hp[1] + fin * u[1])
            Rd = lowest(D, hp, floor, 1e9, floor)
            if Rd is None:
                continue
            drop = alts[-1] - Rd
            dl = math.hypot(D[0] - last[0], D[1] - last[1])
            opts = []
            if not corner_ok(D, Rd):
                continue
            if drop <= g * dl and _leg_ok(last, D, alts[-1], Rd, buildings, new_c, 0.0):
                opts.append((dl, None))
            else:
                for kk in range(36):
                    ph = math.radians(10 * kk)
                    for rE in range(300, 1301, 100):
                        E = (hp[0] + rE * math.cos(ph), hp[1] + rE * math.sin(ph))
                        l1, l2 = math.hypot(E[0] - last[0], E[1] - last[1]), math.hypot(D[0] - E[0], D[1] - E[1])
                        if drop > g * (l1 + l2) or min(l1, l2) < 3 * Rt:
                            continue
                        aE = alts[-1] - drop * l1 / (l1 + l2)
                        if corner_ok(E, aE) and _leg_ok(last, E, alts[-1], aE, buildings, new_c, 0.0) \
                                and _leg_ok(E, D, aE, Rd, buildings, new_c, 0.0):
                            opts.append((l1 + l2, (E[0], E[1], aE)))
                            break
            if not opts:
                continue
            ln, E = min(opts, key=lambda o: o[0])
            cost = ln + fin + K * Rd
            if in_route is None or cost < in_route[0]:
                in_route = (cost, Rd, (D[0], D[1], Rd), E)
        if in_route is None:
            in_route = (Lr, 180.0, None, None)
            info["warnings"].append("no low descent found: direct return")
    R = in_route[1]
    info["return_alt"] = R

    # 4. the new waypoint list + plane turn check (radius Rt)
    new_wps = [[w[0], w[1], round(a, 1)] for w, a in zip(wps, alts)]
    if out_route[2]:
        new_wps.insert(0, [round(v, 1) for v in out_route[2]]); info["inserted"].append("climb-out")
    if in_route[3]:
        new_wps.append([round(v, 1) for v in in_route[3]]); info["inserted"].append("descent loop")
    if in_route[2]:
        new_wps.append([round(v, 1) for v in in_route[2]]); info["inserted"].append("final approach")
    route = [hp] + [w[:2] for w in new_wps] + [hp]
    for i in range(1, len(route) - 1):
        a, b, c = route[i - 1], route[i], route[i + 1]
        turn = _turn(a, b, c)
        l1, l2 = math.hypot(b[0] - a[0], b[1] - a[1]), math.hypot(c[0] - b[0], c[1] - b[1])
        if turn > math.radians(150):
            if min(l1, l2) < 2 * Rt:
                info["warnings"].append(f"WP {i}: U-turn with a {min(l1, l2):.0f} m leg, plane needs {2 * Rt:.0f} m")
        elif Rt * math.tan(turn / 2) > 0.5 * min(l1, l2):
            info["warnings"].append(f"WP {i}: {math.degrees(turn):.0f} deg turn needs {Rt * math.tan(turn / 2):.0f} m "
                                    f"of turn-ahead, legs {l1:.0f} / {l2:.0f} m")

    new = dict(mission)
    new["name"] = mission.get("name", "") + " (planner_v1)"
    new["waypoints"] = new_wps
    new["takeoff_alt"] = min(float(mission.get("takeoff_alt", 40.0)), T)
    new["transition_alt"] = T
    new["return_alt"] = R
    info["waypoints"] = new_wps
    info["path_m"] = sum(math.hypot(route[i + 1][0] - route[i][0], route[i + 1][1] - route[i][1]) for i in range(len(route) - 1))
    info["original"] = {"transition_alt": mission.get("transition_alt"), "return_alt": mission.get("return_alt"),
                        "waypoint_alts": [w[2] for w in wps]}
    return new, info


if __name__ == "__main__":
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    b = json.load(open(os.path.join(root, "logs", "missions", "buildings.json")))
    home = (-88.89, 5.38, 2.0)
    for f in sorted(os.listdir(os.path.join(root, "missions"))):
        if f.endswith(".json"):
            new, info = plan(json.load(open(os.path.join(root, "missions", f))), home, b)
            print(f, json.dumps({k: v for k, v in info.items()}, indent=None))
