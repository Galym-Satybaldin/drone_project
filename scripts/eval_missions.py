"""EVALUATION HARNESS: fly one mission N times (headless) with random UNMAPPED obstacles (fixed seeds) for a given
METHOD, and record what happened. Every method (baseline planner, transition-aware planner, RL hover avoidance, ...)
is flown with exactly the same obstacles (same seed = same obstacles), so the numbers can be compared.

Usage (Isaac Sim python, no window):
  <ISAAC_SIM>/bin/python3 scripts/eval_missions.py --method baseline --seeds 0-9 [--mission survey_south_east]
        [--area mixed] [--count 12] [--max-time 700]
  <ISAAC_SIM>/bin/python3 scripts/eval_missions.py --method baseline --summary      (no Isaac Sim needed: plain python3 works)
Run two processes at the same time at most (GPU memory), e.g. --seeds 0-4 and --seeds 5-9, then --summary.

Per run it writes logs/eval/<method>/runs/<mission>_seed<k>.json (+ _track.csv). --summary merges them into
logs/eval/<method>/results.csv, summary.md and plots (outcomes, time/energy/path, clearance, map of tracks).

Per run: outcome (success = mission DONE / crash = mission CRASHED / aborted = time limit or stuck), flight time,
path length, energy (lift motors + pusher, see ENERGY), minimum clearance to any unmapped obstacle (from the drone
centre and from the wing tips), Q-ASSIST and protection events, and whether the drone touched an obstacle.

HOW TO ADD A METHOD: write a class like Baseline below (start() and step()), add it to METHODS. step() runs every
frame before the physics update and may change the drone's commands (e.g. call drone.set_joy in HOVER, or set a
new route). Nothing else changes, so all methods use the same scoring.
"""
import os, sys, argparse, json, glob, math, csv, time

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPTS)
import paths

ap = argparse.ArgumentParser()
ap.add_argument("--method", default="baseline")
ap.add_argument("--mission", default="survey_south_east")
ap.add_argument("--seeds", default="0-9", help="e.g. 0-9 or 0,3,7")
ap.add_argument("--scenario", default="easy", help="easy (12 obstacles near the pad + under the route, no horn) | "
                "hard (40 obstacles 5-40 m tall out to 300 m around the pad and along the low routes; every method "
                "carries the sensor horn, so mass and drag are the same)")
ap.add_argument("--area", default=None, help="override: takeoff | route | random | mixed | wide")
ap.add_argument("--count", type=int, default=None, help="override the number of obstacles")
ap.add_argument("--max-time", type=float, default=700.0, help="s of flight before a run counts as aborted")
ap.add_argument("--summary", action="store_true", help="only merge the runs into results.csv, summary.md, plots")
ap.add_argument("--compare", action="store_true", help="table + plot of every method of this scenario (plain python)")
args = ap.parse_args()
SCEN = {"easy": dict(area="mixed", count=12, horn=False), "hard": dict(area="wide", count=40, horn=True)}[args.scenario]
args.area = args.area or SCEN["area"]
args.count = args.count or SCEN["count"]

OUT = os.path.join(paths.log("eval"), args.scenario, args.method) + "/"
RUNS = OUT + "runs/"
os.makedirs(RUNS, exist_ok=True)

# ---------------- ENERGY MODEL (for comparing methods; the simulator has no battery)
# Lift motors: hover momentum theory  P = T^1.5 / (FM sqrt(2 rho A)) / eta  per motor (thrust T from the telemetry).
# Pusher: the electric motor model of drone.py (Pusher): P = throttle x V_batt x I,  I = (throttle V_batt - omega/Kv) / R.
ENERGY = {
    "lift_prop_diameter": 0.56,   # [ASSUMED] m, 22 inch lift propellers (not in the model; VT240 class)
    "figure_of_merit": 0.65,      # [TYPICAL] hover propeller
    "lift_motor_eff": 0.80,       # [TYPICAL] motor + ESC
    "wing_tip_m": 1.27,           # [M] wing tip from the drone centre (body_box in lidar_brake.py)
}


def parse_seeds(s):
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-"); out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


# ======================================================================= summary (plain python is enough)
def summary():
    import numpy as np
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    runs = [json.load(open(f)) for f in sorted(glob.glob(RUNS + "*.json"))]
    if not runs:
        print("no runs in", RUNS); return
    cols = ["mission", "seed", "area", "count", "outcome", "end_phase", "reason", "flight_time_s", "path_m", "energy_Wh",
            "energy_lift_Wh", "energy_pusher_Wh", "min_clear_centre_m", "min_clear_tip_m", "touched", "touched_what",
            "transition_alt", "return_alt", "brake_events", "replans", "q_assist_events",
            "q_assist_s", "protect_events", "overspeed_events", "nearest_obstacle", "real_time_s"]
    with open(OUT + "results.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(cols)
        for r in runs:
            w.writerow([r.get(c, "") for c in cols])
    n = len(runs)
    oc = {k: sum(r["outcome"] == k for r in runs) for k in ("success", "crash", "aborted")}
    touched = sum(bool(r["touched"]) for r in runs)
    near = sum(r["min_clear_tip_m"] < 3.0 for r in runs)

    def ms(key, sel=None):
        v = np.array([r[key] for r in runs if (sel is None or sel(r))], float)
        v = v[np.isfinite(v)]
        return (float(v.mean()), float(v.std()), len(v)) if len(v) else (float("nan"), float("nan"), 0)

    L = [f"# Evaluation: method `{args.method}`, scenario `{args.scenario}`", "",
         f"Runs: {n} ({', '.join(sorted({r['mission'] for r in runs}))}), obstacles per run: "
         f"{', '.join(sorted({str(r['count']) for r in runs}))}, area: {', '.join(sorted({r['area'] for r in runs}))}, "
         f"seeds {', '.join(str(r['seed']) for r in runs)}", "",
         "| result | count | share |", "|---|---|---|"]
    for k, v in oc.items():
        L.append(f"| {k} | {v} | {100 * v / n:.0f}% |")
    L += [f"| touched an obstacle (contact, or wing tip clearance <= 0) | {touched} | {100 * touched / n:.0f}% |",
          f"| came closer than 3 m (wing tip) | {near} | {100 * near / n:.0f}% |", "",
          "| metric | mean | std | runs |", "|---|---|---|---|"]
    for key, lab in (("transition_alt", "transition altitude, m"), ("return_alt", "return / hover-home altitude, m"),
                     ("flight_time_s", "flight time, s"), ("path_m", "path length, m"), ("energy_Wh", "energy, Wh"),
                     ("energy_lift_Wh", "  lift motors, Wh"), ("energy_pusher_Wh", "  pusher, Wh"),
                     ("min_clear_centre_m", "min clearance from centre, m"), ("min_clear_tip_m", "min clearance from wing tip, m"),
                     ("q_assist_events", "Q-ASSIST events"), ("protect_events", "protection events"),
                     ("overspeed_events", "overspeed events")):
        if not any(key in r for r in runs):
            continue
        m, s, k = ms(key, lambda r, key=key: key in r)
        L.append(f"| {lab} | {m:.1f} | {s:.1f} | {k} |")
    m, s, k = ms("flight_time_s", lambda r: r["outcome"] == "success")
    m2, s2, _ = ms("energy_Wh", lambda r: r["outcome"] == "success")
    L += ["", f"Successful runs only: flight time {m:.1f} +- {s:.1f} s, energy {m2:.1f} +- {s2:.1f} Wh ({k} runs).", "",
          "| seed | outcome | reason | time s | path m | energy Wh | min clear tip m | nearest | Q-ASSIST ev |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in runs:
        L.append(f"| {r['seed']} | {r['outcome']} | {r['reason']} | {r['flight_time_s']:.0f} | {r['path_m']:.0f} | "
                 f"{r['energy_Wh']:.1f} | {r['min_clear_tip_m']:.1f} | {r['nearest_obstacle']} | {r['q_assist_events']} |")
    L += ["", "Energy model: see ENERGY in scripts/eval_missions.py (lift: momentum theory, pusher: motor model of drone.py).",
          "Clearance from the wing tip = clearance from the centre - 1.27 m (a simple, slightly optimistic bound)."]
    open(OUT + "summary.md", "w").write("\n".join(L) + "\n")
    print("\n".join(L))

    # ---- plots
    seeds = [r["seed"] for r in runs]
    colors = {"success": "#2e7d32", "crash": "#c62828", "aborted": "#ef6c00"}
    fig, ax = plt.subplots(1, 4, figsize=(17, 4))
    ax[0].bar(list(oc), list(oc.values()), color=[colors[k] for k in oc]); ax[0].set_title("outcomes")
    for a, key, lab in ((ax[1], "flight_time_s", "flight time, s"), (ax[2], "energy_Wh", "energy, Wh"),
                        (ax[3], "min_clear_tip_m", "min clearance (wing tip), m")):
        a.bar([str(s) for s in seeds], [r[key] for r in runs], color=[colors[r["outcome"]] for r in runs])
        a.set_title(lab); a.set_xlabel("seed"); a.grid(alpha=.3, axis="y")
    ax[3].axhline(0, color="k", lw=1); ax[3].axhline(3, color="r", ls="--", lw=1)
    fig.suptitle(f"method {args.method}: green success, red crash, orange aborted"); fig.tight_layout()
    fig.savefig(OUT + "summary.png", dpi=90); plt.close(fig)

    # map of every track (top view) with the obstacles, and a zoom on the home pad
    bpath = os.path.join(paths.log("missions"), "buildings.json")
    blds = json.load(open(bpath)) if os.path.exists(bpath) else []
    fig, ax = plt.subplots(1, 2, figsize=(15, 7))
    for a, zoom in ((ax[0], False), (ax[1], True)):
        for b in blds:
            a.add_patch(plt.Rectangle((b[1], b[2]), b[4] - b[1], b[5] - b[2], color="#bbbbbb", lw=0))
        for r in runs:
            tr = OUT + f"runs/{r['mission']}_seed{r['seed']}_track.csv"
            if os.path.exists(tr):
                d = np.loadtxt(tr, delimiter=",", skiprows=1, usecols=(0, 1, 2, 3, 4))
                if d.ndim == 2 and len(d):
                    a.plot(d[:, 1], d[:, 2], lw=0.8, color=colors[r["outcome"]], alpha=0.7)
            for o in r["obstacles"]:
                a.add_patch(plt.Circle((o["x"], o["y"]), max(o["r"], 1.5 if not zoom else o["r"]),
                                       color={"tree": "#1b5e20", "pole": "#424242", "tent": "#e65100"}[o["kind"]], alpha=0.5))
        h = runs[0]["home"]
        if zoom:
            zr = 40 if args.scenario == "easy" else 320
            a.set_xlim(h[0] - zr, h[0] + zr); a.set_ylim(h[1] - zr, h[1] + zr)
            a.add_patch(plt.Circle(h[:2], ENERGY["wing_tip_m"], fill=False, color="b"))
            a.set_title("zoom on home, top view (blue = wing tips); tracks here are at 175 m, far above")
        else:
            a.set_title("all tracks, unmapped obstacles (green tree, grey pole, orange tent)")
        a.set_aspect("equal"); a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(OUT + "map.png", dpi=90); plt.close(fig)
    print("written:", OUT + "results.csv", OUT + "summary.md", OUT + "summary.png", OUT + "map.png")


def compare():
    """logs/eval/<scenario>/compare.md + compare.png: every method side by side (same seeds only)."""
    import numpy as np
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    base = os.path.join(paths.log("eval"), args.scenario)
    meths = sorted(d for d in os.listdir(base) if glob.glob(os.path.join(base, d, "runs", "*.json")))
    order = [m for m in ("baseline", "planner_v1", "planner_v1_noprior") if m in meths] + [m for m in meths if m not in
             ("baseline", "planner_v1", "planner_v1_noprior")]
    R = {m: {r["seed"]: r for r in (json.load(open(f)) for f in glob.glob(os.path.join(base, m, "runs", "*.json")))} for m in order}
    seeds = sorted(set.intersection(*[set(v) for v in R.values()])) if R else []
    L = [f"# Scenario `{args.scenario}`: methods compared on the same seeds ({', '.join(map(str, seeds))})", "",
         "| method | runs | success | crash | aborted | touched | energy Wh | lift Wh | pusher Wh | time s | path m | "
         "min clearance (tip) m | transition alt m | return alt m |", "|" + "---|" * 14]
    def ms(v):
        v = np.array(v, float); v = v[np.isfinite(v)]
        return f"{v.mean():.1f} +- {v.std():.1f}" if len(v) else "-"
    for m in order:
        rs = [R[m][k] for k in seeds]
        n = len(rs)
        cnt = lambda k: sum(r["outcome"] == k for r in rs)
        L.append(f"| {m} | {n} | {cnt('success')} ({100 * cnt('success') / max(n, 1):.0f}%) | {cnt('crash')} | {cnt('aborted')} | "
                 f"{sum(bool(r['touched']) for r in rs)} | {ms([r['energy_Wh'] for r in rs])} | "
                 f"{ms([r['energy_lift_Wh'] for r in rs])} | {ms([r['energy_pusher_Wh'] for r in rs])} | "
                 f"{ms([r['flight_time_s'] for r in rs])} | {ms([r['path_m'] for r in rs])} | "
                 f"{ms([r['min_clear_tip_m'] for r in rs])} (min {min(r['min_clear_tip_m'] for r in rs):.1f}) | "
                 f"{ms([r.get('transition_alt', float('nan')) for r in rs])} | {ms([r.get('return_alt', float('nan')) for r in rs])} |")
    L += ["", "Per seed (outcome, energy Wh, min clearance at the wing tip m):", "",
          "| seed | " + " | ".join(order) + " |", "|" + "---|" * (len(order) + 1)]
    for k in seeds:
        L.append(f"| {k} | " + " | ".join(f"{R[m][k]['outcome']}{' TOUCH' if R[m][k]['touched'] else ''}, "
                                          f"{R[m][k]['energy_Wh']:.0f}, {R[m][k]['min_clear_tip_m']:.1f}" for m in order) + " |")
    open(os.path.join(base, "compare.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.5))
    cols = ["#1f77b4", "#2ca02c", "#d62728", "#9467bd"]
    w = 0.8 / max(len(order), 1)
    for i, m in enumerate(order):
        x = np.arange(len(seeds)) + i * w
        ax[0].bar(x, [R[m][k]["energy_Wh"] for k in seeds], w, label=m, color=cols[i % 4])
        ax[1].bar(x, [R[m][k]["flight_time_s"] for k in seeds], w, color=cols[i % 4])
        ax[2].bar(x, [R[m][k]["min_clear_tip_m"] for k in seeds], w, color=cols[i % 4],
                  edgecolor=["k" if R[m][k]["outcome"] != "success" else cols[i % 4] for k in seeds], lw=2)
    for a, t in zip(ax, ("energy, Wh", "flight time, s", "min clearance (wing tip), m (black edge = not success)")):
        a.set_title(t); a.set_xticks(np.arange(len(seeds)) + 0.4 - w / 2); a.set_xticklabels(seeds); a.set_xlabel("seed")
        a.grid(alpha=.3, axis="y")
    ax[2].axhline(0, color="k", lw=1)
    ax[0].legend()
    fig.suptitle(f"scenario {args.scenario}"); fig.tight_layout(); fig.savefig(os.path.join(base, "compare.png"), dpi=90)
    print("written:", os.path.join(base, "compare.md"), os.path.join(base, "compare.png"))


if args.compare:
    compare(); sys.exit(0)
if args.summary:
    summary(); sys.exit(0)


# ======================================================================= flying (Isaac Sim)
import shutil, builtins
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720},
                    experience=os.path.join(os.path.dirname(isaacsim.__file__), "apps", "isaacsim.exp.full.kit"))
SEEDS = parse_seeds(args.seeds)
TMP = paths.tmp_scene(f"eval_{args.method}_{SEEDS[0]}")
log = open(OUT + f"log_seeds_{args.seeds.replace(',', '_')}.txt", "w")
def say(*a): log.write(" ".join(map(str, a)) + "\n"); log.flush(); print("[EVAL]", *a, flush=True)


class Baseline:
    """The existing mission planner of drone.py (MissionController). It does not know the obstacles."""
    name = "baseline"

    def start(self, c, mission_path, obstacles):
        mc = c.controllers["MISSION"]
        ok = c.start_mission(mission_path)
        return ok

    def step(self, c, obstacles):
        pass

    def finish(self, c):
        m = c.controllers["MISSION"].mission or {}
        return dict(transition_alt=float(m.get("transition_alt", float("nan"))),
                    return_alt=float(m.get("return_alt", float("nan"))), brake_events=0, replans=0)


class PlannerV1:
    """Transition-aware, energy-aware planner (scripts/planning/planner_v1.py) + lidar near the pad:
    1. before the flight: plan from the KNOWN map (low transition, plane climb-out / descent loop, R >= 57 m turns);
    2. vertical climb: the lidar (sensor horn, sensors ON) looks around the pad; the transition / return altitude go
       up to 10 m above the highest unmapped thing it sees (departure corridor / all around within 70 m);
    3. hover leg home: LIDAR BRAKE ON (also works in the mission phase HOME). If it brakes for 2 s, climb 10 m
       (replan: go over it), then go on."""
    name = "planner_v1"
    plan_cfg = {}

    def __init__(self):
        sys.path.insert(0, os.path.join(SCRIPTS, "planning"))
        import planner_v1
        self.P = planner_v1

    def start(self, c, mission_path, obstacles):
        import numpy as np
        cfg = dict(self.P.PLAN, **self.plan_cfg)
        m = json.load(open(mission_path))
        self.home = np.array(c.start_pos, float)
        self.new, self.info = self.P.plan(m, self.home, c.buildings, cfg)
        self.cfg = cfg
        os.makedirs(OUT + "plans", exist_ok=True)
        self.path = OUT + f"plans/{args.mission}_seed{self.seed}.json"
        json.dump(self.new, open(self.path, "w"), indent=1)
        say(f"  plan: transition {self.info['transition_alt']:.0f} m, return {self.info['return_alt']:.0f} m, "
            f"inserted {self.info['inserted']}, path {self.info['path_m']:.0f} m, warnings {self.info['warnings']}")
        first = np.array(self.new["waypoints"][0][:2], float)
        self.u = (first - self.home[:2]) / max(float(np.linalg.norm(first - self.home[:2])), 1e-6)
        self.top_dep = self.top_all = -1e9
        self.R_set = False
        self.t_read, self.brake_t, self.cool, self.replans, self.scans = 0.0, 0.0, 0.0, 0, 0
        h.set_sensors(True); up(10)                       # the lidar for the climb
        self.box_lo, self.box_hi = np.array([b[1:4] for b in c.buildings]) - 2.0, np.array([b[4:7] for b in c.buildings]) + 2.0
        return c.start_mission(self.path)

    def scan(self, c):
        """World points of the last lidar scan that are NOT the ground, the drone or a known building."""
        import numpy as np
        brake.attach()
        d = brake.annot.get_data() if brake.annot is not None else None
        p = d.get("data") if isinstance(d, dict) else d
        if p is None or not len(p) or c.last is None:
            return None
        p = np.asarray(p, np.float32).reshape(-1, 3)
        rr = np.einsum("ij,ij->i", p, p)
        p = p[(rr > 0.0025) & (rr < 60.0 ** 2)]        # no return = zeros; fake returns at a constant ~66.5 m: trust < 60 m
        M = brake.M.astype(np.float32)
        bpts = p @ M[:3, :3] + M[3, :3]
        lo, hi = np.array(BRAKE["body_box"]).T[0], np.array(BRAKE["body_box"]).T[1]
        bpts = bpts[~np.all((bpts >= lo) & (bpts <= hi), axis=1)]
        W = np.asarray(c.last[0], float) + bpts @ np.asarray(c.last[1], float).T
        W = W[(W[:, 2] > 1.0) & (np.linalg.norm(W - np.asarray(c.last[0], float), axis=1) > 4.0)]   # ground, own parts
        if len(W):
            inside = np.zeros(len(W), bool)
            for lo_, hi_ in zip(self.box_lo, self.box_hi):
                inside |= np.all((W >= lo_) & (W <= hi_), axis=1)
            W = W[~inside]
        self.scans += 1
        return W

    def step(self, c, obstacles):
        import numpy as np
        mc = c.controllers["MISSION"]
        ph = mc.phase
        now = n_fr_now[0] / 60.0
        if ph in ("TAKEOFF", "CLIMB") and now - self.t_read >= 0.1:
            self.t_read = now
            W = self.scan(c)
            if W is not None and len(W):
                rel = W[:, :2] - self.home[:2]
                r = np.hypot(rel[:, 0], rel[:, 1])
                along = rel @ self.u
                cross = np.abs(rel @ np.array([-self.u[1], self.u[0]]))
                near = r < 60.0
                if near.any():
                    self.top_all = max(self.top_all, float(W[near, 2].max()))
                dep = (along > -5.0) & (along < self.cfg["transition_len"] + 30.0) & (cross < 15.0 + 1.3)
                if dep.any():
                    k = int(np.argmax(np.where(dep, W[:, 2], -1e9)))
                    if W[k, 2] > self.top_dep:
                        self.top_dep, self.top_dep_at = float(W[k, 2]), np.round(W[k], 1).tolist()
                want = max(self.info["transition_alt"], self.top_dep + self.cfg["lidar_margin"])
                if want > mc.mission["transition_alt"] + 1.0:
                    say(f"  lidar: something {self.top_dep:.1f} m high in the departure corridor at {self.top_dep_at} "
                        f"(drone at {np.round(c.last[0], 1).tolist()}) -> transition at {want:.0f} m")
                    mc.mission["transition_alt"] = want
        if ph == "TRANSITION" and not self.R_set:
            self.R_set = True
            if h.on:
                h.set_sensors(False)                      # not needed in plane flight (saves render time)
            want = max(self.info["return_alt"], self.top_all + self.cfg["lidar_margin"])
            if want > mc.mission["return_alt"] + 0.1:
                say(f"  lidar: something {self.top_all:.1f} m high near the pad -> return / hover home at {want:.0f} m")
                mc.mission["return_alt"] = want
                if "final approach" in self.info["inserted"]:
                    mc.wps[-1][2] = want
        if ph == "BACK_TRANSITION" and not brake.on:
            h.set_sensors(True)
            brake.set_on(True)
        if ph == "HOME":
            dt = 1.0 / 60.0
            self.brake_t = self.brake_t + dt if brake.status.get("active") else 0.0
            self.cool = max(self.cool - dt, 0.0)
            hv = c.controllers["HOVER"]
            if self.brake_t > 2.0 and self.cool <= 0.0 and hv.hold_z is not None:
                hv.hold_z = float(c.last[0][2]) + 10.0
                self.replans += 1
                self.cool = 5.0
                say(f"  lidar brake held the hover leg home for 2 s: climb to {hv.hold_z:.0f} m and go on (replan {self.replans})")

    def finish(self, c):
        rec = dict(transition_alt=float(c.controllers["MISSION"].mission.get("transition_alt", float("nan"))),
                   return_alt=float(c.controllers["MISSION"].mission.get("return_alt", float("nan"))),
                   brake_events=int(brake.events), replans=self.replans, lidar_scans=self.scans,
                   lidar_top_departure=self.top_dep, lidar_top_near_pad=self.top_all, plan=self.info)
        brake.set_on(False)
        if h.on:
            h.set_sensors(False)
        brake.events = 0
        return rec


class PlannerV1NoPrior(PlannerV1):
    """planner_v1 WITHOUT the 50 m prior on unmapped clutter: floor 30 m, only the lidar raises it (ablation)."""
    name = "planner_v1_noprior"
    plan_cfg = {"clutter_prior": 30.0}


METHODS = {"baseline": Baseline, "planner_v1": PlannerV1, "planner_v1_noprior": PlannerV1NoPrior}

try:
    import numpy as np, omni.kit.app, omni.timeline, omni.usd
    def up(n): [app.update() for _ in range(n)]
    up(60)
    shutil.copy(paths.SCENE, TMP); omni.usd.get_context().open_stage(TMP); up(150)
    code = open(paths.script("drone.py")).read()
    x = "                self.dpy = x.XOpenDisplay(name.encode() if name else None)\n"
    assert code.count(x) == 1; code = code.replace(x, "                self.dpy = None\n")
    code = paths.redirect_flight_log(code, "/tmp/_eval_rec")
    ns = {}
    exec(code, ns); up(60); c = builtins._drone_sim
    CFG = ns["_DRONE_SIM_CONFIG"]
    path = paths.script("modules/obstacles.py")
    mns = {"__name__": "drone_module", "__file__": path, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
    exec(compile(open(path).read(), path, "exec"), mns)
    obst, clear_one = builtins._obstacles, mns["clearance"]
    h = brake = BRAKE = None
    if SCEN["horn"] or args.method != "baseline":
        # the sensor horn (mass + drag, sensors OFF until a method switches them ON) and the lidar brake (OFF)
        for name in ("modules/sensor_horn.py", "modules/lidar_brake.py"):
            pth = paths.script(name)
            ens = {"__name__": "drone_module", "__file__": pth, "paths": paths, "PROJECT_ROOT": paths.PROJECT_ROOT, "drone": c}
            exec(compile(open(pth).read(), pth, "exec"), ens); up(20)
            if name.endswith("lidar_brake.py"):
                BRAKE = ens["BRAKE"]
        h, brake = builtins._sensor_horn, builtins._lidar_brake
        say(f"sensor horn loaded (sensors OFF), lidar brake loaded (OFF)")
    n_fr_now = [0]
    if args.method not in METHODS:
        raise ValueError(f"unknown method {args.method}; known: {list(METHODS)}")
    method = METHODS[args.method]()
    tl = omni.timeline.get_timeline_interface()
    mpath = os.path.join(paths.PROJECT_ROOT, "missions", args.mission + ".json")
    os.makedirs(paths.log("missions"), exist_ok=True)
    json.dump(c.buildings, open(os.path.join(paths.log("missions"), "buildings.json"), "w"))
    rho = CFG["air_density"]
    A_lift = math.pi * (ENERGY["lift_prop_diameter"] / 2) ** 2
    k_lift = 1.0 / (ENERGY["figure_of_merit"] * math.sqrt(2 * rho * A_lift) * ENERGY["lift_motor_eff"])
    Vb = CFG["pusher"]["battery_voltage"]
    kv, res_, kq = c.pusher._k

    def pusher_power(thr, V):
        if thr <= 0.0:
            return 0.0
        n = c.pusher.rev_at(thr, V)
        I = (thr * Vb - 2 * math.pi * n / kv) / res_
        return max(thr * Vb * I, 0.0)

    for seed in SEEDS:
        tl.stop(); up(30)
        items = obst.place(seed=seed, count=args.count, area=args.area, mission=mpath)
        up(10)
        say(f"== {args.method} {args.mission} seed {seed}: {len(items)} obstacles ("
            + ", ".join(f"{o['kind']}@{o['area']} ({o['x']:.0f},{o['y']:.0f}) z0 {o['z0']:.0f} h {o['h']:.0f}" for o in items) + ")")
        wall = time.time()
        method.seed = seed
        c.touched = None
        ok = method.start(c, mpath, obst)
        # the route / trail drawing (/World/MissionViz) is real geometry for the RTX lidar: hide it (all methods)
        viz = omni.usd.get_context().get_stage().GetPrimAtPath("/World/MissionViz")
        if viz:
            from pxr import UsdGeom
            UsdGeom.Imageable(viz).MakeInvisible()
        mc = c.controllers["MISSION"]
        home = list(map(float, c.start_pos))
        n_fr, E_lift, E_push, path_len, prev = 0, 0.0, 0.0, 0.0, None
        min_c, min_c_at = float("inf"), None
        ev = dict(q=0, q_s=0.0, prot=0, over=0)
        last = dict(q=False, prot=False, over=False)
        track, phase, end_reason, still = [], None, "", 0.0
        dt = 1.0 / 60.0
        while ok:
            method.step(c, obst)
            app.update()
            t = c.tel
            if t is None or c.flight_mode != "MISSION" or c.last is None:
                if n_fr > 0 and c.flight_mode != "MISSION":
                    end_reason = f"left MISSION mode ({c.flight_mode})"; break
                continue
            n_fr += 1
            n_fr_now[0] = n_fr
            p = np.array(c.last[0], float)
            if prev is not None:
                path_len += float(np.linalg.norm(p - prev))
            prev = p
            T = np.asarray(t["thrust"], float)
            E_lift += float(np.sum(np.maximum(T, 0.0) ** 1.5)) * k_lift * dt
            E_push += pusher_power(float(c.pusher.power), float(t["airspeed"])) * dt
            cl = obst.clearance(p)
            if cl < min_c:
                min_c, min_c_at = cl, (mc.phase, [round(float(v), 1) for v in p])
            for key, val in (("q", bool(t.get("assist", False))), ("prot", bool(t.get("protect", False))),
                             ("over", bool(t.get("overspeed", False)))):
                if val and not last[key]:
                    ev[key] += 1
                last[key] = val
            ev["q_s"] += dt if last["q"] else 0.0
            if n_fr % 30 == 0:
                track.append((n_fr * dt, *p.tolist(), cl, mc.phase))
            if mc.phase != phase:
                say(f"  t {n_fr * dt:6.1f} s  phase {mc.phase:16s} at ({p[0]:7.1f}, {p[1]:7.1f}, {p[2]:6.1f})  clearance {cl:.1f} m")
                phase = mc.phase
            # stuck (e.g. resting against an obstacle without the crash detector firing): 60 s almost still in the air
            sp = float(np.linalg.norm(c.vel)) if c.vel is not None else 0.0
            still = still + dt if (sp < 0.2 and mc.phase not in ("LAND", "DONE", "HOME", "TAKEOFF", "CLIMB", "READY")) else 0.0
            if mc.phase in ("DONE", "CRASHED"):
                end_reason = mc.mode; break
            if still > 60.0:
                end_reason = f"stuck for 60 s in {mc.phase}"; break
            if n_fr * dt > args.max_time:
                end_reason = f"time limit {args.max_time:.0f} s in {mc.phase}"; break
        end_phase = mc.phase
        extra = method.finish(c)
        touched_what = str(getattr(c, "touched", None) or "")
        outcome = "success" if end_phase == "DONE" else "crash" if end_phase == "CRASHED" else "aborted"
        tip = min_c - ENERGY["wing_tip_m"]
        nearest = ""
        if items and min_c_at:                       # which obstacle was the closest one (kind, area, height)
            o = min(items, key=lambda o: clear_one(min_c_at[1], [o]))
            nearest = f"{o['kind']}@{o['area']} h{o['h']:.0f}"
        rec = dict(method=args.method, mission=args.mission, seed=seed, area=args.area, count=args.count, outcome=outcome,
                   end_phase=end_phase, reason=end_reason.replace(",", ";"), flight_time_s=n_fr * dt, path_m=path_len,
                   energy_lift_Wh=E_lift / 3600, energy_pusher_Wh=E_push / 3600, energy_Wh=(E_lift + E_push) / 3600,
                   min_clear_centre_m=min_c, min_clear_tip_m=tip, touched=bool(tip <= 0.0 or touched_what),
                   touched_what=touched_what, **extra,
                   q_assist_events=ev["q"], q_assist_s=ev["q_s"], protect_events=ev["prot"], overspeed_events=ev["over"],
                   nearest_obstacle=nearest, closest_at=min_c_at, home=home, obstacles=items, real_time_s=time.time() - wall)
        json.dump(rec, open(RUNS + f"{args.mission}_seed{seed}.json", "w"), indent=1, default=float)
        with open(RUNS + f"{args.mission}_seed{seed}_track.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(("t_s", "x", "y", "z", "clearance_m", "phase")); w.writerows(track)
        say(f"  -> {outcome} ({end_reason}){' TOUCHED ' + touched_what if touched_what else ''}, {n_fr * dt:.0f} s, path {path_len:.0f} m, energy {(E_lift + E_push) / 3600:.1f} Wh, "
            f"min clearance {min_c:.1f} m (tip {tip:.1f} m) at {min_c_at}, Q-ASSIST {ev['q']}, protections {ev['prot']}, "
            f"real time {time.time() - wall:.0f} s")
        tl.stop(); up(20)
    obst.clear()
    c.close(); up(5)
except Exception:
    import traceback; say(traceback.format_exc())
finally:
    log.close()
    if os.path.exists(TMP): os.remove(TMP)
    app.close()
