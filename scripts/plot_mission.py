#!/usr/bin/env python3
"""STAGE 4.8: planned vs flown mission path. Normal python3 (no Isaac Sim needed).

Usage:
    python3 scripts/plot_mission.py FLIGHT.csv MISSION.json [OUT_PREFIX]
FLIGHT.csv = a flight log from logs/ (or logs/missions/*_frames.csv from test_missions.py).
It needs the columns time_s, x_m, y_m, z_m, mission_phase, cross_track_m (and mission_target_alt_m if there).
Buildings: logs/missions/buildings.json (written by test_missions.py) is drawn when it exists.

Makes OUT_PREFIX_mission.png: top view (planned route + flown path + buildings), altitude over time,
cross-track error over time. Returns / prints the accuracy numbers.
"""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import paths   # project paths from project.cfg

PHASE_COLORS = {"TAKEOFF": "#4C9BE8", "CLIMB": "#7FB3E8", "TRANSITION": "#F2A93B", "NAV": "#5CB85C",
                "RETURN": "#2E8B57", "BACK_TRANSITION": "#F2A93B", "HOME": "#7FB3E8", "LAND": "#4C9BE8"}


def load(csv_path):
    rows = list(csv.DictReader(open(csv_path, newline="")))
    num = lambda k: np.array([float(r[k]) if r.get(k) not in (None, "") else np.nan for r in rows])
    return dict(t=num("time_s"), x=num("x_m"), y=num("y_m"), z=num("z_m"), xt=num("cross_track_m"), wp=num("mission_wp"),
                alt_cmd=num("mission_target_alt_m") if rows and "mission_target_alt_m" in rows[0] else None,
                phase=np.array([r.get("mission_phase", "") for r in rows]))


def legs(d, mission, home, min_leg=250.0):
    """Per-leg numbers. Returns (straight mask, list of (turn angle deg, overshoot m) for every leg).
    straight = following a leg (NAV / RETURN) after the turn onto it has settled (back within 2 m of the line after the
    overshoot), track within 5 deg of the leg direction, next corner > 100 m away, leg at least min_leg long.
    A corner right after a short leg (< min_leg) is half of a U-turn: its turn angle is given as 180.
    overshoot = after the plane first crosses the leg line, the largest error on the far side."""
    wp = [np.array(w[:2], float) for w in mission["waypoints"]]
    ph, n = d["phase"], len(d["t"])
    wpi = d.get("wp")
    key = np.array([f"{a}{b}" for a, b in zip(ph, wpi)])
    straight, over, u_prev, L_prev = np.zeros(n, bool), [], None, 1e9
    vx, vy = np.gradient(d["x"]), np.gradient(d["y"])
    track = np.arctan2(vy, vx)
    j = 0
    while j < n:
        k = j
        while k < n and key[k] == key[j]:
            k += 1
        if ph[j] in ("NAV", "RETURN"):
            i = int(wpi[j]) - 1
            B = wp[min(i, len(wp) - 1)]
            if ph[j] == "NAV":
                A = wp[i - 1] if i > 0 else np.array([d["x"][j], d["y"][j]])
            else:                            # RETURN: from the last waypoint, or from where ABORT was pressed
                A = wp[-1] if i + 1 >= len(wp) else np.array([d["x"][j], d["y"][j]])
                B = np.array(home[:2], float)
            u = (B - A) / max(float(np.linalg.norm(B - A)), 1e-6)
            turn = 0.0 if u_prev is None else math.degrees(math.acos(float(np.clip(u @ u_prev, -1, 1))))
            L = float(np.linalg.norm(B - A))
            if L_prev < min_leg:             # after a short leg (part of a U-turn): count it as a U-turn
                turn = max(turn, 180.0)
            u_prev, L_prev = u, L
            seg = slice(j, k)
            err = np.angle(np.exp(1j * (track[seg] - math.atan2(u[1], u[0]))))
            rest = np.hypot(B[0] - d["x"][seg], B[1] - d["y"][seg])
            straight[seg] = (np.abs(err) < math.radians(5)) & (rest > 100.0)
            xt = d["xt"][seg].copy()
            xt[0] = np.nan                   # the first frame still has the cross-track of the old leg
            big = np.where(np.abs(np.nan_to_num(xt)) > 2.0)[0]
            settle = 0                       # the turn is over once the plane is back within 2 m after the overshoot
            if len(big):
                s0 = np.sign(xt[big[0]])
                cross = np.where(np.sign(np.nan_to_num(xt)) == -s0)[0]
                if len(cross):
                    peak = cross[0] + int(np.nanargmax(-s0 * xt[cross[0]:]))
                    over.append((turn, float(-s0 * xt[peak])))
                    back = np.where(np.abs(xt[peak:]) < 2.0)[0]
                    settle = peak + int(back[0]) if len(back) else k - j
                else:
                    over.append((turn, 0.0))
                    settle = k - j
            straight[j:j + settle] = False
            if L < min_leg:                  # too short to ever fly straight (turn-ahead + overshoot)
                straight[seg] = False
        j = k
    return straight, over


def accuracy(d, straight=None):
    """Cross-track error while following the waypoints (NAV + RETURN). straight = mask of frames away from turns."""
    nav = np.isin(d["phase"], ("NAV", "RETURN")) & np.isfinite(d["xt"])
    out = {}
    for name, m in (("all", nav), ("straight", nav & straight if straight is not None else None)):
        if m is None or not np.any(m):
            continue
        e = np.abs(d["xt"][m])
        out[name] = dict(mean=float(np.mean(e)), p95=float(np.percentile(e, 95)), max=float(np.max(e)))
    return out


def plot(d, mission, out_png, buildings=None, home=None, title=None, straight=None):
    wp = np.array(mission["waypoints"], float)
    fig = plt.figure(figsize=(15, 11))
    ax = fig.add_subplot(2, 2, (1, 3))
    if buildings:
        for b in buildings:
            x0, y0, x1, y1, top = b[1], b[2], b[4], b[5], b[6]
            ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color="0.55" if top > 120 else "0.8", lw=0))
    if home is None:
        home = np.array([d["x"][0], d["y"][0]])
    route = np.vstack([home[:2], wp[:, :2], home[:2]])
    ax.plot(route[:, 0], route[:, 1], "k--", lw=1.2, label="planned route")
    ax.plot(wp[:, 0], wp[:, 1], "o", color="orange", ms=9, label="waypoints")
    for i, w in enumerate(wp):
        ax.annotate(str(i + 1), (w[0], w[1]), textcoords="offset points", xytext=(6, 6), fontsize=10, weight="bold")
    for ph, col in PHASE_COLORS.items():
        m = d["phase"] == ph
        if np.any(m):
            ax.plot(np.where(m, d["x"], np.nan), np.where(m, d["y"], np.nan), "-", lw=1.8, color=col, label=f"flown: {ph}")
    ax.plot(home[0], home[1], "s", color="green", ms=10, label="home")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("top view (dark grey = buildings over 120 m)")
    ax.legend(fontsize=7, loc="upper left")

    a2 = fig.add_subplot(2, 2, 2)
    a2.plot(d["t"], d["z"], label="flown altitude")
    if d["alt_cmd"] is not None:
        a2.plot(d["t"], d["alt_cmd"], "k--", lw=1, label="target altitude")
    if buildings:
        a2.axhline(max(b[6] for b in buildings), color="r", ls=":", label="tallest building")
    a2.set_ylabel("altitude (m)")
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8)
    a3 = fig.add_subplot(2, 2, 4, sharex=a2)
    nav = np.isin(d["phase"], ("NAV", "RETURN"))
    a3.plot(d["t"][nav], d["xt"][nav], ".", ms=1.5, color="tab:purple", label="cross-track error (NAV + RETURN)")
    if straight is not None:
        a3.plot(d["t"][nav & straight], d["xt"][nav & straight], ".", ms=1.5, color="tab:green", label="on straight parts")
    a3.axhline(0, color="k", lw=0.8)
    a3.set_ylabel("cross-track error (m, + = left)")
    a3.set_xlabel("time (s)")
    a3.grid(alpha=0.3)
    a3.legend(fontsize=8, markerscale=4)
    for ax_ in (a2, a3):
        prev, t0 = None, None
        for t, ph in zip(d["t"], d["phase"]):
            if ph != prev:
                if prev in PHASE_COLORS:
                    ax_.axvspan(t0, t, color=PHASE_COLORS[prev], alpha=0.08)
                prev, t0 = ph, t
    acc = accuracy(d, straight)
    txt = "  ".join(f"{k}: mean {v['mean']:.1f} m, 95% {v['p95']:.1f} m, max {v['max']:.1f} m" for k, v in acc.items())
    fig.suptitle((title or mission.get("name", "mission")) + "\ncross-track " + txt)
    fig.tight_layout()
    fig.savefig(out_png, dpi=85)
    plt.close(fig)
    return acc


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    d = load(sys.argv[1])
    mission = json.load(open(sys.argv[2]))
    out = (sys.argv[3] if len(sys.argv) > 3 else os.path.splitext(sys.argv[1])[0]) + "_mission.png"
    bp = paths.log("missions", "buildings.json")
    acc = plot(d, mission, out, json.load(open(bp)) if os.path.exists(bp) else None)
    print("Saved:", out)
    print(json.dumps(acc, indent=1))
