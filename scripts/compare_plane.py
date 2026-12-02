#!/usr/bin/env python3
"""Stage 4.3: BEFORE / AFTER graphs for plane mode. Isaac Sim is not needed.

Usage (normal terminal):  python3 ~/drone_project/scripts/compare_plane.py
Inputs  ~/drone_project/logs/plane_fix/: before_plane_frames.csv, after_plane_frames.csv (test_plane_compare.py),
        before_manual.csv (your own flight log, optional)
Outputs in the same folder: compare_plane_flight.png, compare_pusher.png, compare_plane_summary.png, compare_plane_summary.md
"""
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

DIR = os.path.expanduser("~/drone_project/logs/plane_fix")
COL = {"before": "#D9534F", "after": "#337AB7"}
p = lambda n: os.path.join(DIR, n)


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    out = {}
    for k in rows[0]:
        v = [r[k] for r in rows]
        try:
            out[k] = np.array([float(x) if x not in ("", "nan") else np.nan for x in v])
        except ValueError:
            out[k] = np.array(v)
    return out


def segments(d):
    s = d["segment"]
    edges = [0] + [i for i in range(1, len(s)) if s[i] != s[i - 1]] + [len(s)]
    return [(s[a], a, b) for a, b in zip(edges[:-1], edges[1:])]


def old_pusher(power, v):           # model before Stage 4.3
    return np.where(power < 1e-4, 0.0, 80.0 * power * np.maximum(0.0, 1 - np.maximum(v, 0) / (36.0 * np.sqrt(power))))


def new_pusher(power, v, static=80.0, d=0.513, ct0=0.11, j0=0.95, rho=1.225):   # Stage 4.3 (CONFIG values)
    n_max = math.sqrt(static / (rho * d ** 4 * ct0))
    j = np.maximum(v, 0) / (np.maximum(power, 1e-6) * n_max * d)
    return static * power ** 2 * np.maximum(0.0, 1 - (j / j0) ** 2)


def main():
    runs = {t: load(p(f"{t}_plane_frames.csv")) for t in ("before", "after") if os.path.exists(p(f"{t}_plane_frames.csv"))}
    if not runs:
        raise SystemExit(f"No test data in {DIR}. Run test_plane_compare.py first.")

    # ---------- 1. the scripted flight
    fig, axs = plt.subplots(5, 1, figsize=(14, 15), sharex=True)
    for tag, d in runs.items():
        kw = dict(color=COL[tag], lw=1.3, label=tag.upper())
        axs[0].plot(d["t"], d["z"] - d["z"][0], **kw)
        axs[1].plot(d["t"], d["roll"], **kw)
        axs[2].plot(d["t"], d["elevator"], **kw)
        axs[3].plot(d["t"], d["airspeed"], **kw)
        axs[4].plot(d["t"], d["throttle"], **kw)
        axs[4].plot(d["t"], d["pusher_thrust"], color=COL[tag], lw=0.8, ls="--", label=f"{tag.upper()} pusher thrust (N)")
    labels = ("height change (m)", "roll (deg)", "elevator (deg)", "airspeed (m/s)", "throttle (%) / thrust (N)")
    for ax, lab in zip(axs, labels):
        ax.set_ylabel(lab)
        ax.grid(True, alpha=0.3)
    axs[2].axhspan(-3, 3, color="green", alpha=0.08, label="real planes: about 0-3 deg")
    d = runs.get("after") or next(iter(runs.values()))
    for name, a, b in segments(d):
        for ax in axs:
            ax.axvline(d["t"][a], color="k", lw=0.4, alpha=0.4)
        axs[0].text(d["t"][a] + 0.3, 0.97, name, transform=axs[0].get_xaxis_transform(), fontsize=8, rotation=90, va="top")
    for ax in axs:
        ax.legend(loc="lower left", fontsize=8)
    axs[-1].set_xlabel("time (s)")
    fig.suptitle("Same scripted PLANE flight: BEFORE vs AFTER (joystick centred = wings level + hold altitude)")
    fig.tight_layout()
    fig.savefig(p("compare_plane_flight.png"), dpi=100)
    plt.close(fig)

    # ---------- 2. pusher thrust vs airspeed
    v = np.linspace(0, 30, 200)
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.5), sharey=True)
    for ax, fn, title in ((axs[0], old_pusher, "BEFORE: old model"), (axs[1], new_pusher, "AFTER: propeller model (thrust from rpm and advance ratio)")):
        for thr in (0.5, 0.6, 0.7, 0.8, 1.0):
            ax.plot(v, fn(thr, v), label=f"throttle {100 * thr:.0f}%")
        ax.plot([22], [18.4], "ko", ms=8, label="drag in level cruise at 22 m/s (18.4 N)")
        ax.set_title(title)
        ax.set_xlabel("airspeed (m/s)")
        ax.grid(True, alpha=0.3)
        ax.set_ylim(0, 85)
    axs[0].set_ylabel("pusher thrust (N)")
    if os.path.exists(p("before_manual.csv")):
        m = load(p("before_manual.csv"))
        sel = m["mode"] == "PLANE"
        axs[0].scatter(m["airspeed_mps"][sel][::10], m["pusher_thrust_N"][sel][::10], s=6, c="gray", alpha=0.5,
                       label="your flight (72-77% throttle)")
    for ax in axs:
        ax.legend(fontsize=8, loc="upper right")
    fig.suptitle("Pusher thrust: level cruise needs 76% (old) and 68% (new). The new model gives the right shape: "
                 "thrust falls to zero at the propeller's pitch speed")
    fig.tight_layout()
    fig.savefig(p("compare_pusher.png"), dpi=100)
    plt.close(fig)

    # ---------- 3. numbers per segment
    names = [n for n, _, _ in segments(d)]
    table = {}
    for tag, r in runs.items():
        for name, a, b in segments(r):
            z, roll = r["z"][a:b], r["roll"][a:b]
            after_t = r["t"][a:b] - r["t"][a]
            lev = np.where(np.abs(roll) > 2.0)[0]
            table[(tag, name)] = dict(dz=z[-1] - z[0], worst=(z - z[0])[np.argmax(np.abs(z - z[0]))],
                                      elev=float(np.mean(r["elevator"][a:b])), thr=float(r["throttle"][b - 1]),
                                      level=float(after_t[lev[-1]]) if len(lev) and name.startswith("release") else np.nan,
                                      air=float(r["airspeed"][b - 1]))
    lines = ["| segment | height change BEFORE (m) | AFTER (m) | elevator BEFORE (deg) | AFTER (deg) | airspeed at end BEFORE | AFTER |",
             "|---|---|---|---|---|---|---|"]
    for n in names:
        b, a = table.get(("before", n)), table.get(("after", n))
        if not (a and b):
            continue
        lines.append(f"| {n} | {b['dz']:+.1f} | {a['dz']:+.1f} | {b['elev']:+.1f} | {a['elev']:+.1f} | {b['air']:.1f} | {a['air']:.1f} |")
    md = "\n".join(lines)
    open(p("compare_plane_summary.md"), "w").write("# Plane mode BEFORE / AFTER (scripted flight)\n\n" + md + "\n")
    print(md)

    fig, axs = plt.subplots(1, 2, figsize=(14, 5))
    x = np.arange(len(names))
    for i, tag in enumerate(("before", "after")):
        if tag not in runs:
            continue
        axs[0].bar(x + (i - 0.5) * 0.38, [table[(tag, n)]["dz"] for n in names], 0.38, color=COL[tag], label=tag.upper())
        axs[1].bar(x + (i - 0.5) * 0.38, [table[(tag, n)]["elev"] for n in names], 0.38, color=COL[tag], label=tag.upper())
    for ax, t in zip(axs, ("height change in each part of the flight (m)", "mean elevator angle (deg)")):
        ax.set_xticks(x, names, rotation=45, ha="right", fontsize=8)
        ax.set_title(t)
        ax.grid(True, axis="y", alpha=0.3)
        ax.legend()
        ax.axhline(0, color="k", lw=0.6)
    fig.tight_layout()
    fig.savefig(p("compare_plane_summary.png"), dpi=100)
    plt.close(fig)
    for n in ("compare_plane_flight.png", "compare_pusher.png", "compare_plane_summary.png", "compare_plane_summary.md"):
        print("Saved:", p(n))


if __name__ == "__main__":
    main()
