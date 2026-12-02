#!/usr/bin/env python3
"""Stage 4.2: BEFORE / AFTER comparison of the hover controller. Isaac Sim is not needed.

Usage (in a normal terminal):
    python3 ~/drone_project/scripts/compare_flights.py                 # uses logs/hover_compare/
    python3 ~/drone_project/scripts/compare_flights.py MY_FLIGHT.csv   # also adds your own flight logs to the table

Inputs in ~/drone_project/logs/hover_compare/ (made by test_hover_compare.py):
    before_*.csv / after_*.csv : the same scripted flight with the old and the new controller
    before_manual.csv          : your own flight with the old controller (optional)
Outputs in the same folder: compare_maneuver.png, compare_step.png, compare_summary.png, compare_auto.png,
    compare_summary.md (the numbers)
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

DIR = os.path.expanduser("~/drone_project/logs/hover_compare")
COL = {"before": "#D9534F", "after": "#337AB7", "manual": "#999999"}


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


def smooth(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(np.pad(x, (n // 2, n - 1 - n // 2), mode="edge"), k, mode="valid")


def accel(t, vx, vy, win_s=0.25):
    """Horizontal acceleration (m/s2) from horizontal speed, smoothed over win_s."""
    dt = float(np.median(np.diff(t)))
    n = max(1, int(round(win_s / dt)))
    vx, vy = smooth(vx, n), smooth(vy, n)
    return smooth(np.hypot(np.gradient(vx, t), np.gradient(vy, t)), n)


def from_log(path):
    """A flight log (20 Hz CSV). Speed and acceleration come from the positions. Only HOVER rows count."""
    d = load(path)
    t = d["time_s"]
    vx, vy = np.gradient(d["x_m"], t), np.gradient(d["y_m"], t)
    h = d["mode"] == "HOVER"
    a = accel(t, vx, vy)
    yaw_rate = np.abs(np.gradient(np.degrees(np.unwrap(np.radians(d["yaw_deg"]))), t))
    return dict(t=t, speed=np.hypot(vx, vy), pitch=d["pitch_deg"], roll=d["roll_deg"], acc=a, hover=h,
                yaw_rate=smooth(yaw_rate, 5), seg=None)


def from_frames(path):
    """test_hover_compare.py frames: every physics frame (60 Hz) with the speed and the segment name."""
    d = load(path)
    t = d["t"]
    h = np.char.startswith(d["status"].astype(str), "HOVER")
    yaw_rate = np.abs(np.gradient(np.degrees(np.unwrap(np.radians(d["yaw"]))), t))
    return dict(t=t, speed=np.hypot(d["vx"], d["vy"]), pitch=d["pitch"], roll=d["roll"], acc=accel(t, d["vx"], d["vy"]),
                hover=h, seg=d["segment"], yaw_rate=smooth(yaw_rate, 12), pitch_cmd=d["pitch_cmd"], roll_cmd=d["roll_cmd"])


def metrics(f):
    h = f["hover"]
    m = {"max nose-down pitch (deg)": -np.nanmin(f["pitch"][h]),
         "max nose-up pitch (deg)": np.nanmax(f["pitch"][h]),
         "max roll (deg)": np.nanmax(np.abs(f["roll"][h])),
         "max hover speed (m/s)": np.nanmax(f["speed"][h]),
         "max horizontal accel (m/s2)": np.nanmax(f["acc"][h]),
         "max yaw rate (deg/s)": np.nanmax(f["yaw_rate"][h])}
    seg = f["seg"]
    if seg is not None:
        fw = seg == "forward"
        st = seg == "forward_stop"
        steady = np.mean(f["speed"][fw][-120:])
        m["speed overshoot (%)"] = 100 * (np.max(f["speed"][fw]) - steady) / steady
        m["braking: max nose-up (deg)"] = np.nanmax(f["pitch"][st])
        i0 = np.argmax(st)
        stop = np.where(st & (f["speed"] < 0.2))[0]
        m["braking: time to stop (s)"] = f["t"][stop[0]] - f["t"][i0] if len(stop) else np.nan
        m["braking: start speed (m/s)"] = f["speed"][i0]
    return m


def step_metrics(path):
    d = load(path)
    out = {}
    for ax in ("roll", "pitch"):
        sel = d["step"] == f"{ax} +5"
        t, y = d["t"][sel] - d["t"][sel][0], d[ax][sel]
        y0, cmd = y[0], 5.0
        r = (y - y0) / (cmd - y0)
        out[f"{ax} step overshoot (%)"] = max(0.0, 100 * (np.max(r) - 1))
        out[f"{ax} step rise time 10-90% (s)"] = t[np.argmax(r >= 0.9)] - t[np.argmax(r >= 0.1)]
        bad = np.where(np.abs(r - 1) > 0.05)[0]
        out[f"{ax} step settle 5% (s)"] = t[bad[-1]] if len(bad) else 0.0
    return out


def main():
    p = lambda n: os.path.join(DIR, n)
    runs = {}
    for tag in ("before", "after"):
        if os.path.exists(p(f"{tag}_frames.csv")):
            runs[tag] = from_frames(p(f"{tag}_frames.csv"))
    if not runs:
        sys.exit(f"No test data in {DIR}. Run test_hover_compare.py first.")
    table = {}
    if os.path.exists(p("before_manual.csv")):
        table["your flight, BEFORE"] = metrics(from_log(p("before_manual.csv")))
    for tag, f in runs.items():
        table[f"scripted, {tag.upper()}"] = metrics(f)
        if os.path.exists(p(f"{tag}_step.csv")):
            table[f"scripted, {tag.upper()}"].update(step_metrics(p(f"{tag}_step.csv")))
    for extra in sys.argv[1:]:
        table[os.path.basename(extra)] = metrics(from_log(extra))

    # ---------- 1. the scripted flight: before vs after
    fig, axs = plt.subplots(4, 1, figsize=(13, 12), sharex=True)
    for tag, f in runs.items():
        kw = dict(color=COL[tag], lw=1.2, label=tag.upper())
        axs[0].plot(f["t"], f["speed"], **kw)
        axs[1].plot(f["t"], f["pitch"], **kw)
        axs[2].plot(f["t"], f["roll"], **kw)
        axs[3].plot(f["t"], f["acc"], **kw)
    for ax, lab in zip(axs, ("horizontal speed (m/s)", "pitch (deg, + = nose up)", "roll (deg)", "horizontal accel (m/s2)")):
        ax.set_ylabel(lab)
        ax.grid(True, alpha=0.3)
    axs[1].axhline(8, color="k", ls=":", lw=0.8)
    axs[1].axhline(-4, color="k", ls=":", lw=0.8)
    f = runs.get("after") or next(iter(runs.values()))
    seg = f["seg"]
    edges = [0] + [i for i in range(1, len(seg)) if seg[i] != seg[i - 1]]
    for i in edges:
        for ax in axs:
            ax.axvline(f["t"][i], color="k", lw=0.4, alpha=0.4)
        axs[0].text(f["t"][i] + 0.2, axs[0].get_ylim()[1] * 0.92, seg[i], fontsize=8, rotation=90, va="top")
    axs[0].legend(loc="upper right")
    axs[-1].set_xlabel("time (s)")
    fig.suptitle("Same scripted hover flight: BEFORE (old controller) vs AFTER (quadplane controller)\n"
                 "joystick: forward 12 s, release, right 8 s, release, back 8 s, release, yaw right 5 s")
    fig.tight_layout()
    fig.savefig(p("compare_maneuver.png"), dpi=110)
    plt.close(fig)

    # ---------- 2. attitude step response: commanded vs actual
    fig, axs = plt.subplots(2, 2, figsize=(13, 7), sharey=True)
    for j, tag in enumerate(("before", "after")):
        if not os.path.exists(p(f"{tag}_step.csv")):
            continue
        d = load(p(f"{tag}_step.csv"))
        for i, ax_name in enumerate(("roll", "pitch")):
            ax = axs[i, j]
            ax.plot(d["t"], d[f"{ax_name}_cmd"], "k--", lw=1.2, label="commanded")
            ax.plot(d["t"], d[ax_name], color=COL[tag], lw=1.6, label="actual")
            sm = step_metrics(p(f"{tag}_step.csv"))
            ax.set_title(f"{tag.upper()}: {ax_name} step 5 deg - overshoot {sm[f'{ax_name} step overshoot (%)']:.1f}%, "
                         f"rise {sm[f'{ax_name} step rise time 10-90% (s)']:.2f} s")
            ax.set_ylabel(f"{ax_name} (deg)")
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right")
    for ax in axs[1]:
        ax.set_xlabel("time (s)")
    fig.suptitle("Attitude step response (the tilt command jumps by 5 deg with no smoothing)")
    fig.tight_layout()
    fig.savefig(p("compare_step.png"), dpi=110)
    plt.close(fig)

    # ---------- 3. summary bars
    keys = ["max nose-down pitch (deg)", "max nose-up pitch (deg)", "max roll (deg)", "max hover speed (m/s)",
            "max horizontal accel (m/s2)", "max yaw rate (deg/s)", "braking: max nose-up (deg)",
            "pitch step rise time 10-90% (s)", "pitch step overshoot (%)"]
    names = list(table)
    fig, axs = plt.subplots(3, 3, figsize=(14, 10))
    for ax, k in zip(axs.flat, keys):
        vals = [table[n].get(k, np.nan) for n in names]
        cols = [COL["manual"] if "your" in n else COL["before"] if "BEFORE" in n else COL["after"] if "AFTER" in n
                else "#5CB85C" for n in names]
        bars = ax.bar(range(len(names)), vals, color=cols)
        for b, v in zip(bars, vals):
            if not np.isnan(v):
                ax.text(b.get_x() + b.get_width() / 2, b.get_height(), f"{v:.1f}", ha="center", va="bottom", fontsize=9)
        ax.set_xticks(range(len(names)), [n.replace(", ", "\n") for n in names], fontsize=8)
        ax.set_title(k, fontsize=10)
        if "overshoot" in k:
            ax.set_ylim(0, max(5.0, np.nanmax(vals) * 1.2))
        ax.grid(True, axis="y", alpha=0.3)
    fig.suptitle("Hover: BEFORE vs AFTER (grey = your own flight with the old controller)")
    fig.tight_layout()
    fig.savefig(p("compare_summary.png"), dpi=110)
    plt.close(fig)

    # ---------- 4. AUTO flight: the transition must still work
    fig, axs = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for tag in ("before", "after"):
        if not os.path.exists(p(f"{tag}_auto.csv")):
            continue
        d = load(p(f"{tag}_auto.csv"))
        kw = dict(color=COL[tag], label=tag.upper())
        axs[0].plot(d["time_s"], d["airspeed_mps"], **kw)
        axs[1].plot(d["time_s"], d["pitch_deg"], **kw)
        axs[2].plot(d["time_s"], d["transition_pct"], **kw)
    for ax, lab in zip(axs, ("airspeed (m/s)", "pitch (deg)", "transition %")):
        ax.set_ylabel(lab)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper left")
    axs[-1].set_xlabel("time (s)")
    fig.suptitle("AUTO: take off -> PLANE -> HOVER button (transition must still work)")
    fig.tight_layout()
    fig.savefig(p("compare_auto.png"), dpi=110)
    plt.close(fig)

    # ---------- table
    allk = []
    for n in names:
        allk += [k for k in table[n] if k not in allk]
    lines = ["| value | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for k in allk:
        lines.append(f"| {k} | " + " | ".join("-" if np.isnan(table[n].get(k, np.nan)) else f"{table[n][k]:.2f}"
                                             for n in names) + " |")
    md = "\n".join(lines)
    open(p("compare_summary.md"), "w").write("# Hover BEFORE / AFTER\n\n" + md + "\n")
    print(md)
    for n in ("compare_maneuver.png", "compare_step.png", "compare_summary.png", "compare_auto.png", "compare_summary.md"):
        print("Saved:", p(n))


if __name__ == "__main__":
    main()
