#!/usr/bin/env python3
"""Stage 4.4: BEFORE / AFTER graphs against the CUAV Raefly VT240 Pro specs. Isaac Sim is not needed.

Usage (normal terminal):  python3 ~/drone_project/scripts/compare_vt240.py
Inputs  ~/drone_project/logs/vt240/ (made by test_vt240_compare.py)
Outputs in the same folder: compare_vt240_polar.png, compare_vt240_auto.png, compare_vt240_props.png,
        compare_vt240_summary.md
"""
import csv
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

DIR = os.path.expanduser("~/drone_project/logs/vt240")
COL = {"before": "#D9534F", "after": "#337AB7"}
p = lambda n: os.path.join(DIR, n)
SPEC = dict(stall=14.5 * (14.5 / 13.0) ** 0.5, cruise=18.0, vmax=30.0)   # stall 14.5 m/s at 13 kg -> at 14.5 kg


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


def result(tag):
    txt = open(p(f"{tag}_result.txt")).read()
    num = lambda pat: float(re.search(pat, txt).group(1))
    return dict(stall=num(r"stall ([\d.]+) m/s"), ld18=num(r"18 m/s: drag [\d.]+ N, L/D ([\d.]+)"),
                thr18=num(r"throttle (\d+)%, elevator"), elev18=num(r"elevator ([+-][\d.]+) deg \|"),
                best=num(r"best L/D [\d.]+ at ([\d.]+) m/s"), vmax=num(r"full-throttle level speed ([\d.]+)"),
                off=num(r"lift motors off at airspeed ([\d.]+)"), v1=num(r"lift motors may stop above ([\d.]+)"),
                cruise=num(r"cruise_speed in CONFIG ([\d.]+)"))


def main():
    tags = [t for t in ("before", "after") if os.path.exists(p(f"{t}_result.txt"))]
    R = {t: result(t) for t in tags}

    # ---------- 1. level flight at each speed
    fig, axs = plt.subplots(1, 3, figsize=(17, 5.2))
    for t in tags:
        d = load(p(f"{t}_polar.csv"))
        kw = dict(color=COL[t], label=t.upper())
        axs[0].plot(d["airspeed"], d["lift_drag"], **kw)
        axs[1].plot(d["airspeed"], d["drag_N"], **kw)
        axs[1].plot(d["airspeed"], d["full_thrust_N"], color=COL[t], ls="--", label=f"{t.upper()} full-throttle thrust")
        axs[2].plot(d["airspeed"], d["throttle_pct"], **kw)
        axs[2].plot(d["airspeed"], d["elevator_deg"], color=COL[t], ls=":", label=f"{t.upper()} elevator (deg)")
        for ax in axs:
            ax.axvline(R[t]["stall"], color=COL[t], lw=1, ls="-.", alpha=0.7)
    for ax in axs:
        ax.axvline(SPEC["stall"], color="k", lw=1.2, ls="-.", label=f"VT240 stall {SPEC['stall']:.1f} m/s (at 14.5 kg)")
        ax.axvline(SPEC["cruise"], color="green", lw=1.2, label="VT240 economical cruise 18 m/s")
        ax.axvline(SPEC["vmax"], color="purple", lw=1.2, label="VT240 max speed 30 m/s")
        ax.set_xlabel("airspeed (m/s)")
        ax.grid(True, alpha=0.3)
    axs[0].set_title("lift / drag in level flight (higher = more efficient)")
    axs[1].set_title("drag vs full-throttle thrust (crossing = top speed)")
    axs[1].set_ylim(0, 60)
    axs[2].set_title("level flight: throttle (%) and elevator (deg)")
    axs[2].axhspan(50, 70, color="green", alpha=0.08)
    axs[0].legend(fontsize=7, loc="lower center")
    axs[1].legend(fontsize=7, loc="upper left")
    axs[2].legend(fontsize=7, loc="center right")
    fig.suptitle("Level flight, calculated by the drone's own aerodynamic model (dash-dot coloured lines = model stall speed)")
    fig.tight_layout()
    fig.savefig(p("compare_vt240_polar.png"), dpi=100)
    plt.close(fig)

    # ---------- 2. AUTO transition: when do the lift motors stop
    fig, axs = plt.subplots(2, 1, figsize=(13, 7), sharex=True)
    for t in tags:
        d = load(p(f"{t}_auto.csv"))
        axs[0].plot(d["t"], d["airspeed"], color=COL[t], label=f"{t.upper()} airspeed")
        axs[1].plot(d["t"], d["lift_thrust"], color=COL[t], label=f"{t.upper()} lift motors, total thrust")
        off = np.where((d["t"] > 30) & (d["lift_thrust"] < 0.05))[0]
        if len(off):
            k = off[0]
            axs[0].plot(d["t"][k], d["airspeed"][k], "o", color=COL[t], ms=9)
            axs[0].annotate(f"{t.upper()}: lift motors off at {d['airspeed'][k]:.1f} m/s", (d["t"][k], d["airspeed"][k]),
                            xytext=(10, -25 if t == "after" else 10), textcoords="offset points", color=COL[t])
    axs[0].axhline(SPEC["stall"], color="k", ls="-.", lw=1, label="stall 15.3 m/s")
    axs[0].axhline(17.0, color="orange", lw=1.2, label="AFTER: lift motors may not stop below 17 m/s")
    axs[0].set_ylabel("airspeed (m/s)")
    axs[1].set_ylabel("thrust (N)")
    axs[1].set_xlabel("time (s)")
    for ax in axs:
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8, loc="upper left")
    fig.suptitle("AUTO: take off, climb, transition to plane flight")
    fig.tight_layout()
    fig.savefig(p("compare_vt240_auto.png"), dpi=100)
    plt.close(fig)

    # ---------- 3. propeller parking
    fig = plt.figure(figsize=(16, 9))
    gs = fig.add_gridspec(2, 2, height_ratios=(1, 1.15))
    for j, t in enumerate(tags):
        d = load(p(f"{t}_auto.csv"))
        ax = fig.add_subplot(gs[0, j])
        off = np.where((d["t"] > 30) & (d["lift_thrust"] < 0.05))[0]
        t0 = d["t"][off[0]] if len(off) else 0
        sel = d["t"] >= t0 - 2
        for n in ("front_left", "front_right", "rear_left", "rear_right"):
            ax.plot(d["t"][sel] - t0, d[f"blade_prop_{n}"][sel], label=n.replace("_", " "))
        ax.axhspan(-2, 2, color="green", alpha=0.15, label="parked (along the boom)")
        ax.set_ylim(-95, 95)
        ax.set_yticks([-90, -45, 0, 45, 90])
        ax.set_title(f"{t.upper()}: blade angle to the boom after the lift motors stop")
        ax.set_xlabel("seconds after the lift motors stopped")
        ax.set_ylabel("deg (0 = front-to-back)")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
        if os.path.exists(p(f"{t}_props.png")):
            ax = fig.add_subplot(gs[1, j])
            ax.imshow(plt.imread(p(f"{t}_props.png"))[60:660, 60:1220])
            ax.set_title(f"{t.upper()}: seen from above, 15 s after the lift motors stopped")
            ax.axis("off")
    fig.tight_layout()
    fig.savefig(p("compare_vt240_props.png"), dpi=90)
    plt.close(fig)

    # ---------- 4. table against the specs
    rows = [("stall speed at 14.5 kg (m/s)", f"{SPEC['stall']:.1f} (14.5 at 13 kg)", "stall"),
            ("cruise speed in CONFIG (m/s)", "18 (economical)", "cruise"),
            ("speed of best lift/drag (m/s)", "18 (economical)", "best"),
            ("lift/drag at 18 m/s", "-", "ld18"),
            ("throttle for level flight at 18 m/s (%)", "50-70 (your target)", "thr18"),
            ("elevator at 18 m/s (deg)", "about 0", "elev18"),
            ("top speed, full throttle, level (m/s)", "30", "vmax"),
            ("lift motors may stop above (m/s)", "about 17", "v1"),
            ("lift motors really stopped at (m/s)", "> 17", "off")]
    lines = ["| value | VT240 spec | BEFORE | AFTER |", "|---|---|---|---|"]
    for name, spec, k in rows:
        lines.append(f"| {name} | {spec} | " + " | ".join(f"{R[t][k]:g}" for t in tags) + " |")
    md = "\n".join(lines)
    open(p("compare_vt240_summary.md"), "w").write("# VT240 Pro: specs vs model, BEFORE / AFTER\n\n" + md + "\n")
    print(md)
    for n in ("compare_vt240_polar.png", "compare_vt240_auto.png", "compare_vt240_props.png", "compare_vt240_summary.md"):
        print("Saved:", p(n))


if __name__ == "__main__":
    main()
