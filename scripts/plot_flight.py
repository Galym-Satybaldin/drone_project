#!/usr/bin/env python3
"""Makes PNG graphs from a flight log (STAGE 4). Isaac Sim is not needed.

Usage (in a normal terminal):
    python3 scripts/plot_flight.py              # the newest log
    python3 scripts/plot_flight.py FILE.csv     # one log you choose

The PNG files go into the same folder as the CSV:
    flight_<date_time>_altitude.png, _speed.png, _attitude.png, _motors.png, _mode.png
"""
import csv
import glob
import os

import paths   # project paths from project.cfg
import sys

import matplotlib
matplotlib.use("Agg")                # no window needed
import matplotlib.pyplot as plt
import numpy as np

LOG_DIR = paths.LOGS
MODE_COLORS = {"HOVER": "#4C9BE8", "TRANSITION": "#F2A93B", "AUTO": "#F2A93B", "PLANE": "#5CB85C", "MISSION": "#9B59B6"}   # AUTO = old logs


def newest_log():
    files = glob.glob(os.path.join(LOG_DIR, "flight_*.csv"))
    if not files:
        sys.exit(f"No flight logs in {LOG_DIR}. Press Play in Drone Sim first.")
    return max(files, key=os.path.getmtime)


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"{path} has no data rows (the flight was too short).")
    cols = {}
    for k in rows[0]:
        vals = [r[k] for r in rows]
        try:
            cols[k] = np.array([float(v) if v != "" else np.nan for v in vals])
        except ValueError:
            cols[k] = np.array(vals)          # text columns: mode, transition_phase (auto_phase in old logs), status
    return cols


def shade_modes(ax, t, mode):
    """Coloured background: blue = HOVER, orange = TRANSITION (AUTO in old logs), purple = MISSION, green = PLANE."""
    start = 0
    for i in range(1, len(t) + 1):
        if i == len(t) or mode[i] != mode[start]:
            end = t[i] if i < len(t) else t[-1]
            ax.axvspan(t[start], end, color=MODE_COLORS.get(mode[start], "#CCCCCC"), alpha=0.12, lw=0)
            start = i


def figure(title, d, n=1):
    fig, axes = plt.subplots(n, 1, figsize=(11, 3.2 * n + 0.8), sharex=True, squeeze=False)
    axes = axes[:, 0]
    for ax in axes:
        shade_modes(ax, d["time_s"], d["mode"])
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel("time (s)")
    fig.suptitle(title)
    return fig, axes


def save(fig, base, name, out):
    fig.tight_layout()
    path = f"{base}_{name}.png"
    fig.savefig(path, dpi=110)
    plt.close(fig)
    out.append(path)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else newest_log()
    d = load(path)
    t = d["time_s"]
    base = os.path.splitext(path)[0]
    name = os.path.basename(base)
    out = []

    fig, (ax,) = figure(f"Altitude - {name}", d)
    ax.plot(t, d["altitude_m"], label="altitude")
    ax.set_ylabel("m")
    ax2 = ax.twinx()
    ax2.plot(t, d["climb_mps"], color="gray", lw=0.8, alpha=0.7, label="climb speed")
    ax2.set_ylabel("climb speed (m/s)")
    ax.legend(loc="upper left")
    ax2.legend(loc="upper right")
    save(fig, base, "altitude", out)

    fig, (ax,) = figure(f"Speed - {name}", d)
    ax.plot(t, d["airspeed_mps"], label="airspeed")
    ax.plot(t, d["ground_speed_mps"], label="ground speed (horizontal)")
    ax.set_ylabel("m/s")
    ax.legend(loc="upper left")
    save(fig, base, "speed", out)

    fig, (a1, a2) = figure(f"Attitude - {name}", d, 2)
    a1.plot(t, d["roll_deg"], label="roll")
    a1.plot(t, d["pitch_deg"], label="pitch")
    if "pitch_cmd_deg" in d:             # logs from Stage 4.2 on: what the controller asked for
        a1.plot(t, d["roll_cmd_deg"], "--", color="C0", lw=0.9, label="roll command")
        a1.plot(t, d["pitch_cmd_deg"], "--", color="C1", lw=0.9, label="pitch command")
    a1.plot(t, d["angle_of_attack_deg"], label="angle of attack", lw=0.8)
    a1.set_ylabel("deg")
    a1.legend(loc="upper left", ncol=5)
    a2.plot(t, d["yaw_deg"], color="purple", label="yaw (heading)")
    a2.set_ylabel("deg")
    a2.legend(loc="upper left")
    save(fig, base, "attitude", out)

    fig, (a1, a2) = figure(f"Motors - {name}", d, 2)
    for m in ("FL", "FR", "RL", "RR"):
        a1.plot(t, d[f"thrust_{m}_N"], label=f"lift motor {m}")
    a1.set_ylabel("thrust (N)")
    a1.legend(loc="upper left", ncol=4)
    a2.plot(t, d["pusher_thrust_N"], color="black", label="pusher thrust")
    a2.set_ylabel("thrust (N)")
    a3 = a2.twinx()
    a3.plot(t, d["pusher_throttle_pct"], color="red", lw=0.8, alpha=0.7, label="pusher throttle")
    a3.set_ylabel("throttle (%)")
    a3.set_ylim(-5, 105)
    a2.legend(loc="upper left")
    a3.legend(loc="upper right")
    save(fig, base, "motors", out)

    fig, (a1, a2) = figure(f"Mode and control surfaces - {name}", d, 2)
    levels = {"HOVER": 0, "TRANSITION": 1, "AUTO": 1, "PLANE": 2, "MISSION": 3}
    a1.step(t, [levels.get(m, np.nan) for m in d["mode"]], where="post", color="black", label="mode")
    a1.set_yticks([0, 1, 2, 3], ["HOVER", "TRANSITION", "PLANE", "MISSION"])
    a1.set_ylim(-0.5, 2.5)
    a4 = a1.twinx()
    a4.plot(t, d["transition_pct"], color="orange", label="transition % (weight carried by the wing)")
    a4.set_ylim(-5, 105)
    a4.set_ylabel("%")
    a4.legend(loc="upper left")
    for k, lab in (("aileron_L_deg", "aileron L"), ("aileron_R_deg", "aileron R"),
                   ("elevator_deg", "elevator"), ("rudder_deg", "rudder")):
        a2.plot(t, d[k], label=lab)
    a2.set_ylabel("surface angle (deg)")
    a2.legend(loc="upper left", ncol=4)
    save(fig, base, "mode", out)

    print(f"Log: {path}  ({len(t)} rows, {t[-1]:.1f} s)")
    for p in out:
        print("Saved:", p)


if __name__ == "__main__":
    main()
