"""
Plot a Milestone 4 pose-sequence log: target vs measured position for every
commanded joint on one shared time axis, plus all tracking errors together.

Example:
    python -m src.plot_pose_log evidence/logs/mile4_pose_sequence.csv
    python -m src.plot_pose_log evidence/logs/mile4_pose_sequence.csv --out evidence/plots/pose_sequence.png
"""

import argparse
import csv
import json
import os
import sys
from collections import OrderedDict

import matplotlib

matplotlib.use("Agg")  # write files; no window needed
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# Validated categorical slots 1-3 (blue, orange, aqua), in fixed order.
JOINT_COLORS = ["#257de0", "#f47230", "#00b894"]
TEXT = "#333333"
TEXT_SECONDARY = "#6b6b6b"
GRID = "#e6e6e6"
HOLD_SHADE = "#f2f2f2"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", help="CSV written by src.pose_control")
    parser.add_argument("--out", help="Output PNG (default: evidence/plots/<log name>.png)")
    return parser.parse_args(argv)


def read_log(path):
    """Return (joints in log order, {joint: columns}, phases as [(name, t_start, t_end)])."""
    if not os.path.isfile(path):
        raise SystemExit(f"error: log not found: {path}")

    series = OrderedDict()
    phases = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        required = {"time", "phase", "joint", "target", "position", "error"}
        missing = required - set(reader.fieldnames or [])
        if missing:
            raise SystemExit(f"error: {path} is missing columns {sorted(missing)}")
        for row in reader:
            t = float(row["time"])
            joint = row["joint"]
            s = series.setdefault(joint, {"time": [], "target": [], "position": [], "error": []})
            s["time"].append(t)
            s["target"].append(float(row["target"]))
            s["position"].append(float(row["position"]))
            s["error"].append(float(row["error"]))

            if not phases or phases[-1][0] != row["phase"]:
                phases.append([row["phase"], t, t])
            else:
                phases[-1][2] = t

    if not series:
        raise SystemExit(f"error: {path} has no data rows")
    # Close each phase where the next one starts, so the bands touch.
    for i in range(len(phases) - 1):
        phases[i][2] = phases[i + 1][1]
    return list(series), series, phases


def read_meta(path):
    meta_path = path + ".meta.json"
    if not os.path.isfile(meta_path):
        return {}
    with open(meta_path) as f:
        return json.load(f)


def short_name(joint):
    """arm_right_shoulder_pitch_joint -> right shoulder pitch"""
    name = joint.removesuffix("_joint")
    for prefix in ("arm_", "leg_"):
        name = name.removeprefix(prefix)
    return name.replace("_", " ")


def shade_phases(ax, phases, label=False):
    for name, t0, t1 in phases:
        kind, _, pose = name.partition(":")
        if kind == "hold":
            ax.axvspan(t0, t1, color=HOLD_SHADE, zorder=0, linewidth=0)
        if label:
            text = pose if kind == "hold" else "move"
            ax.text((t0 + t1) / 2, 1.02, text, transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=8,
                    color=TEXT if kind == "hold" else TEXT_SECONDARY)


def style_axis(ax):
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#bdbdbd")
    ax.tick_params(colors=TEXT_SECONDARY, labelsize=8)


def plot(joints, series, phases, meta, out_path):
    if len(joints) > len(JOINT_COLORS):
        raise SystemExit(f"error: {len(joints)} joints; this plot supports up to {len(JOINT_COLORS)}")

    n = len(joints)
    fig, axes = plt.subplots(n + 1, 1, figsize=(10, 2.0 * n + 2.4), sharex=True,
                             gridspec_kw={"height_ratios": [1] * n + [1.1]})

    # One panel per joint: target dashed, measured solid, same joint color.
    for i, (ax, joint) in enumerate(zip(axes[:n], joints)):
        color = JOINT_COLORS[i]
        s = series[joint]
        shade_phases(ax, phases, label=(i == 0))
        ax.plot(s["time"], s["target"], color=color, linewidth=1.5, linestyle=(0, (4, 3)),
                label="target")
        ax.plot(s["time"], s["position"], color=color, linewidth=2, label="measured")
        ax.set_ylabel("rad", color=TEXT_SECONDARY, fontsize=8)
        ax.set_title(short_name(joint), loc="left", fontsize=10, color=TEXT,
                     fontweight="bold", pad=16 if i == 0 else 6)
        style_axis(ax)

    # Last panel: every joint's tracking error on one axis.
    ax = axes[n]
    shade_phases(ax, phases)
    ax.axhline(0, color="#9e9e9e", linewidth=0.8)
    for i, joint in enumerate(joints):
        s = series[joint]
        ax.plot(s["time"], s["error"], color=JOINT_COLORS[i], linewidth=1.5, label=short_name(joint))
    ax.set_ylabel("error (rad)", color=TEXT_SECONDARY, fontsize=8)
    ax.set_title("tracking error (target - measured)", loc="left", fontsize=10,
                 color=TEXT, fontweight="bold")
    ax.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), fontsize=8, frameon=False,
              ncol=n, labelcolor=TEXT, borderaxespad=0.2)
    ax.set_xlabel("simulation time (s)", color=TEXT_SECONDARY, fontsize=9)
    style_axis(ax)

    title = "Synchronized joint motion: " + " -> ".join(meta.get("sequence", [])) \
        if meta.get("sequence") else "Synchronized joint motion"
    fig.text(0.01, 0.985, title, ha="left", va="top", fontsize=12, color=TEXT, fontweight="bold")
    details = []
    if meta:
        gains = meta.get("gains", {})
        details.append(f"support: {meta.get('support_mode', '?')}")
        details.append(f"Kp {gains.get('Kp')}, Kd {gains.get('Kd')}, |u| <= {gains.get('control')} N*m")
        details.append(f"move {meta.get('move_time')} s, hold {meta.get('hold_time')} s (shaded)")
        details.append(f"status: {meta.get('status')}")
    else:
        details.append("hold phases shaded")
    fig.text(0.01, 0.955, "   |   ".join(details), ha="left", va="top", fontsize=8,
             color=TEXT_SECONDARY)
    key = [Line2D([], [], color=TEXT_SECONDARY, linewidth=1.5, linestyle=(0, (4, 3))),
           Line2D([], [], color=TEXT_SECONDARY, linewidth=2)]
    fig.legend(key, ["target (dashed)", "measured (solid)"], loc="upper right",
               bbox_to_anchor=(0.995, 0.99), ncol=2, fontsize=8, frameon=False,
               labelcolor=TEXT, handlelength=2.5)

    fig.tight_layout(rect=(0, 0, 1, 0.925))
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def main(argv=None):
    args = parse_args(argv)
    joints, series, phases = read_log(args.log)
    meta = read_meta(args.log)
    out = args.out or os.path.join("evidence", "plots",
                                   os.path.splitext(os.path.basename(args.log))[0] + ".png")
    plot(joints, series, phases, meta, out)
    print(f"plot: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
