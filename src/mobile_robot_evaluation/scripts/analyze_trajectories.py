#!/usr/bin/env python3

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path.home() / "memoire/resultats/campagne"
OUTPUT = ROOT / "analyse/figures"
OUTPUT.mkdir(parents=True, exist_ok=True)

COLORS = {
    "N1": "#2878A5",
    "N2": "#E99035",
    "N3": "#39865C",
    "human": "#C44E52"
}

SELECTED = {
    ("N1", "S1"): "R04",
    ("N1", "S2"): "R01",
    ("N2", "S1"): "R03",
    ("N2", "S2"): "R04",
    ("N3", "S1"): "R02",
    ("N3", "S2"): "R05"
}

plt.rcParams.update({
    "font.size": 11,
    "axes.labelsize": 12,
    "legend.fontsize": 10,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "svg.fonttype": "none"
})


def load_mission(level, scenario, repetition):

    run_id = f"CAMP_{level}_{scenario}_{repetition}"
    directory = ROOT / level / scenario / run_id

    with (directory / "mission_result.json").open() as f:
        result = json.load(f)

    start = float(result["start_sim_time"])
    end = float(result["end_sim_time"])

    with (directory / "raw_data.csv").open() as f:
        rows = [
            row for row in csv.DictReader(f)
            if start <= float(row["sim_time_s"]) <= end
        ]

    if not rows:
        raise RuntimeError(f"Aucune donnee : {run_id}")

    data = {}

    for key in (
        "sim_time_s", "robot_x", "robot_y",
        "robot_speed", "cmd_linear",
        "human_x", "human_y",
        "table_x", "table_y",
        "human_center_distance",
        "human_clearance_m", "speed_factor"
    ):
        data[key] = np.array(
            [float(row[key]) for row in rows]
        )

    data["time"] = data["sim_time_s"] - start
    data["state"] = np.array(
        [row["behavior_state"] for row in rows]
    )

    return data, result


def save(fig, name):

    fig.tight_layout()

    for extension in ("png", "svg"):
        fig.savefig(
            OUTPUT / f"{name}.{extension}",
            dpi=300,
            bbox_inches="tight",
            facecolor="white"
        )

    plt.close(fig)
    print(f"Figure generee : {name}")


def style(ax):

    ax.grid(
        True,
        linestyle="--",
        alpha=0.25
    )

    ax.set_axisbelow(True)


# Trajectoires comparatives S1 et S2.

for scenario, number in (("S1", "11"), ("S2", "12")):

    fig, ax = plt.subplots(figsize=(9, 5.5))

    for level in ("N1", "N2", "N3"):

        repetition = SELECTED[(level, scenario)]
        data, _ = load_mission(
            level, scenario, repetition
        )

        x = data["robot_x"]
        y = data["robot_y"]

        ax.plot(
            x, y,
            color=COLORS[level],
            linewidth=1.8,
            label=f"{level} — {repetition}"
        )

        ax.scatter(
            x[0], y[0],
            color=COLORS[level],
            marker="o",
            s=35,
            zorder=5
        )

        ax.scatter(
            x[-1], y[-1],
            color=COLORS[level],
            marker="s",
            s=35,
            zorder=5
        )

    ax.scatter(
        data["table_x"][0],
        data["table_y"][0],
        marker="D",
        color="#555555",
        s=65,
        label="Centre de la table"
    )

    ax.scatter(
        [], [], marker="o",
        color="black",
        label="Départ"
    )

    ax.scatter(
        [], [], marker="s",
        color="black",
        label="Arrivée"
    )

    ax.set_xlabel("Position x (m)")
    ax.set_ylabel("Position y (m)")
    ax.set_aspect("equal", adjustable="datalim")

    ax.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, 1.02),
        ncol=3,
        frameon=False
    )

    style(ax)

    save(
        fig,
        f"{number}_trajectories_{scenario.lower()}"
    )


# Adaptation comportementale N3-S2-R05.

data, result = load_mission("N3", "S2", "R05")

fig, ax = plt.subplots(figsize=(10, 5))

t = data["time"]

ax.plot(
    t,
    data["robot_speed"],
    color="#2878A5",
    linewidth=1.4,
    label="Vitesse réelle"
)

ax.plot(
    t,
    data["cmd_linear"],
    color="#555555",
    linewidth=1.0,
    alpha=0.7,
    linestyle="--",
    label="Commande linéaire"
)

state_colors = {
    "SLOWDOWN": "#E99035",
    "STOP": "#C44E52",
    "UNKNOWN": "#999999"
}

for state, color in state_colors.items():

    mask = data["state"] == state

    if np.any(mask):
        ax.fill_between(
            t, 0, 1,
            where=mask,
            transform=ax.get_xaxis_transform(),
            color=color,
            alpha=0.25,
            label=state
        )

ax.set_xlabel("Temps simulé écoulé (s)")
ax.set_ylabel("Vitesse (m/s)")

ax.legend(
    loc="lower center",
    bbox_to_anchor=(0.5, 1.02),
    ncol=3,
    frameon=False
)

style(ax)

speeds = np.concatenate([
    data["robot_speed"],
    data["cmd_linear"]
])

speeds = speeds[np.isfinite(speeds)]

lower = min(0.0, float(np.min(speeds)))
upper = max(0.20, float(np.max(speeds)))
padding = 0.05 * (upper - lower)

ax.set_ylim(lower - padding, upper + padding)

save(fig, "13_n3_speed_adaptation")


# Analyse spatiale de N3-S2-R03.

data, result = load_mission("N3", "S2", "R03")

fig, ax = plt.subplots(figsize=(9, 6))

ax.plot(
    data["robot_x"],
    data["robot_y"],
    color=COLORS["N3"],
    linewidth=2,
    label="Robot N3"
)

ax.plot(
    data["human_x"],
    data["human_y"],
    color=COLORS["human"],
    linewidth=1.8,
    linestyle="--",
    label="Acteur humain"
)

ax.scatter(
    data["robot_x"][0],
    data["robot_y"][0],
    color=COLORS["N3"],
    marker="o",
    s=65,
    label="Départ du robot",
    zorder=5
)

ax.scatter(
    data["robot_x"][-1],
    data["robot_y"][-1],
    color=COLORS["N3"],
    marker="X",
    s=85,
    label="Position finale du robot",
    zorder=5
)

ax.scatter(
    data["table_x"][0],
    data["table_y"][0],
    color="#555555",
    marker="D",
    s=65,
    label="Centre de la table"
)

valid = np.isfinite(data["human_center_distance"])

if np.any(valid):

    index = np.nanargmin(
        np.where(
            valid,
            data["human_center_distance"],
            np.nan
        )
    )

    ax.scatter(
        data["robot_x"][index],
        data["robot_y"][index],
        facecolors="none",
        edgecolors="black",
        linewidths=1.8,
        s=160,
        label="Proximité minimale robot-acteur",
        zorder=6
    )

    print(
        "Distance minimale entre centres : "
        f"{data['human_center_distance'][index]:.4f} m"
    )

ax.set_xlabel("Position x (m)")
ax.set_ylabel("Position y (m)")
ax.set_aspect("equal", adjustable="datalim")

ax.legend(
    loc="lower center",
    bbox_to_anchor=(0.5, 1.02),
    ncol=2,
    frameon=False
)

style(ax)

save(fig, "14_n3_s2_r03_trajectory")

print(f"\nFigures disponibles dans : {OUTPUT}")
