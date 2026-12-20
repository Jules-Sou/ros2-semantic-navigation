#!/usr/bin/env python3

import csv
import json
import math
from pathlib import Path
from collections import Counter, defaultdict
from statistics import mean

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


root = Path.home() / "memoire/resultats/campagne"
analysis = root / "analyse"
output = analysis / "figures"

output.mkdir(parents=True, exist_ok=True)

states = ("NORMAL", "SLOWDOWN", "STOP", "UNKNOWN")
scenarios = ("S1", "S2")

scenario_colors = ("#2878A9", "#E88E35")

state_colors = {
    "NORMAL": "#2878A9",
    "SLOWDOWN": "#E88E35",
    "STOP": "#C44E52",
    "UNKNOWN": "#929292"
}

expected_factors = {
    "NORMAL": 1.0,
    "SLOWDOWN": 0.4,
    "STOP": 0.0,
    "UNKNOWN": 0.0
}

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "axes.labelsize": 12,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "legend.frameon": False,
    "svg.fonttype": "none"
})

global_counts = defaultdict(Counter)
global_speeds = defaultdict(lambda: defaultdict(list))

missions = []
details = []

mismatches = 0


def number(value, decimals=2):
    return f"{value:.{decimals}f}".replace(".", ",")


def save_figure(fig, filename):

    fig.tight_layout()

    fig.savefig(
        output / f"{filename}.png",
        dpi=300,
        bbox_inches="tight"
    )

    fig.savefig(
        output / f"{filename}.svg",
        bbox_inches="tight"
    )

    plt.close(fig)

    print("Figure generee :", filename)


def style_axis(ax):

    ax.grid(
        axis="y",
        linestyle="--",
        alpha=0.25
    )

    ax.set_axisbelow(True)


for result_file in sorted(
    (root / "N3").glob("S*/*/mission_result.json")
):

    run = result_file.parent
    scenario = run.parent.name

    result = json.loads(result_file.read_text())

    start = result["start_sim_time"]
    end = result["end_sim_time"]

    raw_file = None

    for candidate in sorted(run.glob("*.csv")):

        with candidate.open(newline="") as f:
            header = next(csv.reader(f), [])

        required = {
            "sim_time_s",
            "behavior_state",
            "speed_factor",
            "robot_speed"
        }

        if required.issubset(header):
            raw_file = candidate
            break

    if raw_file is None:
        raise RuntimeError(f"Donnees absentes : {run.name}")

    counts = Counter()
    speeds = defaultdict(list)

    with raw_file.open(newline="") as f:

        for row in csv.DictReader(f):

            t = float(row["sim_time_s"])

            if not start <= t <= end:
                continue

            state = row["behavior_state"].strip().upper()

            if state not in states:
                raise RuntimeError(f"Etat invalide : {state}")

            counts[state] += 1

            factor = float(row["speed_factor"])

            if not math.isclose(
                factor,
                expected_factors[state],
                abs_tol=1e-5
            ):
                mismatches += 1

            speed = float(row["robot_speed"])

            if math.isfinite(speed):
                speeds[state].append(speed)

    total = sum(counts.values())

    if total == 0:
        raise RuntimeError(f"Mission vide : {run.name}")

    global_counts[scenario].update(counts)

    for state in states:

        global_speeds[scenario][state].extend(
            speeds[state]
        )

        details.append({
            "run_id": run.name,
            "scenario": scenario,
            "state": state,
            "samples": counts[state],
            "percentage": 100 * counts[state] / total,
            "mean_speed_m_s": (
                mean(speeds[state])
                if speeds[state] else ""
            )
        })

    missions.append({
        "run_id": run.name,
        "scenario": scenario,
        "counts": counts,
        "total": total
    })


assert len(missions) == 10

for scenario in scenarios:
    assert sum(
        m["scenario"] == scenario for m in missions
    ) == 5

assert mismatches == 0

assert sum(
    m["total"] for m in missions
) == 14209


summary = []

for scenario in scenarios:

    counts = global_counts[scenario]
    total = sum(counts.values())

    for state in states:

        values = global_speeds[scenario][state]

        summary.append({
            "scenario": scenario,
            "state": state,
            "samples": counts[state],
            "percentage": 100 * counts[state] / total,
            "mean_speed_m_s": mean(values) if values else ""
        })


for filename, rows in (
    ("semantic_by_mission.csv", details),
    ("semantic_summary.csv", summary)
):

    with (analysis / filename).open(
        "w", newline="", encoding="utf-8"
    ) as f:

        writer = csv.DictWriter(
            f, fieldnames=list(rows[0])
        )

        writer.writeheader()
        writer.writerows(rows)


# Figure 08

fig, ax = plt.subplots(figsize=(8, 5))

selected = ("SLOWDOWN", "STOP", "UNKNOWN")

x = np.arange(len(selected))
width = 0.32

for i, scenario in enumerate(scenarios):

    counts = global_counts[scenario]
    total = sum(counts.values())

    values = [
        100 * counts[state] / total
        for state in selected
    ]

    positions = x + (i - 0.5) * 0.36

    ax.bar(
        positions,
        values,
        width,
        color=scenario_colors[i],
        edgecolor="#444444",
        linewidth=0.6,
        label=(
            "S1 — Statique" if i == 0
            else "S2 — Dynamique"
        )
    )

    for position, value in zip(positions, values):

        ax.annotate(
            number(value) + " %",
            (position, value),
            xytext=(0, 5),
            textcoords="offset points",
            ha="center"
        )

ax.set_xticks(x)
ax.set_xticklabels(selected)
ax.set_xlabel("État comportemental")
ax.set_ylabel("Proportion des échantillons (%)")
ax.set_ylim(0, 3.1)

ax.legend(
    loc="lower center",
    bbox_to_anchor=(0.5, 1.02),
    ncol=2
)

style_axis(ax)

save_figure(fig, "08_semantic_adaptation")


# Figure 09

fig, ax = plt.subplots(figsize=(8, 5))

x = np.arange(len(states))

for i, scenario in enumerate(scenarios):

    positions = x + (i - 0.5) * 0.36

    for j, state in enumerate(states):

        values = global_speeds[scenario][state]

        if not values:

            ax.annotate(
                "N/D",
                (positions[j], 0),
                xytext=(0, 5),
                textcoords="offset points",
                ha="center"
            )

            continue

        value = mean(values)

        ax.bar(
            positions[j],
            value,
            width,
            color=scenario_colors[i],
            edgecolor="#444444",
            linewidth=0.6,
            label=(
                ("S1 — Statique" if i == 0
                 else "S2 — Dynamique")
                if j == 0 else None
            )
        )

        ax.annotate(
            number(value, 4),
            (positions[j], value),
            xytext=(0, 5),
            textcoords="offset points",
            ha="center",
            fontsize=9
        )

ax.set_xticks(x)
ax.set_xticklabels(states)
ax.set_xlabel("État comportemental")
ax.set_ylabel("Vitesse réelle moyenne (m/s)")
ax.set_ylim(0, 0.11)

ax.legend(
    loc="lower center",
    bbox_to_anchor=(0.5, 1.02),
    ncol=2
)

style_axis(ax)

save_figure(fig, "09_semantic_velocity")


# Figure 10

fig, ax = plt.subplots(figsize=(10, 5))

x = np.arange(len(missions))
bottom = np.zeros(len(missions))

for state in states:

    values = np.array([
        100 * m["counts"][state] / m["total"]
        for m in missions
    ])

    ax.bar(
        x,
        values,
        width=0.72,
        bottom=bottom,
        color=state_colors[state],
        edgecolor="white",
        linewidth=0.3,
        label=state
    )

    bottom += values

ax.set_xticks(x)

ax.set_xticklabels([
    f'{m["scenario"]}-{m["run_id"].split("_")[-1]}'
    for m in missions
], rotation=30, ha="right")

ax.axvline(
    4.5,
    color="#555555",
    linestyle="--",
    linewidth=1
)

ax.set_xlabel("Mission expérimentale N3")
ax.set_ylabel("Proportion des échantillons (%)")
ax.set_ylim(0, 100)

ax.legend(
    loc="lower center",
    bbox_to_anchor=(0.5, 1.02),
    ncol=4
)

style_axis(ax)

save_figure(fig, "10_semantic_by_mission")


print("\n========== BILAN ==========")
print("Missions :", len(missions))
print("Echantillons :", sum(m["total"] for m in missions))
print("Incoherences etat-facteur :", mismatches)
print("Tableaux semantiques : 2")
print("Figures complementaires : 3")
print("Dossier :", output)
print("ANALYSE SEMANTIQUE : OK")
