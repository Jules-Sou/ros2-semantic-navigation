#!/usr/bin/env python3

"""Generation des graphiques comparatifs N1, N2 et N3."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')

import matplotlib.pyplot as plt
import numpy as np


plt.rcParams.update({
    'font.family': 'DejaVu Sans',
    'font.size': 11,
    'axes.labelsize': 12,
    'xtick.labelsize': 11,
    'ytick.labelsize': 11,
    'legend.fontsize': 10,
    'axes.linewidth': 0.8,
    'svg.fonttype': 'none',
    'figure.facecolor': 'white',
    'axes.facecolor': 'white'
})


PLOTS = (
    (
        'success_rate_percent',
        'Taux de réussite (%)',
        '01_success_rate',
        0
    ),
    (
        'mission_duration_s_mean',
        'Durée moyenne (s)',
        '02_mission_duration',
        2
    ),
    (
        'distance_traveled_m_mean',
        'Distance moyenne (m)',
        '03_distance_traveled',
        3
    ),
    (
        'collision_count_mean',
        'Nombre moyen de collisions',
        '04_collision_count',
        2
    ),
    (
        'min_obstacle_distance_m_mean',
        'Marge minimale moyenne ciblée (m)',
        '05_minimum_clearance',
        3
    ),
    (
        'mean_cpu_percent_mean',
        'Utilisation moyenne du CPU (%)',
        '06_cpu_usage',
        2
    ),
    (
        'mean_ram_mb_mean',
        'Utilisation moyenne de la RAM (Mo)',
        '07_ram_usage',
        0
    )
)


COLORS = {
    'S1': '#2878B5',
    'S2': '#E58B35'
}

LABELS = {
    'S1': 'S1 — Statique',
    'S2': 'S2 — Dynamique'
}


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--root',
        type=Path,
        default=Path.home() / 'memoire/resultats/campagne'
    )

    args = parser.parse_args()

    analysis = args.root / 'analyse'
    summary = analysis / 'comparative_summary.csv'
    individual = analysis / 'all_missions.csv'

    if not summary.exists() or not individual.exists():
        raise SystemExit(
            'Executer analyze_results.py en premier.'
        )

    output = analysis / 'figures'
    output.mkdir(parents=True, exist_ok=True)

    with summary.open(newline='', encoding='utf-8') as file:
        rows = list(csv.DictReader(file))

    with individual.open(newline='', encoding='utf-8') as file:
        missions = list(csv.DictReader(file))

    data = {
        (row['navigation_level'], row['scenario']): row
        for row in rows
    }

    levels = ['N1', 'N2', 'N3']
    x = np.arange(len(levels))
    width = 0.32

    for key, ylabel, filename, decimals in PLOTS:

        fig, ax = plt.subplots(figsize=(8.5, 5.3))

        maximum = 0.0

        for index, scenario in enumerate(('S1', 'S2')):

            values = [
                float(data[(level, scenario)][key])
                for level in levels
            ]

            positions = x + (index - 0.5) * (width + 0.04)

            ax.bar(
                positions,
                values,
                width,
                color=COLORS[scenario],
                edgecolor='#333333',
                linewidth=0.5,
                label=LABELS[scenario],
                zorder=2
            )

            for position, value, level in zip(
                positions, values, levels
            ):

                if not math.isfinite(value):

                    ax.annotate(
                        'N/D',
                        (position, 0),
                        xytext=(0, 5),
                        textcoords='offset points',
                        ha='center'
                    )

                    continue

                upper = value

                if key.endswith('_mean'):

                    std_key = key[:-5] + '_std'
                    std = float(
                        data[(level, scenario)][std_key]
                    )

                    if math.isfinite(std) and std > 0:

                        lower_error = min(std, value)

                        ax.errorbar(
                            position,
                            value,
                            yerr=[[lower_error], [std]],
                            fmt='none',
                            ecolor='#202020',
                            elinewidth=1.2,
                            capsize=4,
                            capthick=1.2,
                            zorder=4
                        )

                        upper = value + std

                if key == 'collision_count_mean':

                    observations = []

                    for mission in missions:

                        if (
                            mission['navigation_level'] == level
                            and mission['scenario'] == scenario
                            and str(mission['valid_scenario']).lower()
                            in ('true', '1')
                        ):

                            count = float(mission['collision_count'])

                            if math.isfinite(count) and count >= 0:
                                observations.append(count)

                    if observations:

                        offsets = np.linspace(
                            -width * 0.30,
                            width * 0.30,
                            len(observations)
                        )

                        ax.scatter(
                            position + offsets,
                            observations,
                            s=23,
                            facecolors='white',
                            edgecolors='#202020',
                            linewidths=0.9,
                            zorder=5,
                            clip_on=False
                        )

                        upper = max(upper, max(observations))

                label = f'{value:.{decimals}f}'.replace('.', ',')

                if key == 'success_rate_percent':
                    label += ' %'

                ax.annotate(
                    label,
                    (position, upper),
                    xytext=(0, 6),
                    textcoords='offset points',
                    ha='center',
                    va='bottom',
                    fontsize=10,
                    fontweight='medium',
                    zorder=6
                )

                maximum = max(maximum, upper)

        ax.set_xticks(x)
        ax.set_xticklabels(levels, fontweight='medium')

        ax.set_xlabel(
            'Architecture de navigation',
            labelpad=10
        )

        ax.set_ylabel(ylabel, labelpad=10)

        ax.grid(
            axis='y',
            linestyle='--',
            linewidth=0.6,
            alpha=0.35
        )

        ax.set_axisbelow(True)

        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)

        ax.set_xlim(-0.55, len(levels) - 0.45)
        ax.set_ylim(0, maximum * 1.16 if maximum > 0 else 1)

        if key == 'success_rate_percent':
            ax.set_ylim(0, 112)
            ax.set_yticks(np.arange(0, 101, 20))

        handles, labels = ax.get_legend_handles_labels()

        if key == 'collision_count_mean':

            from matplotlib.lines import Line2D

            handles.append(
                Line2D(
                    [0], [0],
                    marker='o',
                    linestyle='none',
                    markerfacecolor='white',
                    markeredgecolor='#202020',
                    markersize=5
                )
            )

            labels.append('Missions individuelles')

        ax.legend(
            handles,
            labels,
            loc='lower center',
            bbox_to_anchor=(0.5, 1.025),
            ncol=len(handles),
            frameon=False,
            columnspacing=1.5
        )

        fig.tight_layout(pad=1.3)

        fig.savefig(
            output / f'{filename}.png',
            dpi=300,
            bbox_inches='tight'
        )

        fig.savefig(
            output / f'{filename}.svg',
            bbox_inches='tight'
        )

        plt.close(fig)

        print(f'Figure generee : {filename}')

    print(f'\nFigures disponibles dans : {output}')


if __name__ == '__main__':
    main()
