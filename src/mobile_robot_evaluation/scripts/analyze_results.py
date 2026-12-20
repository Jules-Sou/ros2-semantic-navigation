#!/usr/bin/env python3

"""Analyse statistique des campagnes experimentales."""

import argparse
import csv
import math
from pathlib import Path
from statistics import mean, stdev


METRICS = (
    'mission_duration_s',
    'distance_traveled_m',
    'collision_count',
    'min_obstacle_distance_m',
    'mean_cpu_percent',
    'mean_ram_mb',
    'real_time_factor'
)


def boolean(value):
    return str(value).strip().lower() in (
        'true', '1', 'yes'
    )


def numeric_values(rows, key):

    values = []

    for row in rows:

        try:
            value = float(row[key])

        except (ValueError, TypeError, KeyError):
            continue

        if not math.isfinite(value):
            continue

        if value < 0:
            continue

        values.append(value)

    return values


def statistics(values):

    if not values:
        return math.nan, math.nan, math.nan, 0

    return (
        mean(values),
        stdev(values) if len(values) > 1 else math.nan,
        min(values),
        len(values)
    )


def write_csv(path, rows):

    if not rows:
        return

    fields = list(dict.fromkeys(
        key for row in rows for key in row
    ))

    with path.open(
        'w', newline='', encoding='utf-8'
    ) as file:

        writer = csv.DictWriter(
            file, fieldnames=fields
        )

        writer.writeheader()
        writer.writerows(rows)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--root',
        type=Path,
        default=Path.home() / 'memoire/resultats/campagne'
    )

    args = parser.parse_args()

    root = args.root
    output = root / 'analyse'

    files = sorted(
        root.glob('N*/S*/*/mission_metrics.csv')
    )

    if not files:
        raise SystemExit(
            'Aucune mission disponible pour analyse.'
        )

    output.mkdir(parents=True, exist_ok=True)

    rows = []

    for path in files:

        with path.open(
            newline='', encoding='utf-8'
        ) as file:

            rows.extend(csv.DictReader(file))

    write_csv(
        output / 'all_missions.csv', rows
    )

    summary = []

    for level in ('N1', 'N2', 'N3'):

        for scenario in ('S1', 'S2'):

            group = [
                row for row in rows
                if row['navigation_level'] == level
                and row['scenario'] == scenario
            ]

            valid = [
                row for row in group
                if boolean(
                    row.get('valid_scenario', False)
                )
            ]

            successes = [
                row for row in valid
                if boolean(row.get('success'))
            ]

            result = {
                'navigation_level': level,
                'scenario': scenario,
                'missions_total': len(group),
                'missions_valid': len(valid),
                'missions_invalid': len(group) - len(valid),
                'missions_successful': len(successes),
                'success_rate_percent': (
                    100.0 * len(successes) / len(valid)
                    if valid else math.nan
                )
            }

            for metric in METRICS:

                # Duree et distance : missions reussies.
                # Securite et ressources : missions valides.
                source = (
                    successes
                    if metric in (
                        'mission_duration_s',
                        'distance_traveled_m'
                    )
                    else valid
                )

                values = numeric_values(source, metric)

                avg, std, minimum, count = statistics(
                    values
                )

                result[f'{metric}_mean'] = avg
                result[f'{metric}_std'] = std
                result[f'{metric}_min'] = minimum
                result[f'{metric}_n'] = count

            summary.append(result)

            print(
                f'{level} | {scenario} | '
                f'Valides : {len(valid)} | '
                f'Reussies : {len(successes)} | '
                f'Taux : '
                f'{result["success_rate_percent"]:.1f}%'
            )

    write_csv(
        output / 'comparative_summary.csv',
        summary
    )

    print(f'\nResultats disponibles dans : {output}')


if __name__ == '__main__':
    main()
