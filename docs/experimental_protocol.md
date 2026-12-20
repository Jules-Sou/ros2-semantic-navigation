# Experimental protocol

## Design

Three navigation levels (N1: LiDAR-based navigation; N2: N1 plus RGB-D depth perception; N3: N2 plus semantic perception and velocity adaptation) are compared in two simulated indoor scenarios. S1 uses static obstacles; S2 adds a dynamic human actor. Five repetitions per combination yield 30 missions. Each mission targets four ordered waypoints (P1–P4).

## Simulation and waypoints

The campaign uses `indoor_campaign.world`. The dynamic actor follows a prescribed looping trajectory at 0.20 m/s, with a synchronized collision proxy. It is not a reciprocal pedestrian avoidance model. In S2 the actor is triggered during the mission. The nominal initial position is P0 (2, 0). Reference waypoint coordinates in the map frame (metres):

| Waypoint | x | y |
|---|---:|---:|
| P1 | 3.1896 | -0.3246 |
| P2 | 2.6305 | -1.6432 |
| P3 | -2.2865 | -0.6907 |
| P4 | -4.8190 | -2.1925 |

## Measurements and analysis

The evaluation package records mission outcomes, duration, distance, collision counts, minimum obstacle distance, CPU, RAM and real-time factor. N3 additionally records semantic behavior and velocity adaptation. The campaign summary reports five valid missions per configuration. Duration and distance statistics are based on successful missions; collision, clearance and resource statistics include all valid missions. Consult the evaluation source for exact metric implementation.

The published data are in `results/metrics/`: `all_missions.csv`, `comparative_summary.csv`, `semantic_by_mission.csv` and `semantic_summary.csv`. Fourteen figures are supplied in PNG and SVG under `results/figures/`. Original campaign output is generated under `resultats/campagne/`. Analysis scripts are in `src/mobile_robot_evaluation/scripts/`.

## Results and limitations

N1: 9/10 successes; N2: 10/10; N3: 9/10. Overall: 28/30. All static missions succeeded. In S2, N1 and N3 each had one unsuccessful mission. N3 introduces semantic adaptation but has higher computational cost and does not guarantee collision-free navigation. The prescribed actor motion and the lack of a dedicated rear-approach escape behavior limit the interpretation of dynamic interactions. Five repetitions per configuration support descriptive comparison, not broad statistical generalization. No physical robot validation was conducted.

The demonstration runs are separate from the 30-mission campaign and are not included in these statistics.
