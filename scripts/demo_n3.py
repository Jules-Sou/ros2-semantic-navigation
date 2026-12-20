#!/usr/bin/env python3

"""
DEMONSTRATION N3 — Mémoire Master

Gazebo + Nav2 + RGB-D + YOLOv8 + fusion sémantique
+ suivi temporel + adaptation comportementale + RViz2.

Mission : N3-S2, parcours P1 -> P2 -> P3 -> P4.
Les résultats sont isolés de la campagne expérimentale.
"""

import os
import sys
import time
import signal
import argparse
import subprocess

from pathlib import Path
from datetime import datetime


WS = Path.home() / "memoire"

WORLD = WS / "src/mobile_robot_gazebo/worlds/indoor_campaign.world"

MODEL = (
    WS / "src/mobile_robot_description/urdf/"
    "mobile_robot_n2_experimental.urdf.xacro"
)

YOLO_PYTHON = WS / ".venv_yolo/bin/python3"

SEMANTIC_SCRIPT = WS / "scripts/start_n3_semantic.py"

WAYPOINT_SCRIPT = WS / "scripts/visualize_waypoints.py"

RVIZ_SOURCE = WS / "config_rviz/rviz_n3_validation.rviz"

RVIZ_DEMO = WS / "config_rviz/rviz_n3_demo.rviz"

OUTPUT = WS / "resultats/demo_n3"

PROCESSES = {}
LOG_HANDLES = {}


def log(message):
    print(
        f"[DEMO N3 {datetime.now():%H:%M:%S}] {message}",
        flush=True
    )


def start_process(name, command, log_directory):

    logfile = log_directory / f"{name}.log"

    handle = logfile.open("w")

    process = subprocess.Popen(
        command,
        cwd=str(WS),
        stdout=handle,
        stderr=subprocess.STDOUT,
        start_new_session=True
    )

    PROCESSES[name] = process
    LOG_HANDLES[name] = handle

    log(f"{name} démarré — PID {process.pid}")

    return process


def check_processes():

    for name, process in PROCESSES.items():

        if process.poll() is not None:
            raise RuntimeError(
                f"Le processus {name} s'est arrêté "
                f"(code {process.returncode}). "
                f"Consulter son journal."
            )


def wait_for(command, expected, description, timeout=120):

    log(f"Attente : {description}")

    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        check_processes()

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=8
            )

            if expected in result.stdout:
                log(f"Disponible : {description}")
                return

        except subprocess.TimeoutExpired:
            pass

        time.sleep(1)

    raise TimeoutError(
        f"Délai dépassé : {description}"
    )


def prepare_rviz_config():

    content = RVIZ_SOURCE.read_text()

    marker = "  Enabled: true\n  Global Options:"

    if "Name: Waypoints" in content:
        return RVIZ_SOURCE

    if marker not in content:
        raise RuntimeError(
            "Impossible de préparer la configuration RViz."
        )

    display = """    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: Waypoints
      Namespaces:
        {}
      Topic:
        Depth: 10
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /experiment/waypoints
      Value: true
"""

    content = content.replace(
        marker,
        display + marker,
        1
    )

    RVIZ_DEMO.write_text(content)

    log("Configuration RViz de démonstration préparée.")

    return RVIZ_DEMO


def cleanup():

    log("Arrêt des composants...")

    for name, process in reversed(list(PROCESSES.items())):

        if process.poll() is None:

            log(f"Arrêt : {name}")

            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    for name, process in reversed(list(PROCESSES.items())):

        if process.poll() is None:

            try:
                process.wait(timeout=8)

            except subprocess.TimeoutExpired:

                log(f"Arrêt forcé : {name}")

                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

                process.wait()

    for handle in LOG_HANDLES.values():
        handle.close()

    log("Tous les composants ont été arrêtés.")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        choices=["gazebo", "rviz"],
        default="gazebo",
        help="Mode de démonstration : gazebo ou rviz."
    )

    args = parser.parse_args()

    if not WORLD.exists():
        raise FileNotFoundError(WORLD)

    if not MODEL.exists():
        raise FileNotFoundError(MODEL)

    if not YOLO_PYTHON.exists():
        raise FileNotFoundError(YOLO_PYTHON)

    if not SEMANTIC_SCRIPT.exists():
        raise FileNotFoundError(SEMANTIC_SCRIPT)

    if not WAYPOINT_SCRIPT.exists():
        raise FileNotFoundError(WAYPOINT_SCRIPT)

    if not RVIZ_SOURCE.exists():
        raise FileNotFoundError(RVIZ_SOURCE)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    run_id = f"DEMO_N3_S2_{args.mode.upper()}_{stamp}"

    journal = OUTPUT / "journaux" / run_id

    journal.mkdir(parents=True, exist_ok=False)

    mission_output = OUTPUT

    log("=" * 60)
    log("DEMONSTRATION N3 — NAVIGATION SEMANTIQUE")
    log(f"Mission : {run_id}")
    log("=" * 60)

    try:

        # ------------------------------------------------
        # 1. GAZEBO
        # ------------------------------------------------

        log("1/7 — Démarrage de Gazebo.")

        start_process(
            "gazebo",
            [
                "ros2", "launch",
                "mobile_robot_bringup",
                "gazebo.launch.py",
                f"world:={WORLD}",
                f"robot_model:={MODEL}",
                f"gui:={'true' if args.mode == 'gazebo' else 'false'}"
            ],
            journal
        )

        wait_for(
            ["ros2", "topic", "list"],
            "/clock",
            "Horloge Gazebo",
            120
        )

        # Vérifier l'insertion effective du robot.
        wait_for(
            ["ros2", "topic", "list"],
            "/scan",
            "LiDAR du robot",
            120
        )

        # ------------------------------------------------
        # 2. NAVIGATION N3
        # ------------------------------------------------

        log("2/7 — Démarrage de Nav2 N3.")

        start_process(
            "navigation_n3",
            [
                "ros2", "launch",
                "mobile_robot_navigation",
                "navigation_n3.launch.py"
            ],
            journal
        )

        wait_for(
            ["ros2", "topic", "list"],
            "/map",
            "Carte de navigation",
            120
        )

        wait_for(
            ["ros2", "action", "list"],
            "/follow_waypoints",
            "Serveur FollowWaypoints",
            120
        )

        # ------------------------------------------------
        # 3. TRAITEMENT RGB-D
        # ------------------------------------------------

        log("3/7 — Démarrage du traitement RGB-D.")

        start_process(
            "depth_processing",
            [
                "ros2", "run",
                "mobile_robot_perception",
                "depth_processing_node"
            ],
            journal
        )

        wait_for(
            ["ros2", "topic", "list"],
            "/camera/filtered_points",
            "Nuage de points RGB-D filtré",
            60
        )

        # ------------------------------------------------
        # 4. CHAINE SEMANTIQUE N3
        # ------------------------------------------------

        log("4/7 — Démarrage de YOLOv8 et de la chaîne sémantique.")

        start_process(
            "semantic",
            [
                str(YOLO_PYTHON),
                str(SEMANTIC_SCRIPT)
            ],
            journal
        )

        wait_for(
            ["ros2", "topic", "list"],
            "/semantic/behavior_state",
            "Gestionnaire comportemental N3",
            120
        )

        wait_for(
            ["ros2", "topic", "list"],
            "/semantic/speed_factor",
            "Adaptation de vitesse N3",
            60
        )

        # ------------------------------------------------
        # 5. RVIZ2
        # ------------------------------------------------

        if args.mode == "rviz":

            log("5/7 — Démarrage de RViz2.")

            rviz_config = prepare_rviz_config()

            start_process(
                "rviz2",
                [
                    "rviz2",
                    "-d",
                    str(rviz_config)
                ],
                journal
            )

            start_process(
                "waypoint_visualizer",
                [
                    sys.executable,
                    str(WAYPOINT_SCRIPT)
                ],
                journal
            )

            time.sleep(3)

        # ------------------------------------------------
        # 6. MISSION N3-S2
        # ------------------------------------------------

        log("6/7 — Préparation de la mission N3-S2.")

        log("Vérification des services de l'acteur.")

        wait_for(
            ["ros2", "service", "list"],
            "/human_actor/reset",
            "Service de réinitialisation de l'acteur",
            60
        )

        wait_for(
            ["ros2", "service", "list"],
            "/human_actor/start",
            "Service de démarrage de l'acteur",
            60
        )

        wait_for(
            ["ros2", "service", "list"],
            "/cmd_vel_safety/set_positioning",
            "Contrôleur de sécurité",
            60
        )

        # ------------------------------------------------
        # 7. EXECUTION
        # ------------------------------------------------

        log("7/7 — Lancement de la mission P1 -> P4.")

        evaluation = start_process(
            "mission",
            [
                "ros2", "launch",
                "mobile_robot_evaluation",
                "evaluation.launch.py",
                f"run_id:={run_id}",
                "navigation_level:=N3",
                "scenario:=S2",
                "repetition:=1",
                f"output_directory:={mission_output}"
            ],
            journal
        )

        while evaluation.poll() is None:

            check_processes()

            time.sleep(1)

        if evaluation.returncode != 0:
            raise RuntimeError(
                "La mission s'est terminée avec une erreur."
            )

        log("=" * 60)
        log("MISSION TERMINEE.")
        log(f"Résultats : {mission_output}/N3/S2/{run_id}")
        log(f"Journaux : {journal}")
        log("=" * 60)

        input(
            "\nLa démonstration est terminée. "
            "Appuyer sur Entrée pour fermer Gazebo et RViz2..."
        )

    except KeyboardInterrupt:

        log("Interruption demandée.")

    except Exception as error:

        log(f"ERREUR : {error}")

        log("Consulter les journaux de démonstration.")

        raise

    finally:

        cleanup()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        sys.exit(1)
