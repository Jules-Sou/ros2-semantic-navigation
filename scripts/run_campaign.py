#!/usr/bin/env python3

import argparse
import csv
import fcntl
import json
import math
import os
import signal
import subprocess
import time

from datetime import datetime
from pathlib import Path


WS = Path.home() / "memoire"
ROOT = WS / "resultats/campagne"
LOGS = ROOT / "journaux"
INVALID = ROOT / "tentatives_invalides"

WORLD = WS / "src/mobile_robot_gazebo/worlds/indoor_campaign.world"
MODEL = WS / "src/mobile_robot_description/urdf/mobile_robot_n2_experimental.urdf.xacro"
YOLO_PYTHON = WS / ".venv_yolo/bin/python3"

CONFIGURATIONS = [
    ("N1", "S1"),
    ("N2", "S1"),
    ("N3", "S1"),
    ("N1", "S2"),
    ("N2", "S2"),
    ("N3", "S2"),
]

REQUIRED_FILES = [
    "initial_pose.json",
    "mission_result.json",
    "mission_metrics.csv",
    "raw_data.csv",
    "collision_status.json",
    "collision_events.csv",
]

PROCESSES = []


def log(message):
    stamp = datetime.now().strftime("%H:%M:%S")
    print(f"[{stamp}] {message}", flush=True)


def start_process(name, command, directory):
    logfile = directory / f"{name}.log"

    with logfile.open("w") as output:
        process = subprocess.Popen(
            command,
            cwd=WS,
            stdout=output,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    PROCESSES.append((name, process))
    log(f"{name} demarre : PID {process.pid}")

    return process


def check_processes(exclude=None):
    for name, process in PROCESSES:
        if process is exclude:
            continue

        if process.poll() is not None:
            raise RuntimeError(
                f"Arret inattendu de {name}: {process.returncode}"
            )


def stop_processes():
    for name, process in reversed(PROCESSES):

        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass

        try:
            process.wait(timeout=20)

        except subprocess.TimeoutExpired:
            log(f"Arret force : {name}")

            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

            process.wait()

        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass

    PROCESSES.clear()
    time.sleep(3)


def wait_log(path, markers, timeout):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        check_processes()

        if path.exists():
            content = path.read_text(errors="replace")

            if any(marker in content for marker in markers):
                return

        time.sleep(0.5)

    raise RuntimeError(f"Initialisation non confirmee : {path.name}")


def wait_nav2(timeout=120):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        check_processes()

        try:
            result = subprocess.run(
                ["ros2", "lifecycle", "get", "/waypoint_follower"],
                capture_output=True,
                text=True,
                timeout=8,
            )

            if (
                result.returncode == 0
                and "active [3]" in result.stdout
            ):
                log("Nav2 actif.")
                return

        except subprocess.TimeoutExpired:
            pass

        time.sleep(1)

    raise RuntimeError("Nav2 non actif dans le delai imparti.")


def validate_run(directory, level, scenario, repetition):

    for filename in REQUIRED_FILES:
        if not (directory / filename).is_file():
            return False, f"Fichier absent : {filename}"

    try:
        pose = json.loads(
            (directory / "initial_pose.json").read_text()
        )

        result = json.loads(
            (directory / "mission_result.json").read_text()
        )

        contacts = json.loads(
            (directory / "collision_status.json").read_text()
        )

        with (directory / "mission_metrics.csv").open() as f:
            rows = list(csv.DictReader(f))

        if len(rows) != 1:
            return False, "Nombre de bilans incorrect"

        metrics = rows[0]

        for data in (pose, result, metrics):
            if (
                data["run_id"] != directory.name
                or data["navigation_level"] != level
                or data["scenario"] != scenario
                or int(data["repetition"]) != repetition
            ):
                return False, "Identification incoherente"

        if pose.get("accepted") is not True:
            return False, "P0 non conforme"

        if result.get("valid_scenario") is not True:
            return False, "Scenario invalide"

        if metrics["valid_scenario"].lower() != "true":
            return False, "Validite incoherente"

        if result["status"] not in (
            "SUCCEEDED", "ABORTED", "TIMEOUT"
        ):
            return False, "Statut de mission invalide"

        if not contacts.get("all_sensors_received"):
            return False, "Capteurs de contact incomplets"

        if int(metrics["collision_count"]) < 0:
            return False, "Mesure des collisions indisponible"

        if int(metrics["samples"]) < 2:
            return False, "Echantillons insuffisants"

        for key in (
            "mission_duration_s",
            "distance_traveled_m",
            "min_obstacle_distance_m",
            "mean_cpu_percent",
            "mean_ram_mb",
            "real_time_factor",
        ):
            value = float(metrics[key])

            if not math.isfinite(value) or value < 0:
                return False, f"Mesure invalide : {key}"

        return True, result["status"]

    except Exception as exc:
        return False, str(exc)


def archive_invalid(directory, reason):

    if not directory.exists():
        return

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

    destination = INVALID / f"{directory.name}_{stamp}"
    destination.parent.mkdir(parents=True, exist_ok=True)

    directory.rename(destination)

    (destination / "invalid_reason.txt").write_text(
        reason + "\n"
    )

    log(f"Tentative archivee : {destination}")


def run_mission(level, scenario, repetition):

    run_id = f"CAMP_{level}_{scenario}_R{repetition:02d}"
    directory = ROOT / level / scenario / run_id

    if directory.exists():

        valid, reason = validate_run(
            directory, level, scenario, repetition
        )

        if valid:
            log(f"{run_id} deja valide : {reason}")
            return True

        archive_invalid(directory, reason)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    journal = LOGS / f"{run_id}_{stamp}"
    journal.mkdir(parents=True, exist_ok=False)

    log("=" * 60)
    log(f"MISSION : {run_id}")

    reason = "Mission interrompue"

    try:
        start_process(
            "gazebo",
            [
                "ros2", "launch",
                "mobile_robot_bringup",
                "gazebo.launch.py",
                f"world:={WORLD}",
                f"robot_model:={MODEL}",
                "gui:=false",
            ],
            journal,
        )

        wait_log(
            journal / "gazebo.log",
            ["Successfully spawned entity"],
            90,
        )

        start_process(
            "navigation",
            [
                "ros2", "launch",
                "mobile_robot_navigation",
                f"navigation_{level.lower()}.launch.py",
            ],
            journal,
        )

        if level in ("N2", "N3"):
            start_process(
                "depth",
                [
                    "ros2", "run",
                    "mobile_robot_perception",
                    "depth_processing_node",
                ],
                journal,
            )

        if level == "N3":
            start_process(
                "semantic",
                [
                    str(YOLO_PYTHON),
                    str(WS / "scripts/start_n3_semantic.py"),
                ],
                journal,
            )

            wait_log(
                journal / "semantic.log",
                ["Cinq processus démarrés."],
                90,
            )

        wait_nav2()

        evaluation = start_process(
            "evaluation",
            [
                "ros2", "launch",
                "mobile_robot_evaluation",
                "evaluation.launch.py",
                f"run_id:={run_id}",
                f"navigation_level:={level}",
                f"scenario:={scenario}",
                f"repetition:={repetition}",
                f"output_directory:={ROOT}",
            ],
            journal,
        )

        deadline = time.monotonic() + 900

        while evaluation.poll() is None:

            check_processes(exclude=evaluation)

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Delai maximal de l'evaluation depasse"
                )

            time.sleep(1)

        if evaluation.returncode != 0:
            raise RuntimeError(
                f"Evaluation interrompue : {evaluation.returncode}"
            )

        valid, reason = validate_run(
            directory, level, scenario, repetition
        )

        if not valid:
            raise RuntimeError(reason)

        log(f"Mission valide : {reason}")

        (journal / "result.txt").write_text(
            f"VALID: {reason}\n"
        )

        return True

    except Exception as exc:

        reason = str(exc)
        log(f"ANOMALIE TECHNIQUE : {reason}")

        (journal / "result.txt").write_text(
            f"INVALID: {reason}\n"
        )

        return False

    finally:
        stop_processes()

        valid, message = validate_run(
            directory, level, scenario, repetition
        )

        if not valid:
            archive_invalid(directory, reason)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--limit",
        type=int,
        default=30,
    )

    parser.add_argument(
        "--dry-run",
        action="store_true",
    )

    args = parser.parse_args()

    if not 1 <= args.limit <= 30:
        raise SystemExit("--limit doit etre compris entre 1 et 30")

    plan = [
        (level, scenario, repetition)
        for repetition in range(1, 6)
        for level, scenario in CONFIGURATIONS
    ]

    if args.dry_run:

        for index, (level, scenario, repetition) in enumerate(plan, 1):
            print(
                f"{index:02d} | {level} | {scenario} | "
                f"Repetition {repetition}"
            )

        print(f"\nTotal : {len(plan)} missions")
        return

    for path in (WORLD, MODEL, YOLO_PYTHON):
        if not path.exists():
            raise SystemExit(f"Fichier absent : {path}")

    ROOT.mkdir(parents=True, exist_ok=True)

    with (ROOT / ".campaign.lock").open("a") as lock:

        try:
            fcntl.flock(
                lock,
                fcntl.LOCK_EX | fcntl.LOCK_NB
            )
        except BlockingIOError:
            raise SystemExit("Une campagne est deja active.")

        completed = 0

        for index, (level, scenario, repetition) in enumerate(
            plan[:args.limit], 1
        ):

            log(f"Progression : {index}/{args.limit}")

            for attempt in range(1, 3):

                if run_mission(level, scenario, repetition):
                    completed += 1
                    break

                log(f"Tentative invalide : {attempt}/2")

            else:
                raise SystemExit(
                    "Campagne suspendue apres deux anomalies "
                    "sur la meme configuration."
                )

        log(f"Missions valides : {completed}/{args.limit}")


if __name__ == "__main__":

    try:
        main()

    except KeyboardInterrupt:
        log("Interruption volontaire de la campagne.")

    finally:
        stop_processes()
