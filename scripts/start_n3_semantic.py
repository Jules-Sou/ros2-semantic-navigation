#!/usr/bin/env python3

"""Démarrage des cinq nœuds sémantiques N3."""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path


WORKSPACE = Path.home() / "memoire"

NODES = [
    "yolo_detector_node",
    "semantic_fusion_node",
    "obstacle_tracking_node",
    "behavior_manager_node",
    "semantic_velocity_node",
]


def main():

    processes = []

    try:
        for name in NODES:

            process = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    f"mobile_robot_semantic.{name}",
                ],
                cwd=str(WORKSPACE),
                start_new_session=True,
            )

            processes.append(process)

            print(
                f"[N3] {name} : PID {process.pid}",
                flush=True,
            )

            time.sleep(0.5)

            if process.poll() is not None:
                raise RuntimeError(
                    f"{name} s'est arrêté au démarrage"
                )

        print(
            "\n[N3] Cinq processus démarrés.",
            flush=True,
        )

        while True:

            for name, process in zip(NODES, processes):
                if process.poll() is not None:
                    raise RuntimeError(
                        f"{name} s'est arrêté : "
                        f"code {process.returncode}"
                    )

            time.sleep(1.0)

    except KeyboardInterrupt:
        print("\n[N3] Arrêt demandé.", flush=True)

    finally:

        for process in processes:
            if process.poll() is None:
                os.killpg(
                    process.pid,
                    signal.SIGINT,
                )

        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(
                    process.pid,
                    signal.SIGKILL,
                )
                process.wait()

        print("[N3] Processus arrêtés.", flush=True)


if __name__ == "__main__":
    main()
