# Installation and execution

## Environment

Reference environment: Ubuntu 22.04.5 LTS, ROS 2 Humble, Gazebo Classic 11.10.2, Python 3.10.12, Intel Core i5-8350U and 8 GB RAM. Install ROS 2 Humble first using the official Ubuntu installation instructions. The following reconstruction procedure has not yet been tested on a clean machine.

## Workspace

Several scripts assume the exact workspace path `~/memoire`. On a new machine, where that directory does not already exist:

```bash
git clone https://github.com/Jules-Sou/ros2-semantic-navigation.git ~/memoire
cd ~/memoire
```

Access permission is required while the repository is private. Do not clone over an existing workspace.

## ROS dependencies and build

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep python3-venv python3-pip python3-psutil python3-matplotlib python3-pandas libgazebo11-dev ros-humble-gazebo-ros-pkgs ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-rviz2 ros-humble-xacro
source /opt/ros/humble/setup.bash
# Run sudo rosdep init only if rosdep has not already been initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install
source install/setup.bash
```

## Semantic perception environment

Use system Python 3.10 to retain compatibility with ROS Python bindings. The virtual environment must expose system packages.

```bash
cd ~/memoire
python3 -m venv --system-site-packages .venv_yolo
.venv_yolo/bin/python3 -m pip install -r requirements.txt
.venv_yolo/bin/python3 -c "from ultralytics import YOLO; YOLO('yolov8n.pt')"
```

The model is downloaded separately and is not distributed in this repository. The pinned versions are those reported by the development machine; availability, CPU wheel selection, ABI compatibility and completeness of dependencies must be verified on the target machine. Consult upstream installation and licensing documentation if installation fails.

## Demonstration

```bash
cd ~/memoire
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/demo_n3.py --mode gazebo
```

After the first demonstration exits, run `python3 scripts/demo_n3.py --mode rviz` for the independent RViz2 demonstration with headless Gazebo. Outputs are stored under `resultats/demo_n3/`.

## Campaign

Use a fresh workspace or archive existing campaign outputs before running the campaign again.

```bash
python3 scripts/run_campaign.py --dry-run
```

Review the planned missions, then use `python3 scripts/run_campaign.py` to run the campaign. The script also exposes `--limit LIMIT`. The campaign may take considerable time. See the experimental protocol for the design and limitations.

## Reproducibility status

The original workspace was tested on the reference laptop. These installation instructions are a proposed reconstruction, not a verified clean-machine installation. The repository includes aggregate CSVs and figures, not the full raw logs or ROS bags. Additional runtime dependencies or simulation assets may need to be installed separately.
