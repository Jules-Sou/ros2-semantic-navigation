# Autonomous Mobile Robot Navigation with ROS 2 and Semantic Visual Perception

![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue) ![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-orange) ![Python](https://img.shields.io/badge/Python-3.10-blue) ![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-orange) ![YOLO](https://img.shields.io/badge/YOLO-v8-green)

![License](https://img.shields.io/badge/License-AGPL--3.0-blue)

## Project overview

Developed as part of a Master's thesis in Robotics and Artificial Intelligence, this project investigates autonomous mobile robot navigation in simulated indoor environments through the progressive integration of geometric, multimodal and semantic perception. A custom differential-drive robot is implemented using a modular ROS 2 architecture.

## Research objectives

- Model a differential-drive mobile robot using URDF/Xacro.
- Implement autonomous navigation using ROS 2 and Nav2.
- Integrate LiDAR and RGB-D depth perception.
- Investigate semantic perception using pretrained YOLOv8.
- Adapt robot velocity according to perceived obstacles.
- Compare three navigation architectures through controlled experiments.

## Robotic platform

The simulated platform includes differential-drive locomotion, a 2D LiDAR, an RGB-D camera, odometry, coordinate transformations, velocity control and safety mechanisms. Evaluation is conducted entirely in Gazebo Classic, with RViz2 visualization.

### Custom mobile robot

![Custom differential-drive robot](docs/images/mobile_robot.png)

### Sensor configuration

![Robot sensor configuration](docs/images/robot_sensors.png)

## Navigation architectures

| Level | Architecture | Main components |
|---|---|---|
| N1 | Geometric navigation | 2D LiDAR, SLAM Toolbox, AMCL, Nav2 |
| N2 | Multimodal navigation | N1 + RGB-D depth processing and filtered point cloud integration into the costmap |
| N3 | Semantic navigation | N2 + YOLOv8, geometric fusion, temporal tracking, behavior management and velocity adaptation |

N3 supports normal navigation, slowdown and stopping behaviors. Semantic adaptation does not eliminate all collision risks.

### Comparison of navigation levels

![Navigation architectures N1, N2 and N3](docs/architecture/navigation_comparison.png)

## System architecture

![ROS 2 system architecture](docs/architecture/system_architecture.png)

### Semantic perception and behavior adaptation

![Semantic navigation pipeline](docs/architecture/semantic_pipeline.png)

## ROS 2 packages

| Package | Description |
|---|---|
| `mobile_robot_actor_controller` | Dynamic human actor control |
| `mobile_robot_bringup` | System orchestration and launch files |
| `mobile_robot_description` | Robot modeling and URDF/Xacro |
| `mobile_robot_evaluation` | Experimental data collection and evaluation |
| `mobile_robot_gazebo` | Simulation environments |
| `mobile_robot_interfaces` | Custom ROS 2 interfaces |
| `mobile_robot_navigation` | Mapping, localization and navigation |
| `mobile_robot_perception` | RGB-D depth processing |
| `mobile_robot_semantic` | Detection, fusion, tracking and behavior management |

## Simulation environment

The experimental environment represents an indoor space with static obstacles and a dynamic human actor used to evaluate navigation under changing conditions.

![Indoor simulation environment](docs/images/indoor_environment.png)

## Experimental methodology

The final campaign compares N1, N2 and N3 in two scenarios: S1 (static indoor environment) and S2 (indoor environment with a dynamic human actor). Each mission follows four predefined waypoints.

| Parameter | Value |
|---|---:|
| Navigation architectures | 3 |
| Scenarios | 2 |
| Repetitions per configuration | 5 |
| Total missions | 30 |
| Waypoints per mission | 4 |

Evaluation metrics include mission success, duration, distance traveled, collision count, minimum obstacle clearance, CPU and RAM usage, and semantic behavior and velocity adaptation.

### Experimental waypoints

![Experimental navigation waypoints](docs/images/experimental_waypoints.png)

### Automated evaluation framework

![Automated evaluation architecture](docs/architecture/evaluation_architecture.png)

## Experimental results

**28 of 30 missions succeeded (93.33%).** All 30 missions were valid.

| Level | Scenario | Success | Mean duration (s) | Mean collision count | Mean CPU (%) | Mean RAM (MB) |
|---|---|---:|---:|---:|---:|---:|
| N1 | S1 | 5/5 | 122.72 | 0.0 | 24.61 | 1693 |
| N1 | S2 | 4/5 | 125.95 | 2.4 | 20.72 | 1689 |
| N2 | S1 | 5/5 | 132.86 | 0.0 | 31.40 | 1885 |
| N2 | S2 | 5/5 | 120.82 | 0.2 | 28.32 | 1893 |
| N3 | S1 | 5/5 | 131.06 | 0.0 | 47.50 | 2511 |
| N3 | S2 | 4/5 | 130.70 | 1.8 | 40.59 | 2528 |

Duration averages use successful missions; collision and resource averages use all valid missions. N2 achieved the highest observed success rate. N3 adds semantic behavior adaptation but requires more computing resources and does not eliminate collision risk. These descriptive results are limited to five repetitions per configuration.

### Mission success rate
![Success rate](results/figures/01_success_rate.png)

### Mission duration
![Mission duration](results/figures/02_mission_duration.png)

### Collision count
![Collision count](results/figures/04_collision_count.png)

### Minimum obstacle clearance
![Minimum clearance](results/figures/05_minimum_clearance.png)

### Semantic behavior adaptation
![Semantic adaptation](results/figures/08_semantic_adaptation.png)

### N3 velocity adaptation
![Velocity adaptation](results/figures/13_n3_speed_adaptation.png)

See the [metrics](results/metrics/) and [additional figures](results/figures/) for the comparative results.

## Technologies and development environment

- Ubuntu 22.04 LTS, ROS 2 Humble, Python 3.10 and C++.
- Gazebo Classic 11, RViz2, URDF/Xacro.
- Nav2, SLAM Toolbox and AMCL.
- YOLOv8, PyTorch and OpenCV.
- Intel Core i5-8350U processor and 8 GB RAM.

## Installation and reproducibility

The workspace uses colcon and requires ROS 2 Humble, Gazebo Classic, Nav2, SLAM Toolbox and the Python dependencies listed in [requirements.txt](requirements.txt). See the [installation guide](docs/installation.md) and [experimental protocol](docs/experimental_protocol.md). Clean-machine reproduction remains unverified.

## Demonstration

The N3 demonstration script supports two independent visualization modes. From the configured workspace with all required dependencies installed and ROS 2 sourced:

```bash
python3 scripts/demo_n3.py --mode gazebo
```

```bash
python3 scripts/demo_n3.py --mode rviz
```

Run these modes separately. The demonstration video was recorded using a smartphone because simultaneous screen recording and simulation exceeded the available computing resources.

## Limitations and future work

- Evaluation is limited to simulation.
- Computational constraints affect real-time perception and visualization.
- Semantic perception depends on pretrained object detection performance.
- The simulated human actor follows simplified prescribed behavior.
- Semantic adaptation does not eliminate all collision risks.

Future work includes physical robot deployment, improved dynamic obstacle interaction and computational optimization.

## License

The integrated software project is licensed under
[AGPL-3.0](LICENSE).

Existing Apache-2.0 license notices in the ROS 2
packages are retained.

See [Third-Party Notices](THIRD_PARTY_NOTICES.md)
for information about external dependencies.

## Author

**Souleye Faye** — Master's degree project in Robotics and Artificial Intelligence.

Research interests: autonomous robotics, artificial intelligence, computer vision, multisensor fusion, robot localization and navigation.

## Acknowledgments

Academic supervision: Madiop Diouf.

This project builds upon the ROS 2, Nav2, SLAM Toolbox, Gazebo, OpenCV and Ultralytics ecosystems.
