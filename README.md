# 2D SLAM Pipeline for Differential Drive Robot (ROS2)

![ROS2](https://img.shields.io/badge/ROS2-Humble%2FIron-blue)
![Python](https://img.shields.io/badge/Python-3.10+-blue)
![License](https://img.shields.io/badge/License-MIT-green)

## Project Overview

**TL;DR:** Engineered a real-time SLAM pipeline fusing LiDAR and odometry for robust localization and occupancy grid mapping.

This project implements an end-to-end SLAM (Simultaneous Localization and Mapping) system for a differential drive robot using **ROS 2** and **Python**. It integrates sensor data from wheel encoders and a 2D LiDAR to generate consistent occupancy grid maps and reliable state estimation.

### Key Contributions

- **Sensor Fusion:** Fused wheel encoder odometry with 2D LiDAR scan matching to generate consistent occupancy grid maps.
- **Simulation:** Simulated sensor noise and robot kinematics in **Gazebo** for realistic validation.
- **Optimization:** Tuned scan alignment and localization parameters to minimize drift and improve map convergence.
- **Visualization:** Visualized pose estimation and mapping consistency in **RViz2** to evaluate robustness.

---

## Features

- **Real-time SLAM:** Utilizes `slam_toolbox` for online asynchronous mapping.
- **Reactive Control:** Custom Python-based wall follower node using LiDAR data.
- **Autonomous Navigation:** Integration with the **Nav2** stack for path planning and obstacle avoidance.
- **Simulation Environment:** Custom Gazebo worlds (Maze) for testing algorithms.

---

## Technical Stack

- **Framework:** ROS 2 (Humble/Iron)
- **Language:** Python, XML (Launch/URDF)
- **Simulation:** Gazebo Classic / Ignition
- **Visualization:** RViz2
- **Key Libraries:** `rclpy`, `slam_toolbox`, `nav2`, `geometry_msgs`, `sensor_msgs`

---

## Installation

### Prerequisites

- Ubuntu 22.04 (for ROS 2 Humble)
- ROS 2 Humble installed ([Guide](https://docs.ros.org/en/humble/Installation.html))
- Gazebo and ROS 2 Gazebo packages

### Setup

1. Create a ROS 2 workspace (if you haven't already):

    ```bash
    mkdir -p ~/ros2_ws/src
    cd ~/ros2_ws/src
    ```

2. Clone this repository:

    ```bash
    # Replace <repo_url> with your actual repository URL
    git clone <repo_url> pathfinder
    ```

3. Install dependencies:

    ```bash
    cd ~/ros2_ws
    rosdep install --from-paths src -y --ignore-src
    ```

4. Build the workspace:

    ```bash
    colcon build --symlink-install --packages-select pathfinder
    ```

5. Source the overlay:

    ```bash
    source install/setup.bash
    ```

---

## Usage

### 1. Launch Full SLAM Demo (Recommended)

This launches the robot in a Gazebo maze, starts the SLAM toolbox, enables the wall follower for autonomous exploration, and opens RViz.

```bash
ros2 launch pathfinder wall_follower_slam_launch.py
```

### 2. Standalone Simulation

To launch only the simulation with the robot:

```bash
ros2 launch pathfinder single_bot_sim.launch.py world:=path/to/my_world.world
```

### 3. Navigation (Nav2)

To launch the navigation stack (requires a map or active SLAM):

```bash
ros2 launch pathfinder navigation_launch.py
```

---

## Modules

### Nodes

- **`wall_follower_node.py`**: A reactive controller that subscribes to `/scan` and publishes `cmd_vel`. It implements a logic to keep the robot at a fixed distance from walls, enabling autonomous exploration for mapping.

### Launch Files

- **`wall_follower_slam_launch.py`**: Main entry point. Orchestrates Gazebo, Robot State Publisher, SLAM Toolbox, RViz, and the Control Node.
- **`slam_online_async_launch.py`**: Configures and launches `slam_toolbox` in async mode.
- **`generic_spawn.py`**: Helper script to spawn entities in Gazebo.

---

## Future Improvements

- [ ] Implement Frontier Exploration for automated mapping.
- [ ] Integate AMCL for localization in existing maps.
- [ ] Add 3D Lidar support.

## Reference

Inspiration from [hcdiekmann](https://github.com/hcdiekmann/pathfinder).
