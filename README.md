# RoboGenesis

Autonomous robotics simulation, SLAM maze-solving, and hardware-bridged 3D digital twin workspace.

---

## Projects in This Repository

### 1. AeroClean Maze Studio (`vacuum_studio/`)
A browser-based 3D autonomous robotics & SLAM maze-solving workstation built with Three.js, featuring a zero-dependency WebSocket Hardware Abstraction Layer (HAL) and **Webots / Gazebo** world exporters.

- **Multi-Algorithm Maze Solver:**
  - **Smart Frontier + Weighted A\*** (information-gain frontier exploration + turn- & carpet-penalized A\*)
  - **Dijkstra / Flood-Fill**
  - **Pledge Wall Follower** (escapes braided/looped islands)
- **Interactive Maze Builder & Import/Export:**
  - 2D Precision Maze Designer (`28×28`, `40×40`, `52×52`) and 3D click-and-drag editing (Walls, Start, Goal, Carpet, No-Go Zones, Moving Obstacles)
  - Upload mazes from **`.txt`**, **`.json`**, or **`.png` / `.jpg` images**
  - Configurable **Maze Seed**, **Braiding % (loops)**, **2-Robot Cooperative SLAM**, and **Realistic LiDAR Noise & Carpet Slip**
- **Headless 3-Algorithm Benchmark:** Compares all 3 solvers on the current maze against the true shortest path (`Optimal Ratio`, `Time`, `Distance`, `Mapped %`, `Replans`).
- **Webots R2025a & Gazebo Integration:**
  - Export any maze to **Webots (`.wbt`)** (`TurtleBot3Burger` + `RpLidarA2`) or **Gazebo SDF (`.world`)**
  - Live bidirectional `/cmd_vel` and `/odom` WebSocket bridge (`ws://127.0.0.1:8766`)

#### Quick Start (`vacuum_studio`)
```bash
# 1. Serve the Studio UI
python3 -m http.server 8765 --directory vacuum_studio

# 2. (Optional) Start the WebSocket HAL Bridge for Webots / ROS 2 / ESP32
python3 vacuum_studio/hardware_bridge/ros2_ws_bridge.py

# 3. (Optional) Launch the bundled Webots R2025a maze world
flatpak run --filesystem="$(pwd)" com.cyberbotics.webots \
  "$(pwd)/vacuum_studio/webots_project/worlds/aeroclean_maze.wbt"
```
Open **http://localhost:8765** in your browser.

---

### 2. NEUROPATH AI (`neuropath_ai/`)
Python autonomous robotic navigation & predictive obstacle intelligence platform (Pygame GUI + CLI benchmarks & Impossible Maze Challenge).

```bash
python3 neuropath_ai/main.py --benchmark
python3 neuropath_ai/main.py --challenge
```
See [neuropath_ai/README.md](neuropath_ai/README.md) for full architecture and module details.

---

### 3. SWARM-X 3D (`swarm_x_3d/`)
Three.js multi-robot cooperative rescue & swarm intelligence 3D simulator.

```bash
python3 -m http.server 8767 --directory swarm_x_3d
```
Open **http://localhost:8767** in your browser.
