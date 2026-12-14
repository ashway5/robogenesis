# AeroClean Studio — Commercial Autonomous Vacuum SLAM & Hardware Bridge

## 1. Clear Project Goal

**AeroClean Studio** is a commercial-style autonomous floor-care engineering workstation built to **design, validate, and bridge real-world robotic vacuum navigation algorithms** between a lightweight 3D digital twin and physical robot hardware.

Its core objectives are:
1. **Autonomous Indoor SLAM Mapping:** Discover unknown residential and office floorplans using 360-degree raycast LiDAR without pre-loaded maps.
2. **Commercial Coverage Planning:** Clean reachable floor space systematically using a **Boustrophedon (zig-zag lane) + A\* room-transition** planner—not random bouncing.
3. **Adaptive Floor & Obstacle Intelligence:** Boost suction power over carpet surfaces, reroute around moving people/pets, respect user-drawn No-Go zones, and automatically dock when cleaning completes or battery drops below 20%.
4. **Hardware-Ready Integration (HAL):** Expose standardized `/cmd_vel`, `/odom`, and `/map` (ROS OccupancyGrid) interfaces over WebSocket so the exact same planner can drive an ESP32/STM32 differential-drive base or a ROS 2 / Nav2 robot.

---

## 2. System Architecture

```text
┌──────────────────────────────────────────────────────────────────────────┐
│                        AEROCLEAN STUDIO (Browser UI)                     │
│  Top Bar (View Mode / HAL Status / Auto-Clean / Dock)                    │
│  Slim Tabbed Inspector (Mission | Hardware | Logs)                       │
│  3D Viewport (Three.js) + 2D SLAM Minimap + Bottom Telemetry Strip       │
└───────────────────────────────┬──────────────────────────────────────────┘
                                │
        ┌───────────────────────┼───────────────────────┐
        ▼                       ▼                       ▼
┌───────────────┐     ┌───────────────────┐     ┌────────────────────────┐
│  SlamGrid     │────▶│ VacuumAutonomousAI│────▶│    HardwareBridge      │
│  (60-ray LiDAR│     │ - Frontier SLAM   │     │ - Digital Twin Adapter │
│  OccupancyMap)│     │ - Boustrophedon   │     │ - WebSocket Bridge     │
└───────────────┘     │ - A* Transit      │     │   ws://localhost:8766  │
                      │ - Carpet Boost    │     └───────────┬────────────┘
                      │ - Auto-Docking    │                 │
                      └───────────────────┘                 ▼
                                                 ┌────────────────────────┐
                                                 │  ros2_ws_bridge.py     │
                                                 │  (Serial / ROS 2 Node) │
                                                 └────────────────────────┘
```

### Module Reference

| File | Responsibility |
| :--- | :--- |
| [index.html](index.html) / [styles.css](styles.css) | Commercial dark-slate workspace shell, 3-tab inspector, live minimap, native `<dialog>` documentation modal. |
| [js/config.js](js/config.js) | Physical scaling (`28×28` grid, `0.35 m/cell`), LiDAR constants (`60` rays, `7` cells), state machine colors. |
| [js/floorplanWorld.js](js/floorplanWorld.js) | Instanced 3D indoor environments (`2BR Apartment`, `Open Studio Loft`, `Office Suite`), furniture, carpet rugs, dock, dynamic obstacles. |
| [js/vacuumModel.js](js/vacuumModel.js) | Procedural low-poly commercial vacuum (chassis, raised LiDAR dome, spinning side brushes, LED status ring, drive wheels). |
| [js/slamGrid.js](js/slamGrid.js) | 360-ray LiDAR raycaster, occupancy state tracking (`UNKNOWN`, `FREE`, `WALL`, `CARPET`, `CLEANED`, `NOGO`), and ROS OccupancyGrid export. |
| [js/coveragePlanner.js](js/coveragePlanner.js) | Frontier exploration, boustrophedon lane coverage, A\* room transit, dynamic obstacle detours, carpet suction boost, and return-to-dock. |
| [js/hardwareBridge.js](js/hardwareBridge.js) | Hardware Abstraction Layer emitting `/cmd_vel` at 10 Hz and ingesting `/odom` telemetry over WebSocket. |
| [js/studioUI.js](js/studioUI.js) | Telemetry updates, live 2D SLAM minimap rendering, packet inspector, and logs. |
| [js/main.js](js/main.js) | Three.js WebGL renderer (capped pixel ratio `1.5`, shadows disabled for Intel iGPU), `OrbitControls`, and raycast floor tools. |
| [hardware_bridge/ros2_ws_bridge.py](hardware_bridge/ros2_ws_bridge.py) | Zero-dependency Python RFC-6455 WebSocket server translating Studio packets for real robot hardware. |

---

## 3. Autonomous Navigation & Cleaning Model

1. **Frontier SLAM Discovery (`_planFrontierStep`):**
   - In `Explore & Build SLAM Map Only` mode, the vacuum searches the known passable grid for the nearest frontier cell (a `FREE` cell bordering `UNKNOWN` space) and plans an A\* path to expand the map until the entire reachable floorplan is known.
2. **Boustrophedon Lane Coverage (`_planBoustrophedonStep`):**
   - In `Auto Clean` mode, the robot sweeps straight along its horizontal lane (`laneDir = +1 / -1`) while continuously scanning with LiDAR.
   - Upon hitting a wall, furniture, No-Go zone, or cleaned tile, it steps 1 row orthogonally and reverses direction (`laneDir = -laneDir`).
   - When an isolated room or alcove is fully cleaned, it runs a BFS + **A\* transition** to the nearest remaining uncleaned tile.
3. **Carpet Detection & Suction Boost:**
   - Standard hard floor runs at **`1800 Pa` / `240 RPM`**. Moving onto carpet automatically ramps to **`3500 Pa` / `320 RPM`**.
4. **Dynamic Avoidance & Sensor Recovery:**
   - Moving obstacles detected within 2 cells ahead trigger an A\* detour (`avoidSet`).
   - Simulated LiDAR faults halt propulsion immediately, run a self-diagnostic cycle, recalibrate, and resume cleanly.

---

## 4. Hardware Integration Protocol (Real Robot Setup)

### Step 1: Launch the Studio & Hardware Bridge
```powershell
# Terminal 1 — Serve AeroClean Studio
python -m http.server 8765 --directory vacuum_studio

# Terminal 2 — Optional Hardware WebSocket Bridge
python vacuum_studio/hardware_bridge/ros2_ws_bridge.py
```

### Step 2: Connect in the UI
Open the **Hardware** tab in the left inspector and click **Connect Hardware** (`ws://localhost:8766`).

### Outbound Actuator Packet (`/cmd_vel` @ 10 Hz)
```json
{
  "topic": "/cmd_vel",
  "stamp": 1734164000123,
  "linear_x": 0.72,
  "angular_z": -0.45,
  "suction_pa": 1800,
  "brush_rpm": 240
}
```
- **MCU Differential Drive Mapping (ESP32 / STM32):**
  $$v_L = v_x - \frac{\omega_z \cdot W}{2}, \quad v_R = v_x + \frac{\omega_z \cdot W}{2}$$
  where $W$ is wheel track width (meters), and `suction_pa` maps linearly (`0–3500 Pa`) to blower ESC/MOSFET PWM duty cycle.

### Inbound Telemetry Packet (`/odom`)
```json
{
  "topic": "/odom",
  "x": 1.40,
  "y": -2.10,
  "theta": 1.57,
  "battery_pct": 88.5
}
```

### Exporting Maps for ROS 2 / Nav2
Click **Export ROS OccupancyGrid (.json)** in the **Hardware** tab to download the live discovered map using standard ROS occupancy values (`-1` = unknown, `0` = free, `100` = wall/no-go) at `0.35 m` resolution.
