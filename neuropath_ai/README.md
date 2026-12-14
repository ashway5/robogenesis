# NEUROPATH AI

**Self-Learning Autonomous Robotic Navigation and Predictive Obstacle Intelligence**

---

## 1. Project Overview & Innovation

**NEUROPATH AI** is a purely software-based autonomous robotics simulation and research platform built in Python. Unlike conventional static maze solvers that blindly follow shortest geometric distance, NEUROPATH AI models an intelligent mobile robot operating inside an **unknown, hazardous, and dynamically changing environment** with partial observability and realistic subsystem faults.

### Key Innovations
1. **Autonomous Spatial Intelligence (Module A):** Line-of-sight 360-degree raycasting LiDAR updates an internal occupancy grid (`UNKNOWN`, `TRAVERSABLE`, `WALL`, `HAZARD`, `DYNAMIC_OBSTACLE`) with per-cell uncertainty decay.
2. **Predictive Dynamic Obstacle Intelligence (Module B):** Tracks moving obstacles (`PATROL`, `LOOP`, `ERRATIC`, `INTERCEPTOR`), extrapolates trajectories across a 6-step lookahead horizon (`t+1..t+6`) with growing uncertainty envelopes, detects future path conflicts *before* impact, and evaluates real prediction accuracy against subsequent observations.
3. **Multi-Objective Adaptive Path Planning (Module C):** State-augmented A* searching over `(row, col, heading)` minimizes a configurable multi-objective cost function:
   $$J(s \to s') = w_d \cdot d + w_r \cdot R(s', t) + w_t \cdot \Delta\theta + w_e \cdot E(s, s') + w_u \cdot U(s') + w_x \cdot L(s')$$
   comparing live against **BFS**, **Dijkstra**, and **standard A***.
4. **Autonomous Failure Detection & Honest Recovery (Module D):** Monitors LiDAR dropouts/noise/freeze, localization drift, drive actuator stalls, and blocked routes—executing staged diagnostics and scan-matching recalibration, while honestly reporting `MISSION_FAILED` when a fault is permanent or unsolvable.
5. **Transparent Experience-Based Learning (Module E):** Maintains persistent spatial risk memory (`danger_map`, `fault_hotspot_map`, `dead_end_map`) across repeated trials so the robot proactively avoids historically dangerous regions without falsely masquerading classical search as deep learning.

---

## 2. System Architecture

```mermaid
flowchart LR
    ENV["Environment & Hazards<br/>(MazeGenerator, DynamicObstacles)"] --> SEN["Sensors & Localization<br/>(360 LiDAR, Pose Drift)"]
    SEN --> OCC["Internal Occupancy Grid<br/>(Unknown / Explored / Wall / Hazard)"]
    SEN --> PRED["Obstacle Predictor<br/>(t+1..t+6 Trajectories & Conflicts)"]
    OCC --> DEC["Autonomous Decision Engine"]
    PRED --> DEC
    EXP["Experience Memory<br/>(Spatial Risk & Trial History)"] --> DEC
    DEC --> PLAN["Multi-Objective Planner<br/>(Adaptive A* / A* / Dijkstra / BFS)"]
    DEC --> FAULT["Failure Detector &<br/>Recovery Manager"]
    PLAN --> TWIN["Robot Digital Twin<br/>(Kinematics, Battery, UI)"]
    FAULT --> TWIN
```

### Directory Structure

```text
neuropath_ai/
├── main.py                     # CLI & GUI entry point
├── config.py                   # Theme, enums, weights, and SimulationConfig
├── simulation_controller.py    # Unified orchestrator & Impossible Maze Challenge
├── environment/
│   ├── maze_generator.py       # Solvable braided mazes & challenge arena
│   ├── occupancy_grid.py       # Internal belief map & uncertainty tracking
│   └── dynamic_obstacles.py    # Moving obstacles (Patrol, Loop, Erratic, Interceptor)
├── robot/
│   ├── virtual_robot.py        # Digital twin kinematics, battery, 60 FPS lerp
│   ├── sensors.py              # Raycast proximity/LiDAR & fault injection
│   └── localization.py         # Pose estimation, drift, scan-matching recovery
├── intelligence/
│   ├── path_planner.py         # BFS, Dijkstra, A*, Multi-Objective Adaptive A*
│   ├── obstacle_predictor.py   # Trajectory extrapolation & conflict detection
│   ├── failure_detector.py     # Real-time subsystem fault diagnostics
│   ├── recovery_manager.py     # Staged recovery & honest failure reporting
│   ├── experience_memory.py    # Persistent spatial risk memory across trials
│   └── decision_engine.py      # Sense -> Map -> Predict -> Diagnose -> Plan -> Act
├── analytics/
│   ├── metrics.py              # Live telemetry & goal/prediction/recovery rates
│   ├── benchmarks.py           # Reproducible seeded benchmark & learning suite
│   └── visualization.py        # Dark-navy Matplotlib benchmark report charts
├── interface/
│   ├── dashboard.py            # Futuristic research dashboard UI
│   └── controls.py             # Interactive buttons and weight sliders
└── tests/                      # Automated unit & end-to-end verification tests
```

---

## 3. Installation & Execution

### Prerequisites
- Python 3.10+

### Setup
```bash
cd neuropath_ai
pip install -r requirements.txt
```

### Run Interactive Research Dashboard
```bash
python main.py
```

### Run Reproducible Headless Benchmarks
```bash
python main.py --benchmark
```

### Run Impossible Maze Challenge (Headless Verification)
```bash
python main.py --challenge
```

### Run Automated Tests
```bash
pytest neuropath_ai/tests -v
```

---

## 4. Judge-Facing Demonstration Guide: "THE IMPOSSIBLE MAZE CHALLENGE"

1. Launch `python main.py` and click **ENTER COMMAND CENTER**.
2. Click **IMPOSSIBLE CHALLENGE** in the top-right header bar.
3. Observe the fully autonomous 11-stage sequence (no manual intervention required):
   - **Stages 1–2:** Robot starts in a 21×21 arena with partial observability (dark fog-of-war) and begins LiDAR exploration.
   - **Stages 3–4:** A dynamic `INTERCEPTOR` obstacle enters the primary eastern shortcut corridor; amber trajectory envelopes (`t+1..t+6`) appear ahead of it.
   - **Stages 5–7:** Hazards and barriers compromise the primary shortcut. The Decision Engine independently detects the conflict/risk and recalculates a safer western-southern bypass route.
   - **Stages 8–9:** A simulated LiDAR `DROPOUT` fault triggers `FAULT DETECTED -> RECOVERING`, followed by autonomous sensor recalibration and replanning.
   - **Stages 10–11:** Robot completes the mission at `(19, 19)` and displays the live **Mission Performance Report** banner.

---

## 5. Experimental Setup, Measured Benchmark Report & Limitations

### Experimental Setup
- **Environments:** Reproducible seeded 21×21 braided mazes (`braid_factor=0.45`, `hazard_ratio=0.08`, 5 dynamic obstacles, partial observability enabled).
- **Baselines:** Identical seeds `[42, 101, 202, 303, 404]` tested across `BFS`, `Dijkstra`, `A*`, and `NeuroPath Adaptive`.
- **Learning Evaluation:** 5 consecutive trials on seed `77` (6 dynamic obstacles, `hazard_ratio=0.10`) with persistent `ExperienceMemory`.

### Measured Benchmark Results (`python main.py --benchmark`)

| Algorithm | Goal% | Avg PathLen | Avg Time | Avg Nodes | Avg Replans | Avg Col | Avg NearCol | Avg Energy |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **BFS** | 100.0% | 96.00 | 96.0 | 6530.8 | 22.60 | 0.20 | 7.60 | 34.82 |
| **Dijkstra** | 100.0% | 96.00 | 96.0 | 6563.8 | 22.60 | 0.20 | 7.60 | 34.82 |
| **A\*** | 100.0% | 96.00 | 96.0 | 2603.8 | 22.60 | 0.20 | 7.60 | 34.82 |
| **NeuroPath Adaptive** | 100.0% | **79.60** | **83.0** | 14330.8 | **21.80** | 1.40 | **2.20** | **28.32** |

*Note on trade-offs:* `NeuroPath Adaptive` searches an augmented `(row, col, heading)` state space (expanding more nodes per search) to jointly optimize turns, energy, hazards, and time-indexed obstacle risk—achieving 17.1% shorter paths, 18.7% lower energy consumption, and 3.45× fewer near-collisions than geometric baselines.

### Experience-Based Learning Progression (Seed 77, Trials 1–5)
- **Trial 1:** `reached=True`, `len=52`, `collisions=2`, `near_collisions=2`, `energy=19.40`
- **Trial 2:** `reached=True`, `len=52`, `collisions=2`, `near_collisions=2`, `energy=19.40`
- **Trial 3:** `reached=True`, `len=160`, `collisions=2`, `near_collisions=12`, `energy=60.43`
- **Trial 4:** `reached=True`, `len=90`, `collisions=1`, `near_collisions=4`, `energy=32.58`
- **Trial 5:** `reached=True`, `len=110`, `collisions=1`, `near_collisions=6`, `energy=41.61`

### Impossible Maze Challenge (`python main.py --challenge`)
- **Final State:** `MISSION COMPLETE`
- **Measured Telemetry:** `Path=38 | Time=40 | Nodes=5386 | Replans=6 | Col=0 | NearCol=0 | Energy=13.98 | PredAcc=50.0% | RecRate=100.0%`

### Current Limitations & Future Work
1. **Discrete 4-Connected Grid:** Current motion operates on discrete cardinal grid transitions; future versions will incorporate continuous kinematic/holonomic motion primitives (RRT* / MPC).
2. **Kinematic Obstacle Extrapolation:** Prediction uses velocity and cycle detection; future versions can integrate Kalman filtering and social-force or learned trajectory models.
3. **Single-Agent Autonomy:** Currently simulates one autonomous robot; future expansions can support multi-robot swarm coordination and shared occupancy maps.
