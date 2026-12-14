"""
Central configuration and dataclasses for NEUROPATH AI.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Dict, Tuple


class CellState(int, Enum):
    """Occupancy grid cell states."""
    UNKNOWN = 0
    TRAVERSABLE = 1
    WALL = 2
    HAZARD = 3
    DYNAMIC_OBSTACLE = 4


class RobotState(str, Enum):
    """High-level navigation and health states for the Robot Digital Twin."""
    IDLE = "IDLE"
    EXPLORING = "EXPLORING"
    NAVIGATING = "NAVIGATING"
    REPLANNING = "REPLANNING"
    AVOIDING_OBSTACLE = "AVOIDING OBSTACLE"
    FAULT_DETECTED = "FAULT DETECTED"
    RECOVERING = "RECOVERING"
    MISSION_COMPLETE = "MISSION COMPLETE"
    MISSION_FAILED = "MISSION FAILED"


class PlannerAlgorithm(str, Enum):
    """Available path planning algorithms."""
    ADAPTIVE = "NeuroPath Adaptive"
    ASTAR = "A*"
    DIJKSTRA = "Dijkstra"
    BFS = "BFS"


class ObstaclePattern(str, Enum):
    """Movement patterns for dynamic obstacles."""
    PATROL = "PATROL"
    LOOP = "LOOP"
    ERRATIC = "ERRATIC"
    INTERCEPTOR = "INTERCEPTOR"


class FaultType(str, Enum):
    """Simulated robotic subsystem faults."""
    NONE = "NONE"
    SENSOR_FAILURE = "SENSOR_FAILURE"
    PATH_BLOCKED = "PATH_BLOCKED"
    UNEXPECTED_OBSTACLE = "UNEXPECTED_OBSTACLE"
    LOCALIZATION_UNCERTAINTY = "LOCALIZATION_UNCERTAINTY"
    MOVEMENT_FAILURE = "MOVEMENT_FAILURE"


@dataclass
class CostWeights:
    """Configurable weights for the multi-objective adaptive cost function."""
    distance: float = 1.0
    collision_risk: float = 4.5
    turns: float = 0.65
    energy: float = 0.8
    unknown_uncertainty: float = 1.4
    experience: float = 2.5

    def to_dict(self) -> Dict[str, float]:
        return {
            "distance": self.distance,
            "collision_risk": self.collision_risk,
            "turns": self.turns,
            "energy": self.energy,
            "unknown_uncertainty": self.unknown_uncertainty,
            "experience": self.experience,
        }


@dataclass
class SimulationConfig:
    """Runtime configuration for environment, robot, intelligence, and UI."""
    grid_rows: int = 21
    grid_cols: int = 21
    seed: int = 42
    braid_factor: float = 0.45          # Loops in maze so multiple alternative routes exist
    hazard_ratio: float = 0.06          # Fraction of traversable cells marked as hazard zones
    num_dynamic_obstacles: int = 3
    partial_observability: bool = True

    # Robot parameters
    sensor_range: int = 5
    sensor_rays: int = 32
    initial_battery: float = 100.0
    step_energy_cost: float = 0.28
    turn_energy_cost: float = 0.12
    scan_energy_cost: float = 0.03
    recovery_energy_cost: float = 1.00
    robot_step_interval: float = 0.24   # Seconds per logical simulation step

    # Predictive obstacle intelligence
    prediction_horizon: int = 6
    safety_margin_cells: float = 1.2

    # Failure & recovery parameters
    auto_fault_probability: float = 0.0  # 0.0 for deterministic runs unless enabled
    max_recovery_attempts: int = 3

    # Learning
    learning_enabled: bool = True
    algorithm: PlannerAlgorithm = PlannerAlgorithm.ADAPTIVE
    weights: CostWeights = field(default_factory=CostWeights)

    # UI dimensions
    window_width: int = 1480
    window_height: int = 900
    fps: int = 60


# Futuristic Dark-Navy Scientific Theme
THEME: Dict[str, Tuple[int, int, int]] = {
    "bg_root": (7, 13, 25),
    "bg_panel": (12, 22, 40),
    "bg_card": (18, 32, 56),
    "bg_card_alt": (22, 39, 68),
    "border": (35, 62, 102),
    "border_glow": (0, 210, 255),
    "text_primary": (232, 242, 255),
    "text_secondary": (146, 172, 206),
    "text_muted": (92, 118, 152),
    "cyan": (0, 229, 255),
    "electric_blue": (41, 121, 255),
    "safe_green": (0, 230, 118),
    "warning_amber": (255, 179, 0),
    "danger_red": (255, 61, 113),
    "purple": (179, 136, 255),
    "wall": (24, 42, 72),
    "wall_edge": (46, 78, 126),
    "unknown": (9, 16, 30),
    "explored": (16, 29, 51),
    "hazard": (110, 32, 52),
    "hazard_border": (255, 82, 118),
    "start": (0, 200, 130),
    "goal": (0, 229, 255),
}
