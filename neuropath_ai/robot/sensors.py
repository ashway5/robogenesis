"""
Simulated Multi-Ray LiDAR / Proximity Sensors for NEUROPATH AI.
Handles line-of-sight visibility, dynamic obstacle detection, and fault modes.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple
import numpy as np

from neuropath_ai.config import CellState
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacle
from neuropath_ai.environment.maze_generator import EnvironmentMap

Coord = Tuple[int, int]


@dataclass
class SensorReading:
    """Output from one sensor sweep."""
    valid: bool
    fault_mode: Optional[str]
    observed_static: Dict[Coord, CellState] = field(default_factory=dict)
    observed_dynamic: Dict[Coord, DynamicObstacle] = field(default_factory=dict)
    ray_endpoints: List[Tuple[float, float, bool]] = field(default_factory=list)
    min_clearance: float = 0.0
    front_clearance: float = 0.0


class SimulatedSensors:
    """360-degree raycasting proximity & hazard sensor suite."""

    def __init__(self, sensor_range: int = 5, num_rays: int = 32, seed: int = 42) -> None:
        self.sensor_range = sensor_range
        self.num_rays = num_rays
        self.rng = np.random.default_rng(seed)

        self.healthy: bool = True
        self.fault_mode: Optional[str] = None  # "DROPOUT", "NOISE", "FREEZE"
        self.permanent_failure: bool = False
        self._last_reading: Optional[SensorReading] = None

    def reset(self) -> None:
        self.healthy = True
        self.fault_mode = None
        self.permanent_failure = False
        self._last_reading = None

    def trigger_fault(self, mode: str = "DROPOUT", permanent: bool = False) -> None:
        self.healthy = False
        self.fault_mode = mode
        self.permanent_failure = permanent

    def repair(self) -> bool:
        """Attempt autonomous sensor recalibration/reset. Fails if permanent hardware fault."""
        if self.permanent_failure:
            return False
        self.healthy = True
        self.fault_mode = None
        return True

    def scan(
        self,
        robot_pos: Coord,
        heading_deg: float,
        env: EnvironmentMap,
        dynamic_obstacles: Dict[Coord, DynamicObstacle],
        partial_observability: bool = True,
    ) -> SensorReading:
        """Perform a simulated LiDAR + proximity scan from `robot_pos`."""
        if not self.healthy and self.fault_mode == "DROPOUT":
            return SensorReading(
                valid=False,
                fault_mode="DROPOUT",
                min_clearance=0.0,
                front_clearance=0.0,
            )

        if not self.healthy and self.fault_mode == "FREEZE" and self._last_reading is not None:
            frozen = SensorReading(
                valid=False,
                fault_mode="FREEZE",
                observed_static=dict(self._last_reading.observed_static),
                observed_dynamic=dict(self._last_reading.observed_dynamic),
                ray_endpoints=list(self._last_reading.ray_endpoints),
                min_clearance=self._last_reading.min_clearance,
                front_clearance=self._last_reading.front_clearance,
            )
            return frozen

        observed_static: Dict[Coord, CellState] = {}
        observed_dynamic: Dict[Coord, DynamicObstacle] = {}
        ray_endpoints: List[Tuple[float, float, bool]] = []
        min_clearance = float(self.sensor_range)
        front_clearance = float(self.sensor_range)

        rr, rc = robot_pos
        observed_static[robot_pos] = CellState(int(env.grid[rr, rc]))

        effective_range = self.sensor_range if partial_observability else max(env.rows, env.cols)

        # Raycast in 360 degrees
        step_size = 0.25
        for i in range(self.num_rays):
            angle_deg = (360.0 * i) / self.num_rays
            rad = math.radians(angle_deg)
            dr = -math.sin(rad)  # up is -row in grid coordinates
            dc = math.cos(rad)   # right is +col

            hit = False
            hit_dist = float(effective_range)
            end_r, end_c = float(rr), float(rc)

            steps = int(effective_range / step_size)
            for s in range(1, steps + 1):
                dist = s * step_size
                fr = rr + dr * dist
                fc = rc + dc * dist
                cr = int(round(fr))
                cc = int(round(fc))

                if not env.in_bounds((cr, cc)):
                    hit = True
                    hit_dist = dist
                    end_r, end_c = fr, fc
                    break

                cell_val = CellState(int(env.grid[cr, cc]))
                if dist <= self.sensor_range or not partial_observability:
                    observed_static[(cr, cc)] = cell_val

                if (cr, cc) in dynamic_obstacles and (cr, cc) != robot_pos:
                    if dist <= self.sensor_range or not partial_observability:
                        observed_dynamic[(cr, cc)] = dynamic_obstacles[(cr, cc)]
                    hit = True
                    hit_dist = dist
                    end_r, end_c = fr, fc
                    break

                if cell_val == CellState.WALL:
                    hit = True
                    hit_dist = dist
                    end_r, end_c = fr, fc
                    break

                end_r, end_c = fr, fc

            if hit and hit_dist < min_clearance:
                min_clearance = hit_dist

            # Check rays within +/- 30 degrees of heading for front clearance
            angle_diff = abs(((angle_deg - heading_deg + 180.0) % 360.0) - 180.0)
            if angle_diff <= 30.0 and hit_dist < front_clearance:
                front_clearance = hit_dist

            # Only store visualization endpoints within sensor_range
            vis_dist = min(hit_dist, float(self.sensor_range))
            vis_r = rr + dr * vis_dist
            vis_c = rc + dc * vis_dist
            ray_endpoints.append((vis_r, vis_c, hit and hit_dist <= self.sensor_range))

        # If NOISE fault is active, inject corrupted range & mark invalid
        valid = True
        if not self.healthy and self.fault_mode == "NOISE":
            valid = False
            min_clearance = max(0.2, min_clearance + float(self.rng.normal(0.0, 1.2)))
            front_clearance = max(0.2, front_clearance + float(self.rng.normal(0.0, 1.2)))

        reading = SensorReading(
            valid=valid,
            fault_mode=self.fault_mode,
            observed_static=observed_static,
            observed_dynamic=observed_dynamic,
            ray_endpoints=ray_endpoints,
            min_clearance=round(min_clearance, 2),
            front_clearance=round(front_clearance, 2),
        )
        if valid:
            self._last_reading = reading
        return reading
