"""
Virtual Robot Digital Twin (NEUROPATH AI).
Tracks kinematic state, smooth 60 FPS interpolation, energy/battery model,
movement faults, and real-time decision telemetry.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple

from neuropath_ai.config import CellState, RobotState
from neuropath_ai.environment.maze_generator import EnvironmentMap

Coord = Tuple[int, int]


def delta_to_heading_deg(dr: int, dc: int) -> float:
    """Convert grid step (dr, dc) to heading angle in degrees (0=East, 90=North)."""
    if (dr, dc) == (0, 1):
        return 0.0
    if (dr, dc) == (-1, 0):
        return 90.0
    if (dr, dc) == (0, -1):
        return 180.0
    if (dr, dc) == (1, 0):
        return 270.0
    return 0.0


def angular_diff_deg(a: float, b: float) -> float:
    return abs(((a - b + 180.0) % 360.0) - 180.0)


@dataclass
class StepOutcome:
    moved: bool
    turned: bool
    energy_used: float
    hit_wall: bool = False
    entered_hazard: bool = False
    actuator_stalled: bool = False


class VirtualRobot:
    """Digital twin of the autonomous mobile robot."""

    def __init__(
        self,
        start_pos: Coord = (1, 1),
        initial_battery: float = 100.0,
        step_energy_cost: float = 0.45,
        turn_energy_cost: float = 0.20,
        scan_energy_cost: float = 0.05,
    ) -> None:
        self.start_pos = start_pos
        self.initial_battery = initial_battery
        self.step_energy_cost = step_energy_cost
        self.turn_energy_cost = turn_energy_cost
        self.scan_energy_cost = scan_energy_cost

        self.pos: Coord = start_pos
        self.render_r: float = float(start_pos[0])
        self.render_c: float = float(start_pos[1])
        self.heading_deg: float = 0.0
        self.render_heading_deg: float = 0.0

        self.battery: float = initial_battery
        self.energy_consumed: float = 0.0
        self.state: RobotState = RobotState.IDLE
        self.objective: str = "Await Mission Start"
        self.decision_explanation: str = "Systems initialized. Ready for autonomous deployment."
        self.trail: List[Coord] = [start_pos]

        # Movement fault simulation
        self.movement_fault_active: bool = False
        self.permanent_movement_failure: bool = False
        self.stall_count: int = 0

    def reset(self, start_pos: Coord) -> None:
        self.start_pos = start_pos
        self.pos = start_pos
        self.render_r = float(start_pos[0])
        self.render_c = float(start_pos[1])
        self.heading_deg = 0.0
        self.render_heading_deg = 0.0
        self.battery = self.initial_battery
        self.energy_consumed = 0.0
        self.state = RobotState.IDLE
        self.objective = "Reach Target Goal"
        self.decision_explanation = "Digital twin reset at origin."
        self.trail = [start_pos]
        self.movement_fault_active = False
        self.permanent_movement_failure = False
        self.stall_count = 0

    def consume_energy(self, amount: float) -> None:
        self.energy_consumed += amount
        self.battery = max(0.0, self.battery - amount)

    def trigger_movement_fault(self, permanent: bool = False) -> None:
        self.movement_fault_active = True
        self.permanent_movement_failure = permanent

    def clear_movement_fault(self) -> bool:
        if self.permanent_movement_failure:
            return False
        self.movement_fault_active = False
        self.stall_count = 0
        return True

    def execute_move(self, target_pos: Coord, env: EnvironmentMap) -> StepOutcome:
        """Attempt to move one cell to `target_pos` on the ground-truth environment."""
        if self.battery <= 0.0:
            return StepOutcome(moved=False, turned=False, energy_used=0.0, actuator_stalled=True)

        if target_pos == self.pos:
            self.consume_energy(self.scan_energy_cost)
            return StepOutcome(moved=False, turned=False, energy_used=self.scan_energy_cost)

        dr = target_pos[0] - self.pos[0]
        dc = target_pos[1] - self.pos[1]
        desired_heading = delta_to_heading_deg(dr, dc)
        angle_delta = angular_diff_deg(self.heading_deg, desired_heading)
        turned = angle_delta > 1.0
        turn_cost = (angle_delta / 90.0) * self.turn_energy_cost if turned else 0.0

        # Actuator stall simulation
        if self.movement_fault_active:
            self.stall_count += 1
            self.heading_deg = desired_heading
            total_cost = turn_cost + 0.15
            self.consume_energy(total_cost)
            return StepOutcome(
                moved=False,
                turned=turned,
                energy_used=total_cost,
                actuator_stalled=True,
            )

        # Check ground-truth collision
        if not env.is_traversable(target_pos):
            self.heading_deg = desired_heading
            total_cost = turn_cost + 0.25
            self.consume_energy(total_cost)
            return StepOutcome(
                moved=False,
                turned=turned,
                energy_used=total_cost,
                hit_wall=True,
            )

        # Valid move
        self.heading_deg = desired_heading
        self.pos = target_pos
        self.trail.append(target_pos)

        entered_hazard = env.grid[target_pos[0], target_pos[1]] == CellState.HAZARD
        terrain_mult = 2.0 if entered_hazard else 1.0
        total_cost = turn_cost + self.step_energy_cost * terrain_mult + self.scan_energy_cost
        self.consume_energy(total_cost)

        return StepOutcome(
            moved=True,
            turned=turned,
            energy_used=total_cost,
            entered_hazard=entered_hazard,
        )

    def update_animation(self, dt: float) -> None:
        """Smoothly interpolate display pose and heading at 60 FPS."""
        lerp_rate = min(1.0, dt * 14.0)
        self.render_r += (self.pos[0] - self.render_r) * lerp_rate
        self.render_c += (self.pos[1] - self.render_c) * lerp_rate

        # Shortest-angle interpolation for heading
        diff = ((self.heading_deg - self.render_heading_deg + 180.0) % 360.0) - 180.0
        self.render_heading_deg = (self.render_heading_deg + diff * min(1.0, dt * 16.0)) % 360.0
