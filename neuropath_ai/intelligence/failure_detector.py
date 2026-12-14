"""
Autonomous Failure Detection Subsystem (Module D).
Monitors sensor telemetry, localization residuals, actuator progress,
and route validity to diagnose subsystem faults in real time.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

from neuropath_ai.config import FaultType
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.robot.localization import PoseEstimate
from neuropath_ai.robot.sensors import SensorReading
from neuropath_ai.robot.virtual_robot import StepOutcome, VirtualRobot

Coord = Tuple[int, int]


@dataclass
class FaultEvent:
    """Structured diagnostic event emitted when a subsystem anomaly is detected."""
    fault_type: FaultType
    subsystem: str
    severity: str       # "CRITICAL", "HIGH", "MEDIUM"
    tick: int
    pos: Coord
    details: str


class FailureDetector:
    """Diagnoses sensor, localization, actuator, and path-validity faults."""

    def __init__(self) -> None:
        self.fault_history: List[FaultEvent] = []

    def reset(self) -> None:
        self.fault_history.clear()

    def inspect(
        self,
        tick: int,
        robot: VirtualRobot,
        sensor_reading: SensorReading,
        pose_estimate: PoseEstimate,
        occupancy: OccupancyGrid,
        planned_path: List[Coord],
        last_step: Optional[StepOutcome] = None,
    ) -> Optional[FaultEvent]:
        """
        Inspect all robot subsystems and return the highest-priority active fault,
        or None if nominal.
        """
        # 1. Battery depletion (fatal)
        if robot.battery <= 0.0:
            evt = FaultEvent(
                fault_type=FaultType.MOVEMENT_FAILURE,
                subsystem="Power / Propulsion",
                severity="CRITICAL",
                tick=tick,
                pos=robot.pos,
                details="Battery depleted (0.0%). Propulsion disabled.",
            )
            self.fault_history.append(evt)
            return evt

        # 2. Sensor subsystem fault
        if not sensor_reading.valid:
            evt = FaultEvent(
                fault_type=FaultType.SENSOR_FAILURE,
                subsystem="LiDAR / Proximity Array",
                severity="HIGH",
                tick=tick,
                pos=robot.pos,
                details=f"Sensor anomaly detected ({sensor_reading.fault_mode or 'INVALID'}): readings unreliable.",
            )
            self.fault_history.append(evt)
            return evt

        # 3. Actuator / movement stall
        if last_step and (last_step.actuator_stalled or last_step.hit_wall):
            evt = FaultEvent(
                fault_type=FaultType.MOVEMENT_FAILURE,
                subsystem="Drive Actuators",
                severity="HIGH",
                tick=tick,
                pos=robot.pos,
                details=(
                    "Drive stall detected: commanded displacement produced zero motion."
                    if last_step.actuator_stalled
                    else "Unexpected collision with unmapped static wall."
                ),
            )
            self.fault_history.append(evt)
            return evt

        # 4. Localization drift / uncertainty
        if not pose_estimate.confident:
            evt = FaultEvent(
                fault_type=FaultType.LOCALIZATION_UNCERTAINTY,
                subsystem="Odometry / Localization",
                severity="MEDIUM",
                tick=tick,
                pos=robot.pos,
                details=f"Localization uncertainty elevated (r={pose_estimate.uncertainty_radius:.2f} cells).",
            )
            self.fault_history.append(evt)
            return evt

        # 5. Unexpected obstacle or blocked next waypoint on active route
        if len(planned_path) >= 2:
            next_cell = planned_path[1]
            if not occupancy.is_passable_belief(next_cell):
                is_dyn = next_cell in occupancy.dynamic_cells
                evt = FaultEvent(
                    fault_type=FaultType.UNEXPECTED_OBSTACLE if is_dyn else FaultType.PATH_BLOCKED,
                    subsystem="Navigation / Route Monitor",
                    severity="MEDIUM",
                    tick=tick,
                    pos=robot.pos,
                    details=(
                        f"Dynamic obstacle blocking next waypoint {next_cell}."
                        if is_dyn
                        else f"Static obstruction discovered at waypoint {next_cell}."
                    ),
                )
                self.fault_history.append(evt)
                return evt

        return None
