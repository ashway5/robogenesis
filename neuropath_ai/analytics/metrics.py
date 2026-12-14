"""
Real-Time Performance Metrics & Telemetry Tracking for NEUROPATH AI.
All values are computed strictly from observed simulation execution.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

from neuropath_ai.config import RobotState
from neuropath_ai.intelligence.decision_engine import DecisionEngine
from neuropath_ai.robot.virtual_robot import VirtualRobot


@dataclass
class MissionMetrics:
    """Snapshot of all competition-required performance metrics."""
    path_length: int = 0
    travel_time_steps: int = 0
    nodes_explored: int = 0
    replans: int = 0
    collisions: int = 0
    near_collisions: int = 0
    energy_consumed: float = 0.0
    exploration_pct: float = 0.0
    goal_completion_rate: Optional[float] = None
    prediction_accuracy: Optional[float] = None
    recovery_success_rate: Optional[float] = None
    missions_completed: int = 0
    missions_attempted: int = 0


class MetricsTracker:
    """Tracks live mission metrics and multi-mission completion rates."""

    def __init__(self) -> None:
        self.missions_attempted: int = 0
        self.missions_completed: int = 0
        self.completed_records: List[Dict[str, float]] = []

    def reset_session(self) -> None:
        self.missions_attempted = 0
        self.missions_completed = 0
        self.completed_records.clear()

    def record_mission_end(self, robot: VirtualRobot, engine: DecisionEngine) -> None:
        self.missions_attempted += 1
        success = robot.state == RobotState.MISSION_COMPLETE
        if success:
            self.missions_completed += 1
        self.completed_records.append(
            {
                "trial": float(self.missions_attempted),
                "success": 1.0 if success else 0.0,
                "path_length": float(max(0, len(robot.trail) - 1)),
                "steps": float(engine.tick),
                "collisions": float(engine.collisions_count),
                "near_collisions": float(engine.near_collisions_count),
                "energy": round(robot.energy_consumed, 2),
                "replans": float(engine.replans_count),
            }
        )

    def snapshot(
        self,
        robot: VirtualRobot,
        engine: DecisionEngine,
        exploration_ratio: float,
    ) -> MissionMetrics:
        gcr: Optional[float] = None
        if self.missions_attempted > 0:
            gcr = round((self.missions_completed / self.missions_attempted) * 100.0, 1)
        elif robot.state == RobotState.MISSION_COMPLETE:
            gcr = 100.0
        elif robot.state == RobotState.MISSION_FAILED:
            gcr = 0.0

        return MissionMetrics(
            path_length=max(0, len(robot.trail) - 1),
            travel_time_steps=engine.tick,
            nodes_explored=engine.nodes_explored_total,
            replans=engine.replans_count,
            collisions=engine.collisions_count,
            near_collisions=engine.near_collisions_count,
            energy_consumed=round(robot.energy_consumed, 2),
            exploration_pct=round(exploration_ratio * 100.0, 1),
            goal_completion_rate=gcr,
            prediction_accuracy=engine.predictor.accuracy_percent(),
            recovery_success_rate=engine.recovery_manager.success_rate_percent(),
            missions_completed=self.missions_completed,
            missions_attempted=self.missions_attempted,
        )
