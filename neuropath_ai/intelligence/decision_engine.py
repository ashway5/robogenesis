"""
Autonomous Decision Engine (Integrates Modules A-E).
Coordinates sensing, occupancy mapping, obstacle prediction, proactive
conflict avoidance, failure detection/recovery, multi-objective planning,
and experience memory updates on every simulation step.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from neuropath_ai.config import CellState, FaultType, PlannerAlgorithm, RobotState, SimulationConfig
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacleManager
from neuropath_ai.environment.maze_generator import EnvironmentMap
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.experience_memory import ExperienceMemory
from neuropath_ai.intelligence.failure_detector import FailureDetector, FaultEvent
from neuropath_ai.intelligence.obstacle_predictor import ObstaclePredictor, PathConflict
from neuropath_ai.intelligence.path_planner import CostBreakdown, PathPlanResult, PathPlanner
from neuropath_ai.intelligence.recovery_manager import RecoveryManager
from neuropath_ai.robot.localization import LocalizationModule, PoseEstimate
from neuropath_ai.robot.sensors import SensorReading, SimulatedSensors
from neuropath_ai.robot.virtual_robot import StepOutcome, VirtualRobot

Coord = Tuple[int, int]


@dataclass
class TickReport:
    """Structured telemetry emitted after one logical decision cycle."""
    tick: int
    robot_state: RobotState
    moved: bool
    replanned: bool
    collision: bool
    near_collision: bool
    active_conflicts: List[PathConflict]
    fault: Optional[FaultEvent]
    explanation: str
    nodes_explored: int
    cost_breakdown: CostBreakdown
    sensor_reading: SensorReading
    pose_estimate: PoseEstimate


class DecisionEngine:
    """High-level autonomy loop uniting perception, prediction, planning, recovery, and learning."""

    def __init__(
        self,
        config: SimulationConfig,
        experience_memory: Optional[ExperienceMemory] = None,
        event_logger: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self.config = config
        self.planner = PathPlanner()
        self.predictor = ObstaclePredictor(horizon=config.prediction_horizon)
        self.failure_detector = FailureDetector()
        self.recovery_manager = RecoveryManager(
            max_attempts=config.max_recovery_attempts,
            recovery_energy_cost=config.recovery_energy_cost,
        )
        self.experience = experience_memory or ExperienceMemory(config.grid_rows, config.grid_cols)
        self.experience.enabled = config.learning_enabled
        self.log = event_logger or (lambda level, msg: None)

        self.planned_path: List[Coord] = []
        self.alternative_path: List[Coord] = []
        self.last_plan_result: Optional[PathPlanResult] = None
        self.last_sensor_reading: Optional[SensorReading] = None
        self.last_pose_estimate: Optional[PoseEstimate] = None
        self.active_conflicts: List[PathConflict] = []
        self.last_step_outcome: Optional[StepOutcome] = None

        self.replans_count: int = 0
        self.nodes_explored_total: int = 0
        self.collisions_count: int = 0
        self.near_collisions_count: int = 0
        self.tick: int = 0
        self._consecutive_yields: int = 0

    def reset(self, rows: int, cols: int) -> None:
        self.predictor.reset()
        self.failure_detector.reset()
        self.recovery_manager.reset()
        self.experience.resize_if_needed(rows, cols)
        self.experience.enabled = self.config.learning_enabled

        self.planned_path = []
        self.alternative_path = []
        self.last_plan_result = None
        self.last_sensor_reading = None
        self.last_pose_estimate = None
        self.active_conflicts = []
        self.last_step_outcome = None

        self.replans_count = 0
        self.nodes_explored_total = 0
        self.collisions_count = 0
        self.near_collisions_count = 0
        self.tick = 0
        self._consecutive_yields = 0

    def step(
        self,
        env: EnvironmentMap,
        occupancy: OccupancyGrid,
        obstacle_mgr: DynamicObstacleManager,
        robot: VirtualRobot,
        sensors: SimulatedSensors,
        localization: LocalizationModule,
    ) -> TickReport:
        """Execute one complete Sense -> Map -> Predict -> Diagnose -> Plan -> Act cycle."""
        self.tick += 1
        self.experience.enabled = self.config.learning_enabled

        if robot.pos == env.goal:
            robot.state = RobotState.MISSION_COMPLETE
            robot.objective = "Destination Reached"
            robot.decision_explanation = "Mission accomplished: robot safely docked at goal."
            return self._build_report(robot, False, False, False, False, None)

        if robot.state == RobotState.MISSION_FAILED:
            return self._build_report(robot, False, False, False, False, None)

        # 1. SENSE
        dyn_map = obstacle_mgr.occupied_positions()
        reading = sensors.scan(
            robot_pos=robot.pos,
            heading_deg=robot.heading_deg,
            env=env,
            dynamic_obstacles=dyn_map,
            partial_observability=self.config.partial_observability,
        )
        self.last_sensor_reading = reading

        pose = localization.update(
            true_pos=robot.pos,
            env=env,
            moved=bool(self.last_step_outcome and self.last_step_outcome.moved),
        )
        self.last_pose_estimate = pose

        # 2. MAP & PREDICT (only update belief/predictions when sensor is healthy)
        map_invalidated = False
        if reading.valid:
            changes = occupancy.update_from_observations(
                observed_static=reading.observed_static,
                observed_dynamic=reading.observed_dynamic.keys(),
            )
            occupancy.mark_visited(robot.pos)
            self.predictor.update_observations(
                observed_dynamic=reading.observed_dynamic,
                occupancy=occupancy,
                current_tick=self.tick,
            )

            # Check if newly discovered walls lie on our current planned path
            future_path_set = set(self.planned_path[1:])
            near_path_set = set(self.planned_path[1:3])
            if any(w in future_path_set for w in changes["new_walls"]):
                map_invalidated = True
                self.log("WARN", f"New wall discovered on active route; invalidating plan.")
            if any(d in near_path_set for d in changes["dynamic_seen"]):
                map_invalidated = True
        else:
            self.predictor.predictions.clear()

        # 3. DIAGNOSE & RECOVER
        fault = self.failure_detector.inspect(
            tick=self.tick,
            robot=robot,
            sensor_reading=reading,
            pose_estimate=pose,
            occupancy=occupancy,
            planned_path=self.planned_path,
            last_step=self.last_step_outcome,
        )
        self.last_step_outcome = None

        if fault is not None or self.recovery_manager.is_recovering:
            if fault is not None and not self.recovery_manager.is_recovering:
                self.log("FAULT", f"[{fault.subsystem}] {fault.details}")
                self.experience.record_incident(robot.pos, "fault", severity=1.0)
                if fault.fault_type == FaultType.MOVEMENT_FAILURE and self.planned_path:
                    self.experience.record_failed_route(self.planned_path[:4], weight=0.6)

            robot.state = RobotState.FAULT_DETECTED if not self.recovery_manager.is_recovering else RobotState.RECOVERING
            rec = self.recovery_manager.start_or_step_recovery(fault, robot, sensors, localization)
            robot.decision_explanation = rec.message
            robot.objective = "Subsystem Recovery"

            if rec.unrecoverable:
                robot.state = RobotState.MISSION_FAILED
                robot.objective = "Mission Aborted (Unrecoverable Fault)"
                self.log("ERROR", f"UNRECOVERABLE: {rec.message}")
                # Advance dynamic obstacles even when failed? Keep world consistent
                obstacle_mgr.step(env, self.tick, robot.pos)
                return self._build_report(robot, False, False, False, False, fault)

            if rec.in_progress:
                robot.state = RobotState.RECOVERING
                self.log("INFO", rec.message)
                obstacle_mgr.step(env, self.tick, robot.pos)
                return self._build_report(robot, False, False, False, False, fault)

            if rec.recovered:
                self.log("SUCCESS", rec.message)
                map_invalidated = map_invalidated or rec.requires_replan

        # 4. PROACTIVE CONFLICT PREDICTION (Module B)
        conflicts: List[PathConflict] = []
        if self.config.algorithm == PlannerAlgorithm.ADAPTIVE and self.planned_path:
            raw_conflicts = self.predictor.detect_path_conflicts(
                self.planned_path,
                safety_margin=self.config.safety_margin_cells,
            )
            conflicts = [c for c in raw_conflicts if c.severity == "CRITICAL" or c.step_index <= 3]
        self.active_conflicts = conflicts

        need_plan = (
            not self.planned_path
            or self.planned_path[0] != robot.pos
            or self.planned_path[-1] != env.goal
            or map_invalidated
            or bool(conflicts)
        )

        replanned = False
        if need_plan:
            if conflicts:
                c0 = conflicts[0]
                self.log(
                    "PREDICT",
                    f"Predicted conflict with {c0.obstacle_id} at {c0.robot_pos} (t+{c0.step_index}); rerouting.",
                )
                self.experience.record_incident(c0.robot_pos, "dynamic_conflict", severity=0.5)
                robot.state = RobotState.AVOIDING_OBSTACLE
            elif self.planned_path:
                robot.state = RobotState.REPLANNING

            # Adaptive uses time-indexed predictive risk instead of freezing moving obstacles as permanent walls;
            # baselines also fall back if oscillating on visited cells.
            block_dyn = (
                self.config.algorithm != PlannerAlgorithm.ADAPTIVE
                and int(occupancy.visit_counts[robot.pos[0], robot.pos[1]]) < 2
            )
            plan_res = self.planner.plan(
                algorithm=self.config.algorithm,
                start=robot.pos,
                goal=env.goal,
                occupancy=occupancy,
                heading_deg=robot.heading_deg,
                weights=self.config.weights,
                predictor=self.predictor if self.config.algorithm == PlannerAlgorithm.ADAPTIVE else None,
                experience=self.experience if self.config.algorithm == PlannerAlgorithm.ADAPTIVE else None,
                compute_alternative=True,
                treat_dynamic_as_blocked=block_dyn,
            )
            self.last_plan_result = plan_res
            self.nodes_explored_total += plan_res.nodes_explored

            if self.planned_path:
                self.replans_count += 1
                replanned = True

            if not plan_res.success or len(plan_res.path) < 2:
                # Check if a static route exists when ignoring transient dynamic obstacle cells
                if occupancy.dynamic_cells:
                    fallback_res = self.planner.plan(
                        algorithm=self.config.algorithm,
                        start=robot.pos,
                        goal=env.goal,
                        occupancy=occupancy,
                        heading_deg=robot.heading_deg,
                        weights=self.config.weights,
                        predictor=None,
                        experience=self.experience if self.config.algorithm == PlannerAlgorithm.ADAPTIVE else None,
                        compute_alternative=False,
                        treat_dynamic_as_blocked=False,
                    )
                    if fallback_res.success and len(fallback_res.path) >= 2:
                        plan_res = fallback_res
                        self.last_plan_result = plan_res
                        self.nodes_explored_total += plan_res.nodes_explored
                        self.log("INFO", "Narrow corridor temporarily occupied by moving obstacle; yielding/cautious advance.")

            if not plan_res.success or len(plan_res.path) < 2:
                self.planned_path = []
                self.alternative_path = []
                robot.state = RobotState.MISSION_FAILED
                robot.objective = "Goal Unreachable"
                robot.decision_explanation = "All candidate paths blocked; no reachable route to destination."
                self.experience.record_incident(robot.pos, "dead_end", severity=1.5)
                self.log("ERROR", "No valid path to destination. Mission halted honestly.")
                obstacle_mgr.step(env, self.tick, robot.pos)
                return self._build_report(robot, False, replanned, False, False, fault)

            self.planned_path = plan_res.path
            self.alternative_path = plan_res.alternative_path
            robot.decision_explanation = plan_res.explanation

        # 5. EXECUTE NEXT ACTION (with proactive wait if immediate next cell is occupied or predicted t+1 impact)
        next_cell = self.planned_path[1] if len(self.planned_path) >= 2 else robot.pos
        predicted_imminent_hit = (
            self.config.algorithm == PlannerAlgorithm.ADAPTIVE
            and self.predictor.risk_at(next_cell, 1) >= 2.2
        )
        # Also yield if an observed dynamic obstacle is adjacent to next_cell and could step into it this tick
        adjacent_threat = (
            self.config.algorithm == PlannerAlgorithm.ADAPTIVE
            and any(abs(dpos[0] - next_cell[0]) + abs(dpos[1] - next_cell[1]) == 1 for dpos in reading.observed_dynamic)
        )
        should_yield = (
            self.config.algorithm == PlannerAlgorithm.ADAPTIVE
            and (next_cell in dyn_map or predicted_imminent_hit or adjacent_threat)
            and self._consecutive_yields < 2
        )
        if should_yield:
            self._consecutive_yields += 1
            robot.state = RobotState.AVOIDING_OBSTACLE
            robot.objective = "Yielding to Predicted Obstacle"
            robot.decision_explanation = (
                f"Proactive hold at {robot.pos}: dynamic obstacle occupying or predicted at {next_cell} (t+1)."
            )
            step_out = robot.execute_move(robot.pos, env)
        else:
            self._consecutive_yields = 0
            if not conflicts and not replanned:
                robot.state = (
                    RobotState.EXPLORING
                    if occupancy.exploration_ratio() < 0.45 and self.config.partial_observability
                    else RobotState.NAVIGATING
                )
            robot.objective = f"Navigate to {env.goal}"
            step_out = robot.execute_move(next_cell, env)
            if step_out.moved and self.planned_path and self.planned_path[0] != robot.pos:
                self.planned_path = self.planned_path[1:]

        self.last_step_outcome = step_out

        # If robot hit an unmapped wall (e.g., during sensor outage), learn wall immediately
        if step_out.hit_wall:
            occupancy.belief[next_cell[0], next_cell[1]] = int(CellState.WALL)
            occupancy.explored[next_cell[0], next_cell[1]] = True
            self.planned_path = []
            self.collisions_count += 1
            self.experience.record_incident(next_cell, "collision", severity=1.2)
            self.log("WARN", f"Contact with unmapped wall at {next_cell}. Updating belief map.")

        # Advance dynamic obstacles & check collisions / near-collisions
        obstacle_mgr.step(env, self.tick, robot.pos)
        new_dyn_map = obstacle_mgr.occupied_positions()

        collision = False
        near_collision = False
        if robot.pos in new_dyn_map:
            collision = True
            self.collisions_count += 1
            self.experience.record_incident(robot.pos, "collision", severity=1.5)
            self.log("FAULT", f"Collision with {new_dyn_map[robot.pos].obstacle_id} at {robot.pos}!")
        else:
            # Near-collision check (Manhattan distance == 1 to dynamic obstacle)
            for dpos in new_dyn_map:
                if abs(dpos[0] - robot.pos[0]) + abs(dpos[1] - robot.pos[1]) == 1:
                    near_collision = True
                    self.near_collisions_count += 1
                    self.experience.record_incident(robot.pos, "near_collision", severity=0.8)
                    break

        if step_out.entered_hazard:
            self.experience.record_incident(robot.pos, "hazard", severity=0.9)
            self.log("WARN", f"Traversed hazard zone at {robot.pos} (2x energy penalty).")

        if step_out.moved and not collision and not near_collision and not step_out.entered_hazard:
            self.experience.record_safe_traversal(robot.pos)

        if robot.pos == env.goal:
            robot.state = RobotState.MISSION_COMPLETE
            robot.objective = "Destination Reached"
            robot.decision_explanation = f"Reached goal {env.goal} in {self.tick} steps ({self.replans_count} replans)."
            self.log("SUCCESS", robot.decision_explanation)

        return self._build_report(
            robot=robot,
            moved=step_out.moved,
            replanned=replanned,
            collision=collision,
            near_collision=near_collision,
            fault=fault,
        )

    def _build_report(
        self,
        robot: VirtualRobot,
        moved: bool,
        replanned: bool,
        collision: bool,
        near_collision: bool,
        fault: Optional[FaultEvent],
    ) -> TickReport:
        bd = self.last_plan_result.breakdown if self.last_plan_result else CostBreakdown()
        nodes = self.last_plan_result.nodes_explored if self.last_plan_result else 0
        sr = self.last_sensor_reading or SensorReading(valid=True, fault_mode=None)
        pe = self.last_pose_estimate or PoseEstimate(robot.pos, 0.08, True)
        return TickReport(
            tick=self.tick,
            robot_state=robot.state,
            moved=moved,
            replanned=replanned,
            collision=collision,
            near_collision=near_collision,
            active_conflicts=list(self.active_conflicts),
            fault=fault,
            explanation=robot.decision_explanation,
            nodes_explored=nodes,
            cost_breakdown=bd,
            sensor_reading=sr,
            pose_estimate=pe,
        )
