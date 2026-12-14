"""
Simulation Controller & Impossible Maze Challenge Orchestrator.
Unites all intelligence modules, manages mission lifecycle, interactive
environment mutations, fault injection, benchmarks, and scripted demos.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Deque, List, Optional, Tuple
import threading

from neuropath_ai.analytics.benchmarks import BenchmarkReport, BenchmarkSuite
from neuropath_ai.analytics.metrics import MetricsTracker, MissionMetrics
from neuropath_ai.analytics.visualization import render_benchmark_charts_png
from neuropath_ai.config import (
    CellState,
    ObstaclePattern,
    PlannerAlgorithm,
    RobotState,
    SimulationConfig,
)
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacleManager
from neuropath_ai.environment.maze_generator import EnvironmentMap, MazeGenerator, is_solvable
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.decision_engine import DecisionEngine, TickReport
from neuropath_ai.intelligence.experience_memory import ExperienceMemory, TrialSummary
from neuropath_ai.robot.localization import LocalizationModule
from neuropath_ai.robot.sensors import SimulatedSensors
from neuropath_ai.robot.virtual_robot import VirtualRobot

Coord = Tuple[int, int]


@dataclass
class LogEntry:
    tick: int
    level: str
    message: str


class SimulationController:
    """Central coordinator for interactive and automated simulation runs."""

    def __init__(self, config: Optional[SimulationConfig] = None) -> None:
        self.config = config or SimulationConfig()
        self.assets_dir = Path(__file__).resolve().parent / "assets"
        self.assets_dir.mkdir(parents=True, exist_ok=True)

        self.logs: Deque[LogEntry] = deque(maxlen=150)
        self.experience = ExperienceMemory(
            self.config.grid_rows,
            self.config.grid_cols,
            storage_path=self.assets_dir / "experience_memory.json",
        )
        self.experience.enabled = self.config.learning_enabled
        self.metrics_tracker = MetricsTracker()

        self.env: EnvironmentMap = MazeGenerator.generate(
            rows=self.config.grid_rows,
            cols=self.config.grid_cols,
            seed=self.config.seed,
            braid_factor=self.config.braid_factor,
            hazard_ratio=self.config.hazard_ratio,
        )
        self.occupancy = OccupancyGrid(
            self.env.rows,
            self.env.cols,
            partial_observability=self.config.partial_observability,
        )
        self.obstacle_mgr = DynamicObstacleManager(seed=self.config.seed + 100)
        self.robot = VirtualRobot(
            start_pos=self.env.start,
            initial_battery=self.config.initial_battery,
            step_energy_cost=self.config.step_energy_cost,
            turn_energy_cost=self.config.turn_energy_cost,
            scan_energy_cost=self.config.scan_energy_cost,
        )
        self.sensors = SimulatedSensors(
            sensor_range=self.config.sensor_range,
            num_rays=self.config.sensor_rays,
            seed=self.config.seed,
        )
        self.localization = LocalizationModule(start_pos=self.env.start, seed=self.config.seed)
        self.engine = DecisionEngine(
            config=self.config,
            experience_memory=self.experience,
            event_logger=self._add_log,
        )

        # Runtime flags
        self.running: bool = False
        self.paused: bool = False
        self.show_predictions: bool = True
        self.show_learning_heatmap: bool = True
        self.impossible_challenge_active: bool = False
        self.challenge_stage_label: str = ""
        self._challenge_events_fired: set[str] = set()
        self._mission_recorded: bool = False
        self.last_report: Optional[TickReport] = None
        self.show_final_report_banner: bool = False

        # Benchmark state
        self.benchmark_report: Optional[BenchmarkReport] = None
        self.benchmark_chart_png: Optional[bytes] = None
        self.benchmark_running: bool = False

        self.reset_mission(keep_env=True)

    def _add_log(self, level: str, message: str) -> None:
        tick = getattr(self, "engine", None).tick if hasattr(self, "engine") else 0
        self.logs.append(LogEntry(tick=tick, level=level, message=message))

    def generate_new_environment(self, increment_seed: bool = True) -> None:
        """Create a fresh random solvable maze and reset mission state."""
        if increment_seed:
            self.config.seed += 1
        self.impossible_challenge_active = False
        self.challenge_stage_label = ""
        self.env = MazeGenerator.generate(
            rows=self.config.grid_rows,
            cols=self.config.grid_cols,
            seed=self.config.seed,
            braid_factor=self.config.braid_factor,
            hazard_ratio=self.config.hazard_ratio,
        )
        self.experience.resize_if_needed(self.env.rows, self.env.cols)
        self.reset_mission(keep_env=True)
        self._add_log("INFO", f"Generated solvable {self.env.rows}x{self.env.cols} maze (seed={self.config.seed}).")

    def reset_mission(self, keep_env: bool = True) -> None:
        """Reset robot, sensors, occupancy belief, and obstacles for a new attempt."""
        if not keep_env:
            self.generate_new_environment(increment_seed=False)
            return

        self.running = False
        self.paused = False
        self.show_final_report_banner = False
        self._mission_recorded = False
        self._challenge_events_fired.clear()

        self.occupancy = OccupancyGrid(
            self.env.rows,
            self.env.cols,
            partial_observability=self.config.partial_observability,
        )
        if not self.config.partial_observability:
            self.occupancy.reveal_full_map(self.env.grid)

        self.obstacle_mgr.spawn_obstacles(
            self.env,
            count=self.config.num_dynamic_obstacles if not self.impossible_challenge_active else 0,
            robot_pos=self.env.start,
            seed=self.config.seed + 100,
        )
        self.robot.reset(self.env.start)
        self.sensors.reset()
        self.localization.reset(self.env.start)
        self.engine.reset(self.env.rows, self.env.cols)

        # Initial sensor sweep so robot sees start neighborhood immediately
        dyn_map = self.obstacle_mgr.occupied_positions()
        init_scan = self.sensors.scan(
            self.robot.pos,
            self.robot.heading_deg,
            self.env,
            dyn_map,
            self.config.partial_observability,
        )
        self.occupancy.update_from_observations(init_scan.observed_static, init_scan.observed_dynamic.keys())
        self.occupancy.mark_visited(self.robot.pos)
        self.engine.last_sensor_reading = init_scan
        self.engine.last_pose_estimate = self.localization.update(self.robot.pos, self.env, False)

        # Compute initial route preview
        plan = self.engine.planner.plan(
            algorithm=self.config.algorithm,
            start=self.robot.pos,
            goal=self.env.goal,
            occupancy=self.occupancy,
            heading_deg=self.robot.heading_deg,
            weights=self.config.weights,
            predictor=self.engine.predictor,
            experience=self.experience,
        )
        self.engine.planned_path = plan.path
        self.engine.alternative_path = plan.alternative_path
        self.engine.last_plan_result = plan
        self.robot.decision_explanation = plan.explanation

    def start_mission(self) -> None:
        if self.robot.state in (RobotState.MISSION_COMPLETE, RobotState.MISSION_FAILED):
            self.reset_mission(keep_env=True)
        self.running = True
        self.paused = False
        self.robot.state = RobotState.EXPLORING
        self.robot.objective = f"Autonomous Run -> {self.env.goal}"
        self._add_log("INFO", f"Mission started with {self.config.algorithm.value} (seed={self.config.seed}).")

    def toggle_pause(self) -> None:
        if not self.running:
            return
        self.paused = not self.paused
        self._add_log("INFO", "Simulation paused." if self.paused else "Simulation resumed.")

    def start_impossible_challenge(self) -> None:
        """
        Launch the 11-step deterministic 'IMPOSSIBLE MAZE CHALLENGE' demonstration.
        """
        self.config.grid_rows = 21
        self.config.grid_cols = 21
        self.config.partial_observability = True
        self.config.algorithm = PlannerAlgorithm.ADAPTIVE
        self.show_predictions = True

        self.impossible_challenge_active = True
        self.challenge_stage_label = "Stage 1-2: Exploring Unknown Arena"
        self.env = MazeGenerator.generate_impossible_challenge(seed=2026)
        self.experience.resize_if_needed(self.env.rows, self.env.cols)
        self.reset_mission(keep_env=True)

        # Seed initial patrol obstacle visible from early exploration + distant southern patrol
        self.obstacle_mgr.add_obstacle(
            self.env,
            pos=(3, 5),
            pattern=ObstaclePattern.PATROL,
            waypoints=[(3, 5), (3, 6), (3, 7), (3, 8), (3, 7), (3, 6)],
            tick=0,
        )
        self.obstacle_mgr.add_obstacle(
            self.env,
            pos=(11, 15),
            pattern=ObstaclePattern.PATROL,
            waypoints=[(9, 15), (10, 15), (11, 15), (12, 15)],
            tick=0,
        )
        self.running = True
        self.paused = False
        self.robot.state = RobotState.EXPLORING
        self._add_log("SUCCESS", "IMPOSSIBLE MAZE CHALLENGE started: autonomous exploration active.")

    def _run_challenge_scripted_events(self) -> None:
        """Inject reproducible challenge events at exact milestone ticks."""
        if not self.impossible_challenge_active:
            return
        t = self.engine.tick

        # Step 3-4: Introduce moving interceptor obstacle ahead along row 3
        if t == 2 and "spawn_interceptor" not in self._challenge_events_fired:
            self._challenge_events_fired.add("spawn_interceptor")
            self.challenge_stage_label = "Stage 3-4: Moving Obstacle & Trajectory Prediction"
            self.obstacle_mgr.add_obstacle(
                self.env,
                pos=(3, 4),
                pattern=ObstaclePattern.INTERCEPTOR,
                waypoints=[(3, 4), (3, 5), (3, 6), (3, 7), (3, 6), (3, 5)],
                tick=t,
            )
            self._add_log("PREDICT", "Challenge: Dynamic interceptor entered primary corridor; predicting trajectory.")

        # Step 5-7: Make original eastern shortcut corridor unsafe (hazard + wall barrier ahead)
        if t == 7 and "corridor_unsafe" not in self._challenge_events_fired:
            self._challenge_events_fired.add("corridor_unsafe")
            self.challenge_stage_label = "Stage 5-7: Corridor Unsafe -> Autonomous Rerouting"
            for r_blk in (4, 5, 6):
                if self.robot.pos != (r_blk, 15) and self.env.in_bounds((r_blk, 15)):
                    self.env.grid[r_blk, 15] = int(CellState.HAZARD)
                    self.env.hazard_cells.add((r_blk, 15))
            # Block the upper shortcut gate once robot approaches or in belief
            if self.robot.pos != (3, 11):
                self.env.grid[3, 11] = int(CellState.WALL)
            self.occupancy.belief[3, 11] = int(CellState.WALL)
            self.occupancy.explored[3, 11] = True
            self._add_log("WARN", "Challenge: Primary shortcut compromised! Robot recalculating safer bypass.")

        # Step 8-9: Trigger simulated sensor dropout fault
        if t == 14 and "sensor_fault" not in self._challenge_events_fired:
            self._challenge_events_fired.add("sensor_fault")
            self.challenge_stage_label = "Stage 8-9: Sensor Fault Detection & Recovery"
            self.sensors.trigger_fault("DROPOUT", permanent=False)
            self._add_log("FAULT", "Challenge: Simulated LiDAR dropout injected!")

        if t >= 17 and self.sensors.healthy and self.robot.state not in (
            RobotState.MISSION_COMPLETE,
            RobotState.MISSION_FAILED,
        ):
            self.challenge_stage_label = "Stage 10: Autonomous Mission Completion"

    def step_simulation(self) -> Optional[TickReport]:
        """Advance the simulation by one logical tick."""
        if not self.running or self.paused:
            return None
        if self.robot.state in (RobotState.MISSION_COMPLETE, RobotState.MISSION_FAILED):
            self.running = False
            return None

        self._run_challenge_scripted_events()

        report = self.engine.step(
            env=self.env,
            occupancy=self.occupancy,
            obstacle_mgr=self.obstacle_mgr,
            robot=self.robot,
            sensors=self.sensors,
            localization=self.localization,
        )
        self.last_report = report

        if self.robot.state in (RobotState.MISSION_COMPLETE, RobotState.MISSION_FAILED):
            self.running = False
            if not self._mission_recorded:
                self._mission_recorded = True
                self.metrics_tracker.record_mission_end(self.robot, self.engine)
                self.experience.record_trial(
                    TrialSummary(
                        trial_id=len(self.experience.trial_history) + 1,
                        algorithm=self.config.algorithm.value,
                        seed=self.config.seed,
                        learning_enabled=self.config.learning_enabled,
                        goal_reached=(self.robot.state == RobotState.MISSION_COMPLETE),
                        path_length=max(0, len(self.robot.trail) - 1),
                        travel_time_steps=self.engine.tick,
                        collisions=self.engine.collisions_count,
                        near_collisions=self.engine.near_collisions_count,
                        energy_consumed=round(self.robot.energy_consumed, 2),
                        replans=self.engine.replans_count,
                    )
                )
            if self.impossible_challenge_active:
                self.challenge_stage_label = "Stage 11: Final Performance Report Ready"
                self.show_final_report_banner = True

        return report

    # ---- Interactive Mutation Controls ----

    def add_static_obstacle(self, pos: Optional[Coord] = None) -> bool:
        """Place a static wall at `pos` or along the current planned path if `pos` is None."""
        if pos is None:
            # Prefer placing ahead on planned path to demonstrate live replanning
            candidates = [p for p in self.engine.planned_path[2:-1] if p != self.robot.pos and p != self.env.goal]
            if not candidates:
                candidates = [
                    (r, c)
                    for r in range(1, self.env.rows - 1)
                    for c in range(1, self.env.cols - 1)
                    if self.env.is_traversable((r, c)) and (r, c) not in (self.robot.pos, self.env.goal)
                ]
            if not candidates:
                return False
            pos = candidates[0]

        if not self.env.in_bounds(pos) or pos in (self.robot.pos, self.env.start, self.env.goal):
            return False
        if self.env.grid[pos[0], pos[1]] == CellState.WALL:
            return False

        self.env.grid[pos[0], pos[1]] = int(CellState.WALL)
        self.env.hazard_cells.discard(pos)
        if not self.config.partial_observability:
            self.occupancy.belief[pos[0], pos[1]] = int(CellState.WALL)
        self._add_log("WARN", f"Added static obstacle at {pos}. Solvable={is_solvable(self.env.grid, self.robot.pos, self.env.goal)}.")
        return True

    def add_moving_obstacle(self, pos: Optional[Coord] = None) -> bool:
        """Spawn a moving obstacle at `pos` or near the middle of the arena."""
        obs = self.obstacle_mgr.add_obstacle(
            self.env,
            pos=pos,
            pattern=ObstaclePattern.PATROL,
            robot_pos=self.robot.pos,
            tick=self.engine.tick,
        )
        if obs is None:
            return False
        self._add_log("INFO", f"Spawned moving obstacle {obs.obstacle_id} ({obs.pattern.value}) at {obs.pos}.")
        return True

    def set_destination(self, pos: Coord) -> bool:
        """Move destination to a valid traversable cell and invalidate active route."""
        if not self.env.in_bounds(pos) or not self.env.is_traversable(pos) or pos == self.robot.pos:
            return False
        self.env.goal = pos
        self.engine.planned_path = []
        plan = self.engine.planner.plan(
            algorithm=self.config.algorithm,
            start=self.robot.pos,
            goal=self.env.goal,
            occupancy=self.occupancy,
            heading_deg=self.robot.heading_deg,
            weights=self.config.weights,
            predictor=self.engine.predictor,
            experience=self.experience,
        )
        self.engine.planned_path = plan.path
        self.engine.alternative_path = plan.alternative_path
        self.robot.objective = f"Navigate to {pos}"
        self._add_log("INFO", f"Destination updated to {pos}.")
        return True

    def trigger_sensor_failure(self, mode: str = "DROPOUT") -> None:
        self.sensors.trigger_fault(mode=mode, permanent=False)
        self._add_log("FAULT", f"Injected simulated sensor failure ({mode}).")

    def trigger_navigation_failure(self) -> None:
        """Alternate/inject localization uncertainty + drive stall for comprehensive demo."""
        if not self.localization.degraded:
            self.localization.inject_drift()
            self._add_log("FAULT", "Injected localization drift / navigation uncertainty spike.")
        else:
            self.robot.trigger_movement_fault(permanent=False)
            self._add_log("FAULT", "Injected drive actuator stall (movement failure).")

    def toggle_learning(self) -> bool:
        self.config.learning_enabled = not self.config.learning_enabled
        self.experience.enabled = self.config.learning_enabled
        self._add_log("INFO", f"Experience learning {'ENABLED' if self.config.learning_enabled else 'DISABLED'}.")
        return self.config.learning_enabled

    def reset_learning_memory(self) -> None:
        self.experience.reset()
        self._add_log("WARN", "Experience learning memory wiped.")

    def toggle_partial_observability(self) -> bool:
        self.config.partial_observability = not self.config.partial_observability
        if not self.config.partial_observability:
            self.occupancy.reveal_full_map(self.env.grid)
        self._add_log(
            "INFO",
            f"Partial observability {'ENABLED (Fog-of-War)' if self.config.partial_observability else 'DISABLED (Full Map)'}.",
        )
        return self.config.partial_observability

    def cycle_algorithm(self) -> PlannerAlgorithm:
        order = [
            PlannerAlgorithm.ADAPTIVE,
            PlannerAlgorithm.ASTAR,
            PlannerAlgorithm.DIJKSTRA,
            PlannerAlgorithm.BFS,
        ]
        idx = (order.index(self.config.algorithm) + 1) % len(order)
        self.config.algorithm = order[idx]
        self.engine.planned_path = []
        self._add_log("INFO", f"Switched planner to {self.config.algorithm.value}.")
        return self.config.algorithm

    def get_metrics(self) -> MissionMetrics:
        return self.metrics_tracker.snapshot(
            robot=self.robot,
            engine=self.engine,
            exploration_ratio=self.occupancy.exploration_ratio(),
        )

    def run_benchmark_async(self) -> None:
        """Run the multi-seed algorithm & learning benchmark in a background thread."""
        if self.benchmark_running:
            return
        self.benchmark_running = True
        self._add_log("INFO", "Running multi-seed scientific benchmark (BFS, Dijkstra, A*, NeuroPath Adaptive)...")

        def _worker() -> None:
            try:
                report = BenchmarkSuite.run_full_benchmark(
                    seeds=[42, 101, 202, 303, 404],
                    grid_size=21,
                    num_obstacles=5,
                )
                png_bytes = render_benchmark_charts_png(
                    report,
                    output_path=self.assets_dir / "benchmark_report.png",
                )
                self.benchmark_report = report
                self.benchmark_chart_png = png_bytes
                self._add_log("SUCCESS", "Benchmark complete! View Charts tab or assets/benchmark_report.png.")
            except Exception as exc:
                self._add_log("ERROR", f"Benchmark failed: {exc}")
            finally:
                self.benchmark_running = False

        threading.Thread(target=_worker, daemon=True).start()
