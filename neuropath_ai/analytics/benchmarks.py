"""
Reproducible Headless Simulation Runner & Scientific Benchmark Suite.
Executes identical seeded environments across BFS, Dijkstra, A*, and
NeuroPath Adaptive, plus multi-trial experience learning benchmarks.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional
import copy

from neuropath_ai.config import ObstaclePattern, PlannerAlgorithm, RobotState, SimulationConfig
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacleManager
from neuropath_ai.environment.maze_generator import EnvironmentMap, MazeGenerator
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.decision_engine import DecisionEngine
from neuropath_ai.intelligence.experience_memory import ExperienceMemory, TrialSummary
from neuropath_ai.robot.localization import LocalizationModule
from neuropath_ai.robot.sensors import SimulatedSensors
from neuropath_ai.robot.virtual_robot import VirtualRobot


@dataclass
class RunResult:
    algorithm: str
    seed: int
    goal_reached: bool
    path_length: int
    travel_time_steps: int
    nodes_explored: int
    replans: int
    collisions: int
    near_collisions: int
    energy_consumed: float
    prediction_accuracy: Optional[float]
    recovery_success_rate: Optional[float]


@dataclass
class AlgorithmAggregate:
    algorithm: str
    trials: int
    goal_completion_rate: float
    avg_path_length: float
    avg_travel_time: float
    avg_nodes_explored: float
    avg_replans: float
    avg_collisions: float
    avg_near_collisions: float
    avg_energy: float
    avg_prediction_accuracy: Optional[float]


@dataclass
class BenchmarkReport:
    seeds: List[int]
    per_run: List[RunResult]
    aggregates: List[AlgorithmAggregate]
    learning_curve: List[TrialSummary]


def run_single_mission(
    config: SimulationConfig,
    env: Optional[EnvironmentMap] = None,
    experience: Optional[ExperienceMemory] = None,
    max_steps: int = 240,
    inject_sensor_fault_at: Optional[int] = None,
) -> RunResult:
    """Run one complete autonomous mission headlessly using deterministic seed."""
    cfg = copy.deepcopy(config)
    if env is None:
        env = MazeGenerator.generate(
            rows=cfg.grid_rows,
            cols=cfg.grid_cols,
            seed=cfg.seed,
            braid_factor=cfg.braid_factor,
            hazard_ratio=cfg.hazard_ratio,
        )

    occupancy = OccupancyGrid(env.rows, env.cols, partial_observability=cfg.partial_observability)
    if not cfg.partial_observability:
        occupancy.reveal_full_map(env.grid)

    obstacle_mgr = DynamicObstacleManager(seed=cfg.seed + 100)
    obstacle_mgr.spawn_obstacles(env, cfg.num_dynamic_obstacles, env.start, seed=cfg.seed + 100)

    robot = VirtualRobot(
        start_pos=env.start,
        initial_battery=cfg.initial_battery,
        step_energy_cost=cfg.step_energy_cost,
        turn_energy_cost=cfg.turn_energy_cost,
        scan_energy_cost=cfg.scan_energy_cost,
    )
    robot.state = RobotState.EXPLORING
    sensors = SimulatedSensors(sensor_range=cfg.sensor_range, num_rays=cfg.sensor_rays, seed=cfg.seed)
    localization = LocalizationModule(start_pos=env.start, seed=cfg.seed)

    mem = experience or ExperienceMemory(env.rows, env.cols)
    mem.resize_if_needed(env.rows, env.cols)
    mem.enabled = cfg.learning_enabled

    engine = DecisionEngine(cfg, experience_memory=mem)
    engine.reset(env.rows, env.cols)

    for step_idx in range(1, max_steps + 1):
        if inject_sensor_fault_at is not None and step_idx == inject_sensor_fault_at:
            sensors.trigger_fault("DROPOUT", permanent=False)

        engine.step(env, occupancy, obstacle_mgr, robot, sensors, localization)
        if robot.state in (RobotState.MISSION_COMPLETE, RobotState.MISSION_FAILED):
            break

    return RunResult(
        algorithm=cfg.algorithm.value,
        seed=cfg.seed,
        goal_reached=(robot.state == RobotState.MISSION_COMPLETE),
        path_length=max(0, len(robot.trail) - 1),
        travel_time_steps=engine.tick,
        nodes_explored=engine.nodes_explored_total,
        replans=engine.replans_count,
        collisions=engine.collisions_count,
        near_collisions=engine.near_collisions_count,
        energy_consumed=round(robot.energy_consumed, 2),
        prediction_accuracy=engine.predictor.accuracy_percent(),
        recovery_success_rate=engine.recovery_manager.success_rate_percent(),
    )


class BenchmarkSuite:
    """Runs repeatable multi-seed benchmarks and learning progression tests."""

    DEFAULT_SEEDS = [42, 101, 202, 303, 404]

    @classmethod
    def run_full_benchmark(
        cls,
        seeds: Optional[List[int]] = None,
        grid_size: int = 21,
        num_obstacles: int = 5,
    ) -> BenchmarkReport:
        seeds = seeds or list(cls.DEFAULT_SEEDS)
        algorithms = [
            PlannerAlgorithm.BFS,
            PlannerAlgorithm.DIJKSTRA,
            PlannerAlgorithm.ASTAR,
            PlannerAlgorithm.ADAPTIVE,
        ]

        per_run: List[RunResult] = []
        aggregates: List[AlgorithmAggregate] = []

        for algo in algorithms:
            algo_runs: List[RunResult] = []
            for s in seeds:
                cfg = SimulationConfig(
                    grid_rows=grid_size,
                    grid_cols=grid_size,
                    seed=s,
                    num_dynamic_obstacles=num_obstacles,
                    hazard_ratio=0.08,
                    partial_observability=True,
                    learning_enabled=(algo == PlannerAlgorithm.ADAPTIVE),
                    algorithm=algo,
                )
                # Fresh memory per seed for fair zero-prior algorithm comparison
                res = run_single_mission(cfg, experience=ExperienceMemory(grid_size, grid_size))
                per_run.append(res)
                algo_runs.append(res)

            n = len(algo_runs)
            pred_vals = [r.prediction_accuracy for r in algo_runs if r.prediction_accuracy is not None]
            aggregates.append(
                AlgorithmAggregate(
                    algorithm=algo.value,
                    trials=n,
                    goal_completion_rate=round(100.0 * sum(1 for r in algo_runs if r.goal_reached) / n, 1),
                    avg_path_length=round(sum(r.path_length for r in algo_runs) / n, 2),
                    avg_travel_time=round(sum(r.travel_time_steps for r in algo_runs) / n, 2),
                    avg_nodes_explored=round(sum(r.nodes_explored for r in algo_runs) / n, 1),
                    avg_replans=round(sum(r.replans for r in algo_runs) / n, 2),
                    avg_collisions=round(sum(r.collisions for r in algo_runs) / n, 2),
                    avg_near_collisions=round(sum(r.near_collisions for r in algo_runs) / n, 2),
                    avg_energy=round(sum(r.energy_consumed for r in algo_runs) / n, 2),
                    avg_prediction_accuracy=(round(sum(pred_vals) / len(pred_vals), 1) if pred_vals else None),
                )
            )

        learning_curve = cls.run_learning_trials(seed=77, trials=5, grid_size=grid_size)
        return BenchmarkReport(
            seeds=seeds,
            per_run=per_run,
            aggregates=aggregates,
            learning_curve=learning_curve,
        )

    @staticmethod
    def run_learning_trials(
        seed: int = 77,
        trials: int = 5,
        grid_size: int = 21,
    ) -> List[TrialSummary]:
        """
        Run repeated trials on the exact same hazardous dynamic environment
        while accumulating ExperienceMemory across trials.
        """
        env = MazeGenerator.generate(
            rows=grid_size,
            cols=grid_size,
            seed=seed,
            braid_factor=0.45,
            hazard_ratio=0.10,
        )
        mem = ExperienceMemory(env.rows, env.cols)
        mem.enabled = True
        summaries: List[TrialSummary] = []

        for t in range(1, trials + 1):
            cfg = SimulationConfig(
                grid_rows=grid_size,
                grid_cols=grid_size,
                seed=seed,
                num_dynamic_obstacles=6,
                partial_observability=True,
                learning_enabled=True,
                algorithm=PlannerAlgorithm.ADAPTIVE,
            )
            res = run_single_mission(cfg, env=env, experience=mem)
            summary = TrialSummary(
                trial_id=t,
                algorithm=cfg.algorithm.value,
                seed=seed,
                learning_enabled=True,
                goal_reached=res.goal_reached,
                path_length=res.path_length,
                travel_time_steps=res.travel_time_steps,
                collisions=res.collisions,
                near_collisions=res.near_collisions,
                energy_consumed=res.energy_consumed,
                replans=res.replans,
            )
            mem.record_trial(summary)
            summaries.append(summary)

        return summaries
