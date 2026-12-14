"""Automated tests for Module D (Autonomous Failure Detection and Honest Recovery)."""
import numpy as np

from neuropath_ai.config import CellState, FaultType, RobotState, SimulationConfig
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacleManager
from neuropath_ai.environment.maze_generator import EnvironmentMap, MazeGenerator
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.decision_engine import DecisionEngine
from neuropath_ai.robot.localization import LocalizationModule
from neuropath_ai.robot.sensors import SimulatedSensors
from neuropath_ai.robot.virtual_robot import VirtualRobot


def _setup_sim():
    cfg = SimulationConfig(grid_rows=15, grid_cols=15, seed=11, num_dynamic_obstacles=0)
    env = MazeGenerator.generate(rows=15, cols=15, seed=11, hazard_ratio=0.0)
    occ = OccupancyGrid(15, 15, partial_observability=True)
    obs_mgr = DynamicObstacleManager(seed=11)
    robot = VirtualRobot(start_pos=env.start)
    sensors = SimulatedSensors(sensor_range=5, seed=11)
    loc = LocalizationModule(start_pos=env.start, seed=11)
    engine = DecisionEngine(cfg)
    engine.reset(15, 15)
    return cfg, env, occ, obs_mgr, robot, sensors, loc, engine


def test_transient_sensor_fault_recovers():
    _, env, occ, obs_mgr, robot, sensors, loc, engine = _setup_sim()
    engine.step(env, occ, obs_mgr, robot, sensors, loc)

    sensors.trigger_fault("DROPOUT", permanent=False)
    r1 = engine.step(env, occ, obs_mgr, robot, sensors, loc)
    assert r1.fault is not None and r1.fault.fault_type == FaultType.SENSOR_FAILURE
    assert robot.state == RobotState.RECOVERING

    # Step through diagnostic + repair
    for _ in range(3):
        engine.step(env, occ, obs_mgr, robot, sensors, loc)
    assert sensors.healthy
    assert engine.recovery_manager.successes >= 1
    assert robot.state != RobotState.MISSION_FAILED


def test_permanent_sensor_fault_honestly_fails():
    _, env, occ, obs_mgr, robot, sensors, loc, engine = _setup_sim()
    sensors.trigger_fault("DROPOUT", permanent=True)

    for _ in range(10):
        engine.step(env, occ, obs_mgr, robot, sensors, loc)
        if robot.state == RobotState.MISSION_FAILED:
            break

    assert robot.state == RobotState.MISSION_FAILED
    assert not sensors.healthy
    assert engine.recovery_manager.failures >= 1


def test_localization_and_movement_recovery():
    _, env, occ, obs_mgr, robot, sensors, loc, engine = _setup_sim()
    engine.step(env, occ, obs_mgr, robot, sensors, loc)

    # Localization uncertainty
    loc.inject_drift()
    for _ in range(4):
        engine.step(env, occ, obs_mgr, robot, sensors, loc)
    assert not loc.degraded

    # Transient movement stall
    robot.trigger_movement_fault(permanent=False)
    for _ in range(5):
        engine.step(env, occ, obs_mgr, robot, sensors, loc)
    assert not robot.movement_fault_active
    assert robot.state != RobotState.MISSION_FAILED


def test_unsolvable_blocked_path_fails_honestly():
    grid = np.full((7, 7), int(CellState.WALL), dtype=np.int32)
    grid[1, 1] = int(CellState.TRAVERSABLE)
    grid[1, 2] = int(CellState.TRAVERSABLE)
    grid[5, 5] = int(CellState.TRAVERSABLE)
    env = EnvironmentMap(grid=grid, start=(1, 1), goal=(5, 5), seed=1, hazard_cells=set())
    occ = OccupancyGrid(7, 7, partial_observability=False)
    occ.reveal_full_map(grid)
    obs_mgr = DynamicObstacleManager(seed=1)
    robot = VirtualRobot(start_pos=(1, 1))
    sensors = SimulatedSensors(sensor_range=5, seed=1)
    loc = LocalizationModule(start_pos=(1, 1), seed=1)
    engine = DecisionEngine(SimulationConfig(grid_rows=7, grid_cols=7))
    engine.reset(7, 7)

    engine.step(env, occ, obs_mgr, robot, sensors, loc)
    assert robot.state == RobotState.MISSION_FAILED
