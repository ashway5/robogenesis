"""Automated tests for Module A (Maze Generation, Occupancy Grid, Sensors, Dynamic Obstacles)."""
import numpy as np

from neuropath_ai.config import CellState, ObstaclePattern
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacleManager
from neuropath_ai.environment.maze_generator import MazeGenerator, is_solvable
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.robot.sensors import SimulatedSensors


def test_maze_reproducibility_and_solvability():
    m1 = MazeGenerator.generate(rows=21, cols=21, seed=123, braid_factor=0.35, hazard_ratio=0.06)
    m2 = MazeGenerator.generate(rows=21, cols=21, seed=123, braid_factor=0.35, hazard_ratio=0.06)
    assert np.array_equal(m1.grid, m2.grid)
    assert m1.start == (1, 1)
    assert m1.goal == (19, 19)
    assert is_solvable(m1.grid, m1.start, m1.goal, avoid_hazards=False)
    assert is_solvable(m1.grid, m1.start, m1.goal, avoid_hazards=True)


def test_occupancy_grid_and_partial_observability():
    env = MazeGenerator.generate(rows=15, cols=15, seed=7)
    occ = OccupancyGrid(env.rows, env.cols, partial_observability=True)
    assert occ.exploration_ratio() == 0.0
    assert occ.get_state((7, 7)) == CellState.UNKNOWN

    sensors = SimulatedSensors(sensor_range=4, num_rays=32, seed=7)
    reading = sensors.scan(env.start, 0.0, env, {}, partial_observability=True)
    assert reading.valid
    occ.update_from_observations(reading.observed_static, reading.observed_dynamic.keys())
    assert 0.0 < occ.exploration_ratio() < 1.0
    assert occ.explored[env.start]
    assert not occ.explored[env.goal]


def test_dynamic_obstacles_stay_in_traversable_cells():
    env = MazeGenerator.generate(rows=21, cols=21, seed=55)
    mgr = DynamicObstacleManager(seed=55)
    mgr.spawn_obstacles(env, count=6, robot_pos=env.start, seed=55)
    assert len(mgr.obstacles) == 6
    for tick in range(1, 25):
        mgr.step(env, tick, env.start)
        for obs in mgr.obstacles:
            assert env.is_traversable(obs.pos), f"{obs.obstacle_id} entered wall at {obs.pos}"
