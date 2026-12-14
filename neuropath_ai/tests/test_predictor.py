"""Automated tests for Module B (Predictive Dynamic Obstacle Intelligence)."""
import numpy as np

from neuropath_ai.config import CellState, ObstaclePattern
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacle
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.obstacle_predictor import ObstaclePredictor


def test_predictor_forecasts_trajectory_and_detects_conflict():
    occ = OccupancyGrid(11, 11, partial_observability=False)
    occ.belief.fill(int(CellState.TRAVERSABLE))
    occ.explored.fill(True)

    predictor = ObstaclePredictor(horizon=5)
    obs = DynamicObstacle(obstacle_id="OBS-01", pos=(5, 2), pattern=ObstaclePattern.PATROL, velocity=(0, 1))

    # Feed 2 ticks moving east: (5,2) -> (5,3)
    predictor.update_observations({obs.pos: obs}, occ, current_tick=1)
    obs.pos = (5, 3)
    predictor.update_observations({obs.pos: obs}, occ, current_tick=2)

    preds = predictor.predictions["OBS-01"]
    assert len(preds) == 5
    assert preds[0].pos == (5, 4)
    assert preds[1].pos == (5, 5)

    # Robot planned path crosses (5,5) at step 2 -> should detect conflict!
    robot_path = [(7, 5), (6, 5), (5, 5), (4, 5)]
    conflicts = predictor.detect_path_conflicts(robot_path, safety_margin=1.1)
    assert len(conflicts) > 0
    assert any(c.obstacle_id == "OBS-01" for c in conflicts)

    # Verify accuracy calculation against tick 3 actual observation
    obs.pos = (5, 4)
    predictor.update_observations({obs.pos: obs}, occ, current_tick=3)
    acc = predictor.accuracy_percent()
    assert acc is not None and acc == 100.0
