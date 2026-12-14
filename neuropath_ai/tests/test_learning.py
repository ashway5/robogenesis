"""Automated tests for Module E (Experience-Based Learning Memory)."""
import numpy as np

from neuropath_ai.config import CellState, CostWeights, PlannerAlgorithm
from neuropath_ai.environment.maze_generator import EnvironmentMap
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.experience_memory import ExperienceMemory
from neuropath_ai.intelligence.path_planner import PathPlanner


def test_experience_memory_changes_route_preference_and_resets():
    # Open 7x7 arena with top corridor (row 1) and bottom corridor (row 5)
    grid = np.full((7, 7), int(CellState.TRAVERSABLE), dtype=np.int32)
    grid[0, :] = int(CellState.WALL)
    grid[-1, :] = int(CellState.WALL)
    grid[:, 0] = int(CellState.WALL)
    grid[:, -1] = int(CellState.WALL)
    grid[3, 2:5] = int(CellState.WALL)

    occ = OccupancyGrid(7, 7, partial_observability=False)
    occ.reveal_full_map(grid)

    mem = ExperienceMemory(7, 7)
    planner = PathPlanner()
    weights = CostWeights(distance=1.0, collision_risk=2.0, turns=0.2, energy=0.5, unknown_uncertainty=0.2, experience=3.0)

    # Before learning: prefers top corridor (1, 1) -> (1, 5)
    res_before = planner.plan(PlannerAlgorithm.ADAPTIVE, (1, 1), (1, 5), occ, weights=weights, experience=mem)
    assert (1, 3) in res_before.path

    # Record repeated collisions on top corridor (1, 3)
    for _ in range(3):
        mem.record_incident((1, 3), "collision", severity=1.5)
    assert mem.get_cell_penalty((1, 3)) > 4.0

    # After learning: reroutes around learned danger hotspot
    res_after = planner.plan(PlannerAlgorithm.ADAPTIVE, (1, 1), (1, 5), occ, weights=weights, experience=mem)
    assert (1, 3) not in res_after.path

    # Disabling learning suppresses penalty
    mem.enabled = False
    assert mem.get_cell_penalty((1, 3)) == 0.0

    # Resetting wipes learned penalties
    mem.enabled = True
    mem.reset()
    assert mem.get_cell_penalty((1, 3)) == 0.0
