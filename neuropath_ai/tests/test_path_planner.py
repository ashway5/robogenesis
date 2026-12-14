"""Automated tests for Module C (BFS, Dijkstra, A*, and Multi-Objective Adaptive Planner)."""
import numpy as np

from neuropath_ai.config import CellState, CostWeights, PlannerAlgorithm
from neuropath_ai.environment.maze_generator import EnvironmentMap, MazeGenerator
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.path_planner import PathPlanner


def _make_two_corridor_env() -> tuple[EnvironmentMap, OccupancyGrid]:
    """
    Create an open 7x7 box with a hazard along row 1 (shortest) and safe row 3.
    """
    grid = np.full((7, 7), int(CellState.TRAVERSABLE), dtype=np.int32)
    grid[0, :] = int(CellState.WALL)
    grid[-1, :] = int(CellState.WALL)
    grid[:, 0] = int(CellState.WALL)
    grid[:, -1] = int(CellState.WALL)
    # Wall divider with upper hazardous gap (row 1) and lower safe gap (row 5)
    for r in range(1, 6):
        grid[r, 3] = int(CellState.WALL)
    grid[1, 3] = int(CellState.HAZARD)
    grid[1, 2] = int(CellState.HAZARD)
    grid[5, 3] = int(CellState.TRAVERSABLE)

    env = EnvironmentMap(grid=grid, start=(1, 1), goal=(1, 5), seed=1, hazard_cells={(1, 3), (1, 2)})
    occ = OccupancyGrid(7, 7, partial_observability=False)
    occ.reveal_full_map(grid)
    return env, occ


def test_all_planners_find_valid_paths():
    env = MazeGenerator.generate(rows=21, cols=21, seed=42)
    occ = OccupancyGrid(env.rows, env.cols, partial_observability=False)
    occ.reveal_full_map(env.grid)
    planner = PathPlanner()

    results = {}
    for algo in (PlannerAlgorithm.BFS, PlannerAlgorithm.DIJKSTRA, PlannerAlgorithm.ASTAR, PlannerAlgorithm.ADAPTIVE):
        res = planner.plan(algo, env.start, env.goal, occ)
        assert res.success, f"{algo} failed on solvable map"
        assert res.path[0] == env.start and res.path[-1] == env.goal
        for i in range(len(res.path) - 1):
            r1, c1 = res.path[i]
            r2, c2 = res.path[i + 1]
            assert abs(r1 - r2) + abs(c1 - c2) == 1
            assert env.is_traversable((r2, c2))
        results[algo] = res

    # BFS guarantees minimum hop count
    bfs_len = len(results[PlannerAlgorithm.BFS].path)
    assert bfs_len <= len(results[PlannerAlgorithm.DIJKSTRA].path)


def test_adaptive_planner_avoids_hazard_when_risk_weight_high():
    env, occ = _make_two_corridor_env()
    planner = PathPlanner()

    # Pure distance preference -> takes upper hazard gap (row 1)
    fast_weights = CostWeights(distance=2.0, collision_risk=0.0, turns=0.0, energy=0.0, unknown_uncertainty=0.0, experience=0.0)
    res_fast = planner.plan(PlannerAlgorithm.ADAPTIVE, env.start, env.goal, occ, weights=fast_weights)
    assert res_fast.success
    assert (1, 3) in res_fast.path

    # High collision risk weight -> detours safely via row 5
    safe_weights = CostWeights(distance=1.0, collision_risk=6.0, turns=0.2, energy=0.8, unknown_uncertainty=0.5, experience=1.0)
    res_safe = planner.plan(PlannerAlgorithm.ADAPTIVE, env.start, env.goal, occ, weights=safe_weights)
    assert res_safe.success
    assert (1, 3) not in res_safe.path
    assert (5, 3) in res_safe.path


def test_planner_honestly_reports_unsolvable_map():
    env, occ = _make_two_corridor_env()
    occ.belief[1, 3] = int(CellState.WALL)
    occ.belief[5, 3] = int(CellState.WALL)
    planner = PathPlanner()
    res = planner.plan(PlannerAlgorithm.ADAPTIVE, env.start, env.goal, occ)
    assert not res.success
    assert res.path == []
