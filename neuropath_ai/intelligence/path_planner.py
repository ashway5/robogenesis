"""
Multi-Objective Adaptive Path Planning (Module C).
Implements BFS, Dijkstra, A*, and the proposed NeuroPath Multi-Objective
Adaptive A* optimizing distance, predicted collision risk, turn count,
energy consumption, terrain uncertainty, and learned experience penalties.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import heapq
import time
from typing import Dict, List, Optional, Set, Tuple

from neuropath_ai.config import CellState, CostWeights, PlannerAlgorithm
from neuropath_ai.environment.occupancy_grid import OccupancyGrid
from neuropath_ai.intelligence.experience_memory import ExperienceMemory
from neuropath_ai.intelligence.obstacle_predictor import ObstaclePredictor

Coord = Tuple[int, int]
# Cardinal direction indices: 0=East, 1=North, 2=West, 3=South
DIRS: Tuple[Tuple[int, int], ...] = ((0, 1), (-1, 0), (0, -1), (1, 0))


def heading_deg_to_dir_idx(heading_deg: float) -> int:
    """Map continuous heading angle to nearest cardinal direction index."""
    norm = heading_deg % 360.0
    if 45.0 <= norm < 135.0:
        return 1
    if 135.0 <= norm < 225.0:
        return 2
    if 225.0 <= norm < 315.0:
        return 3
    return 0


@dataclass
class CostBreakdown:
    """Transparent multi-objective cost breakdown for explainable AI."""
    distance_cost: float = 0.0
    risk_cost: float = 0.0
    turn_cost: float = 0.0
    energy_cost: float = 0.0
    uncertainty_cost: float = 0.0
    experience_cost: float = 0.0
    total_cost: float = 0.0
    turns_count: int = 0


@dataclass
class PathPlanResult:
    """Output of a path planning call."""
    algorithm: PlannerAlgorithm
    path: List[Coord]
    alternative_path: List[Coord]
    success: bool
    nodes_explored: int
    computation_time_ms: float
    breakdown: CostBreakdown = field(default_factory=CostBreakdown)
    explanation: str = ""


class PathPlanner:
    """Unified interface for BFS, Dijkstra, A*, and NeuroPath Adaptive Planning."""

    @staticmethod
    def manhattan(a: Coord, b: Coord) -> int:
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def plan(
        self,
        algorithm: PlannerAlgorithm,
        start: Coord,
        goal: Coord,
        occupancy: OccupancyGrid,
        heading_deg: float = 0.0,
        weights: Optional[CostWeights] = None,
        predictor: Optional[ObstaclePredictor] = None,
        experience: Optional[ExperienceMemory] = None,
        compute_alternative: bool = True,
        treat_dynamic_as_blocked: bool = True,
    ) -> PathPlanResult:
        """Plan a route from `start` to `goal` using the requested algorithm."""
        weights = weights or CostWeights()
        t0 = time.perf_counter()

        if start == goal:
            return PathPlanResult(
                algorithm=algorithm,
                path=[start],
                alternative_path=[],
                success=True,
                nodes_explored=1,
                computation_time_ms=0.0,
                explanation="Already at destination.",
            )

        if algorithm == PlannerAlgorithm.BFS:
            path, explored = self._bfs(start, goal, occupancy, treat_dynamic_as_blocked)
        elif algorithm == PlannerAlgorithm.DIJKSTRA:
            path, explored = self._dijkstra(start, goal, occupancy, treat_dynamic_as_blocked=treat_dynamic_as_blocked)
        elif algorithm == PlannerAlgorithm.ASTAR:
            path, explored = self._astar(start, goal, occupancy, treat_dynamic_as_blocked)
        else:
            path, explored = self._adaptive_astar(
                start=start,
                goal=goal,
                occupancy=occupancy,
                start_dir=heading_deg_to_dir_idx(heading_deg),
                weights=weights,
                predictor=predictor,
                experience=experience,
                treat_dynamic_as_blocked=treat_dynamic_as_blocked,
            )

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if not path:
            return PathPlanResult(
                algorithm=algorithm,
                path=[],
                alternative_path=[],
                success=False,
                nodes_explored=explored,
                computation_time_ms=round(elapsed_ms, 3),
                explanation="No traversable path found in current belief map.",
            )

        breakdown = self.evaluate_path_cost(
            path=path,
            occupancy=occupancy,
            start_dir=heading_deg_to_dir_idx(heading_deg),
            weights=weights,
            predictor=predictor,
            experience=experience,
        )

        alt_path: List[Coord] = []
        if compute_alternative:
            alt_path = self._find_alternative_route(start, goal, occupancy, primary=path)

        explanation = self._build_explanation(algorithm, path, alt_path, breakdown, weights)

        return PathPlanResult(
            algorithm=algorithm,
            path=path,
            alternative_path=alt_path,
            success=True,
            nodes_explored=explored,
            computation_time_ms=round(elapsed_ms, 3),
            breakdown=breakdown,
            explanation=explanation,
        )

    def _bfs(
        self,
        start: Coord,
        goal: Coord,
        occupancy: OccupancyGrid,
        treat_dynamic_as_blocked: bool = True,
    ) -> Tuple[List[Coord], int]:
        queue = deque([start])
        came_from: Dict[Coord, Optional[Coord]] = {start: None}
        explored = 0

        while queue:
            cur = queue.popleft()
            explored += 1
            if cur == goal:
                return self._reconstruct(came_from, goal), explored
            for dr, dc in DIRS:
                nxt = (cur[0] + dr, cur[1] + dc)
                if nxt not in came_from and occupancy.is_passable_belief(nxt, treat_dynamic_as_blocked):
                    came_from[nxt] = cur
                    queue.append(nxt)
        return [], explored

    def _dijkstra(
        self,
        start: Coord,
        goal: Coord,
        occupancy: OccupancyGrid,
        penalized_cells: Optional[Set[Coord]] = None,
        treat_dynamic_as_blocked: bool = True,
    ) -> Tuple[List[Coord], int]:
        pq: List[Tuple[float, Coord]] = [(0.0, start)]
        dist_map: Dict[Coord, float] = {start: 0.0}
        came_from: Dict[Coord, Optional[Coord]] = {start: None}
        explored = 0
        penalized = penalized_cells or set()

        while pq:
            cost, cur = heapq.heappop(pq)
            if cost > dist_map.get(cur, float("inf")):
                continue
            explored += 1
            if cur == goal:
                return self._reconstruct(came_from, goal), explored

            for dr, dc in DIRS:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not occupancy.is_passable_belief(nxt, treat_dynamic_as_blocked):
                    continue
                step_cost = 1.0
                if occupancy.get_state(nxt) == CellState.HAZARD:
                    step_cost += 2.5
                if nxt in penalized:
                    step_cost += 6.0
                new_cost = cost + step_cost
                if new_cost < dist_map.get(nxt, float("inf")):
                    dist_map[nxt] = new_cost
                    came_from[nxt] = cur
                    heapq.heappush(pq, (new_cost, nxt))
        return [], explored

    def _astar(
        self,
        start: Coord,
        goal: Coord,
        occupancy: OccupancyGrid,
        treat_dynamic_as_blocked: bool = True,
    ) -> Tuple[List[Coord], int]:
        pq: List[Tuple[float, float, Coord]] = [(float(self.manhattan(start, goal)), 0.0, start)]
        g_score: Dict[Coord, float] = {start: 0.0}
        came_from: Dict[Coord, Optional[Coord]] = {start: None}
        explored = 0

        while pq:
            _, g, cur = heapq.heappop(pq)
            if g > g_score.get(cur, float("inf")):
                continue
            explored += 1
            if cur == goal:
                return self._reconstruct(came_from, goal), explored

            for dr, dc in DIRS:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not occupancy.is_passable_belief(nxt, treat_dynamic_as_blocked):
                    continue
                step_cost = 1.0 + (2.0 if occupancy.get_state(nxt) == CellState.HAZARD else 0.0)
                tentative_g = g + step_cost
                if tentative_g < g_score.get(nxt, float("inf")):
                    g_score[nxt] = tentative_g
                    came_from[nxt] = cur
                    f = tentative_g + float(self.manhattan(nxt, goal))
                    heapq.heappush(pq, (f, tentative_g, nxt))
        return [], explored

    def _adaptive_astar(
        self,
        start: Coord,
        goal: Coord,
        occupancy: OccupancyGrid,
        start_dir: int,
        weights: CostWeights,
        predictor: Optional[ObstaclePredictor],
        experience: Optional[ExperienceMemory],
        treat_dynamic_as_blocked: bool = True,
    ) -> Tuple[List[Coord], int]:
        """
        State-augmented A* over (row, col, direction) tracking arrival step `t`
        to incorporate turn penalties, dynamic obstacle trajectory predictions,
        terrain uncertainty, energy cost, and learned experience risk.
        """
        State = Tuple[Coord, int]
        start_state: State = (start, start_dir)
        h0 = weights.distance * self.manhattan(start, goal)
        # Heap items: (f_score, g_score, step_depth, state)
        pq: List[Tuple[float, float, int, State]] = [(h0, 0.0, 0, start_state)]
        g_score: Dict[State, float] = {start_state: 0.0}
        came_from: Dict[State, Optional[State]] = {start_state: None}
        explored = 0

        while pq:
            _, g, step_t, (cur, cur_dir) = heapq.heappop(pq)
            if g > g_score.get((cur, cur_dir), float("inf")):
                continue
            explored += 1
            if cur == goal:
                # Reconstruct coordinate list
                rev: List[Coord] = []
                node: Optional[State] = (cur, cur_dir)
                while node is not None:
                    rev.append(node[0])
                    node = came_from[node]
                rev.reverse()
                return rev, explored

            next_t = step_t + 1
            for next_dir, (dr, dc) in enumerate(DIRS):
                nxt = (cur[0] + dr, cur[1] + dc)
                if not occupancy.is_passable_belief(nxt, treat_dynamic_as_blocked):
                    continue

                step_cost = self._transition_cost(
                    nxt=nxt,
                    cur_dir=cur_dir,
                    next_dir=next_dir,
                    next_t=next_t,
                    occupancy=occupancy,
                    weights=weights,
                    predictor=predictor,
                    experience=experience,
                )
                tentative_g = g + step_cost
                nxt_state: State = (nxt, next_dir)
                if tentative_g < g_score.get(nxt_state, float("inf")):
                    g_score[nxt_state] = tentative_g
                    came_from[nxt_state] = (cur, cur_dir)
                    # Admissible lower bound scaled by distance weight
                    h = max(0.2, weights.distance) * self.manhattan(nxt, goal)
                    heapq.heappush(pq, (tentative_g + h, tentative_g, next_t, nxt_state))

        return [], explored

    def _transition_cost(
        self,
        nxt: Coord,
        cur_dir: int,
        next_dir: int,
        next_t: int,
        occupancy: OccupancyGrid,
        weights: CostWeights,
        predictor: Optional[ObstaclePredictor],
        experience: Optional[ExperienceMemory],
    ) -> float:
        # 1. Distance
        c_dist = weights.distance * 1.0

        # 2. Collision risk (static hazard + predicted dynamic obstacle occupancy)
        static_risk = 3.2 if occupancy.get_state(nxt) == CellState.HAZARD else 0.0
        # Proximity to known hazard cells adds mild buffer risk
        for dr, dc in DIRS:
            adj = (nxt[0] + dr, nxt[1] + dc)
            if occupancy.in_bounds(adj) and occupancy.get_state(adj) == CellState.HAZARD:
                static_risk += 0.35
        dyn_risk = predictor.risk_at(nxt, next_t) if predictor and next_t <= predictor.horizon else 0.0
        # Immediate occupancy risk at t=1 so Adaptive avoids stepping into currently occupied cells
        if next_t == 1 and nxt in occupancy.dynamic_cells:
            dyn_risk += 6.0
        c_risk = weights.collision_risk * (static_risk + dyn_risk)

        # 3. Turn penalty
        dir_diff = abs(next_dir - cur_dir)
        turns = 2 if dir_diff == 2 else (0 if dir_diff == 0 else 1)
        c_turn = weights.turns * turns

        # 4. Energy estimate
        terrain_energy = 1.0 if occupancy.get_state(nxt) == CellState.HAZARD else 0.45
        turn_energy = 0.20 * turns
        c_energy = weights.energy * (terrain_energy + turn_energy)

        # 5. Unknown terrain uncertainty
        c_unc = weights.unknown_uncertainty * occupancy.cell_uncertainty(nxt)

        # 6. Experience memory penalty + mild anti-oscillation visit penalty
        exp_pen = experience.get_cell_penalty(nxt) if experience else 0.0
        c_exp = weights.experience * exp_pen
        visits = int(occupancy.visit_counts[nxt[0], nxt[1]]) if occupancy.in_bounds(nxt) else 0
        c_loop = 0.9 * max(0, visits - 1)

        return max(0.15, c_dist + c_risk + c_turn + c_energy + c_unc + c_exp + c_loop)

    def evaluate_path_cost(
        self,
        path: List[Coord],
        occupancy: OccupancyGrid,
        start_dir: int,
        weights: CostWeights,
        predictor: Optional[ObstaclePredictor],
        experience: Optional[ExperienceMemory],
    ) -> CostBreakdown:
        bd = CostBreakdown()
        if len(path) < 2:
            return bd

        cur_dir = start_dir
        for i in range(1, len(path)):
            prev = path[i - 1]
            nxt = path[i]
            dr, dc = nxt[0] - prev[0], nxt[1] - prev[1]
            next_dir = DIRS.index((dr, dc)) if (dr, dc) in DIRS else cur_dir
            dir_diff = abs(next_dir - cur_dir)
            turns = 2 if dir_diff == 2 else (0 if dir_diff == 0 else 1)

            bd.turns_count += 1 if turns > 0 else 0
            bd.distance_cost += weights.distance * 1.0

            static_risk = 3.2 if occupancy.get_state(nxt) == CellState.HAZARD else 0.0
            dyn_risk = predictor.risk_at(nxt, i) if predictor and i <= predictor.horizon else 0.0
            bd.risk_cost += weights.collision_risk * (static_risk + dyn_risk)
            bd.turn_cost += weights.turns * turns

            terrain_energy = 1.0 if occupancy.get_state(nxt) == CellState.HAZARD else 0.45
            bd.energy_cost += weights.energy * (terrain_energy + 0.20 * turns)
            bd.uncertainty_cost += weights.unknown_uncertainty * occupancy.cell_uncertainty(nxt)
            if experience:
                bd.experience_cost += weights.experience * experience.get_cell_penalty(nxt)
            cur_dir = next_dir

        bd.distance_cost = round(bd.distance_cost, 2)
        bd.risk_cost = round(bd.risk_cost, 2)
        bd.turn_cost = round(bd.turn_cost, 2)
        bd.energy_cost = round(bd.energy_cost, 2)
        bd.uncertainty_cost = round(bd.uncertainty_cost, 2)
        bd.experience_cost = round(bd.experience_cost, 2)
        bd.total_cost = round(
            bd.distance_cost
            + bd.risk_cost
            + bd.turn_cost
            + bd.energy_cost
            + bd.uncertainty_cost
            + bd.experience_cost,
            2,
        )
        return bd

    def _find_alternative_route(
        self,
        start: Coord,
        goal: Coord,
        occupancy: OccupancyGrid,
        primary: List[Coord],
    ) -> List[Coord]:
        """
        Produce a meaningful alternative route for comparison:
        First try unweighted BFS shortest geometric route; if identical to `primary`,
        penalize the middle portion of `primary` to discover a secondary bypass.
        """
        bfs_path, _ = self._bfs(start, goal, occupancy)
        if bfs_path and bfs_path != primary:
            return bfs_path
        if len(primary) >= 5:
            mid = set(primary[2:-2])
            alt, _ = self._dijkstra(start, goal, occupancy, penalized_cells=mid)
            if alt and alt != primary:
                return alt
        return []

    @staticmethod
    def _build_explanation(
        algorithm: PlannerAlgorithm,
        path: List[Coord],
        alt_path: List[Coord],
        bd: CostBreakdown,
        weights: CostWeights,
    ) -> str:
        steps = max(0, len(path) - 1)
        if algorithm != PlannerAlgorithm.ADAPTIVE:
            return (
                f"{algorithm.value}: {steps} steps, {bd.turns_count} turns "
                f"(optimizes hop/geometric cost without predictive risk weights)."
            )
        factors = []
        if bd.risk_cost > 0.5:
            factors.append(f"risk={bd.risk_cost:.1f}")
        if bd.experience_cost > 0.2:
            factors.append(f"exp={bd.experience_cost:.1f}")
        if bd.uncertainty_cost > 1.0:
            factors.append(f"unc={bd.uncertainty_cost:.1f}")
        extra = f" [{', '.join(factors)}]" if factors else ""
        alt_note = f" vs alt {len(alt_path)-1} steps" if alt_path else ""
        return (
            f"Adaptive J={bd.total_cost:.1f}: {steps} steps{alt_note}, "
            f"{bd.turns_count} turns{extra}."
        )

    @staticmethod
    def _reconstruct(came_from: Dict[Coord, Optional[Coord]], goal: Coord) -> List[Coord]:
        rev: List[Coord] = []
        cur: Optional[Coord] = goal
        while cur is not None:
            rev.append(cur)
            cur = came_from[cur]
        rev.reverse()
        return rev
