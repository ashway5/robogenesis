"""
Internal Occupancy Grid & Partial Observability Model (Module A).
Maintains the robot's subjective belief about the environment separately from
ground truth: unknown, explored/traversable, blocked/wall, hazard, and dynamic.
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Set, Tuple
import numpy as np

from neuropath_ai.config import CellState

Coord = Tuple[int, int]


class OccupancyGrid:
    """Robot's internal spatial belief map updated via simulated sensor scans."""

    def __init__(self, rows: int, cols: int, partial_observability: bool = True) -> None:
        self.rows = rows
        self.cols = cols
        self.partial_observability = partial_observability

        self.belief = np.full((rows, cols), int(CellState.UNKNOWN), dtype=np.int32)
        self.explored = np.zeros((rows, cols), dtype=bool)
        self.uncertainty = np.ones((rows, cols), dtype=np.float32)
        self.dynamic_cells: Set[Coord] = set()
        self.visit_counts = np.zeros((rows, cols), dtype=np.int32)

    def reset(self) -> None:
        self.belief.fill(int(CellState.UNKNOWN))
        self.explored.fill(False)
        self.uncertainty.fill(1.0)
        self.dynamic_cells.clear()
        self.visit_counts.fill(0)

    def reveal_full_map(self, ground_truth: np.ndarray) -> None:
        """Used when partial observability is toggled off for algorithm baselines."""
        self.belief = ground_truth.copy()
        self.explored.fill(True)
        self.uncertainty.fill(0.05)

    def in_bounds(self, pos: Coord) -> bool:
        r, c = pos
        return 0 <= r < self.rows and 0 <= c < self.cols

    def get_state(self, pos: Coord) -> CellState:
        return CellState(int(self.belief[pos[0], pos[1]]))

    def is_passable_belief(self, pos: Coord, treat_dynamic_as_blocked: bool = True) -> bool:
        """
        Return True if the robot believes a cell can be traversed.
        Unknown cells are treated optimistically as traversable (with uncertainty penalty).
        """
        if not self.in_bounds(pos):
            return False
        state = int(self.belief[pos[0], pos[1]])
        if state == CellState.WALL:
            return False
        if treat_dynamic_as_blocked and pos in self.dynamic_cells:
            return False
        return True

    def mark_visited(self, pos: Coord) -> None:
        r, c = pos
        if self.in_bounds(pos):
            self.visit_counts[r, c] += 1
            self.explored[r, c] = True
            self.uncertainty[r, c] = max(0.02, float(self.uncertainty[r, c]) * 0.5)

    def update_from_observations(
        self,
        observed_static: Dict[Coord, CellState],
        observed_dynamic: Iterable[Coord],
    ) -> Dict[str, List[Coord]]:
        """
        Integrate new sensor observations into the internal occupancy grid.

        Returns a summary dict of newly discovered walls, hazards, and dynamic
        obstacles so the decision engine can evaluate whether replanning is needed.
        """
        changes: Dict[str, List[Coord]] = {
            "newly_explored": [],
            "new_walls": [],
            "new_hazards": [],
            "dynamic_seen": [],
        }

        for pos, state in observed_static.items():
            if not self.in_bounds(pos):
                continue
            r, c = pos
            prev = int(self.belief[r, c])
            if not self.explored[r, c]:
                self.explored[r, c] = True
                changes["newly_explored"].append(pos)

            self.belief[r, c] = int(state)
            # Confidence sharpens with repeated observation
            self.uncertainty[r, c] = max(0.04, float(self.uncertainty[r, c]) * 0.35)

            if state == CellState.WALL and prev != int(CellState.WALL):
                changes["new_walls"].append(pos)
            elif state == CellState.HAZARD and prev != int(CellState.HAZARD):
                changes["new_hazards"].append(pos)

        self.dynamic_cells = {pos for pos in observed_dynamic if self.in_bounds(pos)}
        changes["dynamic_seen"] = list(self.dynamic_cells)
        return changes

    def exploration_ratio(self) -> float:
        return float(np.mean(self.explored))

    def cell_uncertainty(self, pos: Coord) -> float:
        if not self.in_bounds(pos):
            return 1.0
        return float(self.uncertainty[pos[0], pos[1]])
