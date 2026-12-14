"""
Solvable Maze and Hazardous Environment Generator for NEUROPATH AI.
Generates reproducible grid worlds with loops (braiding) for multi-route
trade-offs, hazard zones, and the deterministic Impossible Maze Challenge map.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import List, Optional, Set, Tuple
import numpy as np

from neuropath_ai.config import CellState

Coord = Tuple[int, int]


@dataclass
class EnvironmentMap:
    """Ground-truth environment representation."""
    grid: np.ndarray              # shape (rows, cols), values from CellState
    start: Coord
    goal: Coord
    seed: int
    hazard_cells: Set[Coord]
    challenge_mode: bool = False

    @property
    def rows(self) -> int:
        return int(self.grid.shape[0])

    @property
    def cols(self) -> int:
        return int(self.grid.shape[1])

    def in_bounds(self, pos: Coord) -> bool:
        r, c = pos
        return 0 <= r < self.rows and 0 <= c < self.cols

    def is_traversable(self, pos: Coord) -> bool:
        if not self.in_bounds(pos):
            return False
        return self.grid[pos[0], pos[1]] in (CellState.TRAVERSABLE, CellState.HAZARD)

    def is_hazard(self, pos: Coord) -> bool:
        if not self.in_bounds(pos):
            return False
        return self.grid[pos[0], pos[1]] == CellState.HAZARD


def is_solvable(
    grid: np.ndarray,
    start: Coord,
    goal: Coord,
    avoid_hazards: bool = False,
) -> bool:
    """Verify via BFS whether a valid path exists from start to goal."""
    rows, cols = grid.shape
    allowed = (CellState.TRAVERSABLE,) if avoid_hazards else (CellState.TRAVERSABLE, CellState.HAZARD)
    if grid[start[0], start[1]] not in allowed or grid[goal[0], goal[1]] not in allowed:
        return False

    visited = {start}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        if (r, c) == goal:
            return True
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and (nr, nc) not in visited:
                if grid[nr, nc] in allowed:
                    visited.add((nr, nc))
                    queue.append((nr, nc))
    return False


def shortest_path_bfs(grid: np.ndarray, start: Coord, goal: Coord) -> List[Coord]:
    """Return shortest unweighted path on ground-truth grid (utility for setup/validation)."""
    rows, cols = grid.shape
    allowed = (CellState.TRAVERSABLE, CellState.HAZARD)
    queue = deque([(start, [start])])
    visited = {start}
    while queue:
        (r, c), path = queue.popleft()
        if (r, c) == goal:
            return path
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and (nr, nc) not in visited:
                if grid[nr, nc] in allowed:
                    visited.add((nr, nc))
                    queue.append(((nr, nc), path + [(nr, nc)]))
    return []


class MazeGenerator:
    """Generates random solvable braided mazes and curated challenge arenas."""

    @staticmethod
    def generate(
        rows: int = 21,
        cols: int = 21,
        seed: int = 42,
        braid_factor: float = 0.35,
        hazard_ratio: float = 0.06,
    ) -> EnvironmentMap:
        """
        Generate a solvable maze with controlled loops and hazard zones.

        Odd dimensions are preferred for clean wall-corridor carving; even
        dimensions are handled gracefully by ensuring start/goal connectivity.
        """
        rows = max(9, rows if rows % 2 == 1 else rows + 1)
        cols = max(9, cols if cols % 2 == 1 else cols + 1)
        rng = np.random.default_rng(seed)

        grid = np.full((rows, cols), int(CellState.WALL), dtype=np.int32)
        start: Coord = (1, 1)
        goal: Coord = (rows - 2, cols - 2)

        # Iterative randomized depth-first search (recursive backtracker)
        stack: List[Coord] = [start]
        grid[start] = int(CellState.TRAVERSABLE)

        while stack:
            r, c = stack[-1]
            neighbors: List[Tuple[Coord, Coord]] = []
            for dr, dc in ((-2, 0), (2, 0), (0, -2), (0, 2)):
                nr, nc = r + dr, c + dc
                if 1 <= nr < rows - 1 and 1 <= nc < cols - 1 and grid[nr, nc] == CellState.WALL:
                    neighbors.append(((r + dr // 2, c + dc // 2), (nr, nc)))

            if neighbors:
                idx = int(rng.integers(0, len(neighbors)))
                wall_cell, next_cell = neighbors[idx]
                grid[wall_cell] = int(CellState.TRAVERSABLE)
                grid[next_cell] = int(CellState.TRAVERSABLE)
                stack.append(next_cell)
            else:
                stack.pop()

        # Braid dead ends and add strategic loops so multi-objective planning has choices
        if braid_factor > 0:
            for r in range(1, rows - 1):
                for c in range(1, cols - 1):
                    if grid[r, c] != CellState.TRAVERSABLE:
                        continue
                    open_neighbors = sum(
                        1
                        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1))
                        if grid[r + dr, c + dc] == CellState.TRAVERSABLE
                    )
                    if open_neighbors <= 1 and rng.random() < braid_factor:
                        candidates = []
                        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                            wr, wc = r + dr, c + dc
                            tr, tc = r + 2 * dr, c + 2 * dc
                            if (
                                1 <= tr < rows - 1
                                and 1 <= tc < cols - 1
                                and grid[wr, wc] == CellState.WALL
                                and grid[tr, tc] == CellState.TRAVERSABLE
                            ):
                                candidates.append((wr, wc))
                        if candidates:
                            wr, wc = candidates[int(rng.integers(0, len(candidates)))]
                            grid[wr, wc] = int(CellState.TRAVERSABLE)

        # Ensure goal is reachable even on unusual inputs
        grid[goal] = int(CellState.TRAVERSABLE)
        if not is_solvable(grid, start, goal):
            # Carve fallback L-corridor
            for r in range(1, rows - 1):
                grid[r, 1] = int(CellState.TRAVERSABLE)
            for c in range(1, cols - 1):
                grid[rows - 2, c] = int(CellState.TRAVERSABLE)

        # Place hazard zones while guaranteeing a clean non-hazard route exists
        hazard_cells: Set[Coord] = set()
        if hazard_ratio > 0:
            traversable_coords = [
                (r, c)
                for r in range(1, rows - 1)
                for c in range(1, cols - 1)
                if grid[r, c] == CellState.TRAVERSABLE
                and abs(r - start[0]) + abs(c - start[1]) > 2
                and abs(r - goal[0]) + abs(c - goal[1]) > 2
            ]
            rng.shuffle(traversable_coords)
            target_hazards = int(len(traversable_coords) * hazard_ratio)
            for pos in traversable_coords:
                if len(hazard_cells) >= target_hazards:
                    break
                grid[pos] = int(CellState.HAZARD)
                if is_solvable(grid, start, goal, avoid_hazards=True):
                    hazard_cells.add(pos)
                else:
                    grid[pos] = int(CellState.TRAVERSABLE)

        return EnvironmentMap(
            grid=grid,
            start=start,
            goal=goal,
            seed=seed,
            hazard_cells=hazard_cells,
            challenge_mode=False,
        )

    @staticmethod
    def generate_impossible_challenge(seed: int = 2026) -> EnvironmentMap:
        """
        Build the deterministic 'IMPOSSIBLE MAZE CHALLENGE' 21x21 arena.

        Design properties:
        - Start at (1, 1), Goal at (19, 19).
        - An initially tempting upper/central corridor (row 5 / col 11) looks shorter,
          leading into an initially unknown region beyond sensor range (r > 5).
        - An alternative western/southern safe bypass corridor exists with slightly
          greater geometric length, enabling autonomous predictive rerouting when
          dynamic sweep obstacles & hazard barriers render the primary corridor unsafe.
        """
        env = MazeGenerator.generate(
            rows=21,
            cols=21,
            seed=seed,
            braid_factor=0.45,
            hazard_ratio=0.05,
        )
        grid = env.grid

        # Carve explicit primary shortcut corridor through row 3 & col 15 (initially looks shortest!)
        for c in range(1, 16):
            grid[3, c] = int(CellState.TRAVERSABLE)
        for r in range(3, 14):
            grid[r, 15] = int(CellState.TRAVERSABLE)
        for c in range(15, 20):
            grid[13, c] = int(CellState.TRAVERSABLE)
        for r in range(13, 20):
            grid[r, 19] = int(CellState.TRAVERSABLE)
        # Ensure clean entry from (1,1) down to (3,1) and sightline across row 3
        grid[2, 1] = int(CellState.TRAVERSABLE)
        grid[3, 1] = int(CellState.TRAVERSABLE)
        grid[2, 2] = int(CellState.TRAVERSABLE)
        grid[2, 3] = int(CellState.TRAVERSABLE)

        # Carve reliable alternative western-southern bypass corridor
        for r in range(1, 18):
            grid[r, 1] = int(CellState.TRAVERSABLE)
        for c in range(1, 19):
            grid[17, c] = int(CellState.TRAVERSABLE)
        for r in range(17, 20):
            grid[r, 17] = int(CellState.TRAVERSABLE)
        grid[19, 18] = int(CellState.TRAVERSABLE)
        grid[19, 19] = int(CellState.TRAVERSABLE)

        # Clear start & goal safety pockets
        for pos in ((1, 1), (1, 2), (2, 1), (19, 19), (18, 19), (19, 18)):
            grid[pos] = int(CellState.TRAVERSABLE)

        # Refresh hazard set from actual grid
        hazard_cells = {
            (r, c)
            for r in range(env.rows)
            for c in range(env.cols)
            if grid[r, c] == CellState.HAZARD
        }
        return EnvironmentMap(
            grid=grid,
            start=(1, 1),
            goal=(19, 19),
            seed=seed,
            hazard_cells=hazard_cells,
            challenge_mode=True,
        )
