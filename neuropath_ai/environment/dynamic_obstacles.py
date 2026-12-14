"""
Dynamic Moving Obstacles with Distinct Kinematic Patterns (Module B).
Supports patrol, loop, erratic random walk, and targeted interceptor behaviors.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple
import numpy as np

from neuropath_ai.config import CellState, ObstaclePattern
from neuropath_ai.environment.maze_generator import EnvironmentMap

Coord = Tuple[int, int]


@dataclass
class DynamicObstacle:
    """A moving obstacle inside the maze."""
    obstacle_id: str
    pos: Coord
    pattern: ObstaclePattern
    velocity: Tuple[int, int] = (0, 1)
    speed_divider: int = 1  # Moves every N simulation steps
    waypoints: List[Coord] = field(default_factory=list)
    waypoint_idx: int = 0
    history: Deque[Tuple[int, int, int]] = field(default_factory=lambda: deque(maxlen=24))
    step_counter: int = 0

    def record(self, tick: int) -> None:
        self.history.append((self.pos[0], self.pos[1], tick))


class DynamicObstacleManager:
    """Manages spawning, deterministic stepping, and querying dynamic obstacles."""

    def __init__(self, seed: int = 42) -> None:
        self.rng = np.random.default_rng(seed)
        self.obstacles: List[DynamicObstacle] = []
        self._next_id = 1

    def reset(self, seed: Optional[int] = None) -> None:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.obstacles.clear()
        self._next_id = 1

    def spawn_obstacles(
        self,
        env: EnvironmentMap,
        count: int,
        robot_pos: Coord,
        seed: Optional[int] = None,
    ) -> None:
        """Spawn `count` moving obstacles with varied movement patterns."""
        self.reset(seed=seed)
        candidates = [
            (r, c)
            for r in range(1, env.rows - 1)
            for c in range(1, env.cols - 1)
            if env.is_traversable((r, c))
            and abs(r - robot_pos[0]) + abs(c - robot_pos[1]) >= 5
            and (r, c) != env.goal
        ]
        if not candidates:
            return

        self.rng.shuffle(candidates)
        patterns = [
            ObstaclePattern.PATROL,
            ObstaclePattern.LOOP,
            ObstaclePattern.ERRATIC,
            ObstaclePattern.INTERCEPTOR,
        ]
        for i in range(min(count, len(candidates))):
            pos = candidates[i]
            pattern = patterns[i % len(patterns)]
            self.add_obstacle(env, pos=pos, pattern=pattern, tick=0)

    def add_obstacle(
        self,
        env: EnvironmentMap,
        pos: Optional[Coord] = None,
        pattern: Optional[ObstaclePattern] = None,
        robot_pos: Optional[Coord] = None,
        tick: int = 0,
        waypoints: Optional[List[Coord]] = None,
    ) -> Optional[DynamicObstacle]:
        """Add a dynamic obstacle at `pos` or a smart valid corridor cell."""
        occupied = {obs.pos for obs in self.obstacles}
        if pos is None:
            candidates = [
                (r, c)
                for r in range(1, env.rows - 1)
                for c in range(1, env.cols - 1)
                if env.is_traversable((r, c))
                and (r, c) not in occupied
                and (r, c) != env.goal
                and (robot_pos is None or abs(r - robot_pos[0]) + abs(c - robot_pos[1]) >= 3)
            ]
            if not candidates:
                return None
            pos = candidates[int(self.rng.integers(0, len(candidates)))]
        else:
            if not env.is_traversable(pos) or pos == env.goal or pos == robot_pos:
                return None

        if pattern is None:
            pattern = ObstaclePattern.PATROL

        # Pick initial valid velocity toward an open neighbor
        valid_dirs = [
            (dr, dc)
            for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0))
            if env.is_traversable((pos[0] + dr, pos[1] + dc))
        ]
        vel = valid_dirs[int(self.rng.integers(0, len(valid_dirs)))] if valid_dirs else (0, 0)

        if waypoints is None and pattern in (ObstaclePattern.LOOP, ObstaclePattern.INTERCEPTOR):
            waypoints = self._build_local_waypoints(env, pos)

        obs = DynamicObstacle(
            obstacle_id=f"OBS-{self._next_id:02d}",
            pos=pos,
            pattern=pattern,
            velocity=vel,
            speed_divider=1,
            waypoints=waypoints or [],
        )
        obs.record(tick)
        self._next_id += 1
        self.obstacles.append(obs)
        return obs

    def _build_local_waypoints(self, env: EnvironmentMap, origin: Coord) -> List[Coord]:
        """Construct a back-and-forth corridor or local loop of traversable cells."""
        pts: List[Coord] = [origin]
        cur = origin
        visited = {origin}
        for _ in range(8):
            nxt_options = [
                (cur[0] + dr, cur[1] + dc)
                for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0))
                if env.is_traversable((cur[0] + dr, cur[1] + dc))
                and (cur[0] + dr, cur[1] + dc) not in visited
            ]
            if not nxt_options:
                break
            cur = nxt_options[0]
            visited.add(cur)
            pts.append(cur)
        if len(pts) > 2:
            pts = pts + list(reversed(pts[1:-1]))
        return pts

    def step(self, env: EnvironmentMap, tick: int, robot_pos: Optional[Coord] = None) -> None:
        """Advance all dynamic obstacles by one simulation tick."""
        for obs in self.obstacles:
            obs.step_counter += 1
            if obs.step_counter % obs.speed_divider != 0:
                obs.record(tick)
                continue

            next_pos = self._compute_next_pos(obs, env, robot_pos)
            dr = next_pos[0] - obs.pos[0]
            dc = next_pos[1] - obs.pos[1]
            if (dr, dc) != (0, 0):
                obs.velocity = (dr, dc)
            obs.pos = next_pos
            obs.record(tick)

    def _compute_next_pos(
        self,
        obs: DynamicObstacle,
        env: EnvironmentMap,
        robot_pos: Optional[Coord],
    ) -> Coord:
        r, c = obs.pos
        if obs.pattern in (ObstaclePattern.LOOP, ObstaclePattern.INTERCEPTOR) and len(obs.waypoints) >= 2:
            obs.waypoint_idx = (obs.waypoint_idx + 1) % len(obs.waypoints)
            target = obs.waypoints[obs.waypoint_idx]
            if env.is_traversable(target) and abs(target[0] - r) + abs(target[1] - c) <= 1:
                return target
            # Step 1 cell toward waypoint if separated
            best = obs.pos
            best_d = abs(target[0] - r) + abs(target[1] - c)
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                cand = (r + dr, c + dc)
                if env.is_traversable(cand):
                    d = abs(target[0] - cand[0]) + abs(target[1] - cand[1])
                    if d < best_d:
                        best_d = d
                        best = cand
            return best

        if obs.pattern == ObstaclePattern.PATROL:
            vr, vc = obs.velocity
            ahead = (r + vr, c + vc)
            if (vr, vc) != (0, 0) and env.is_traversable(ahead):
                return ahead
            # Reverse direction
            rev = (r - vr, c - vc)
            if (vr, vc) != (0, 0) and env.is_traversable(rev):
                obs.velocity = (-vr, -vc)
                return rev
            # Otherwise pick any open direction
            for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                cand = (r + dr, c + dc)
                if env.is_traversable(cand):
                    obs.velocity = (dr, dc)
                    return cand
            return obs.pos

        # ERRATIC pattern: prefers continuing forward 65% of the time, else random open neighbor
        neighbors = [
            (r + dr, c + dc)
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1))
            if env.is_traversable((r + dr, c + dc))
        ]
        if not neighbors:
            return obs.pos
        ahead = (r + obs.velocity[0], c + obs.velocity[1])
        if ahead in neighbors and self.rng.random() < 0.65:
            return ahead
        return neighbors[int(self.rng.integers(0, len(neighbors)))]

    def occupied_positions(self) -> Dict[Coord, DynamicObstacle]:
        return {obs.pos: obs for obs in self.obstacles}
