"""
Predictive Dynamic Obstacle Intelligence (Module B).
Tracks observed moving obstacles, predicts multi-step future trajectories
with confidence envelopes, detects path conflicts, and measures real
prediction accuracy against subsequent observations.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

from neuropath_ai.config import CellState, ObstaclePattern
from neuropath_ai.environment.dynamic_obstacles import DynamicObstacle
from neuropath_ai.environment.occupancy_grid import OccupancyGrid

Coord = Tuple[int, int]


@dataclass
class PredictedStep:
    """Single predicted future position for an obstacle."""
    obstacle_id: str
    step_offset: int          # +1, +2, ...
    target_tick: int
    pos: Coord
    probability: float        # Confidence in [0, 1]
    spread_radius: float      # Visual uncertainty radius in cells


@dataclass
class PathConflict:
    """Predicted future collision or near-collision along a planned route."""
    step_index: int
    robot_pos: Coord
    obstacle_id: str
    predicted_obstacle_pos: Coord
    distance: float
    severity: str             # "CRITICAL" or "WARNING"


class ObstaclePredictor:
    """Trajectory estimator and conflict detector for dynamic obstacles."""

    def __init__(self, horizon: int = 6) -> None:
        self.horizon = horizon
        # History of observed (row, col, tick) per obstacle_id
        self.observed_tracks: Dict[str, Deque[Tuple[int, int, int]]] = {}
        self.last_patterns: Dict[str, ObstaclePattern] = {}
        self.last_velocities: Dict[str, Tuple[int, int]] = {}

        # Active predictions keyed by obstacle_id
        self.predictions: Dict[str, List[PredictedStep]] = {}

        # Buffered past predictions for accuracy evaluation: (target_tick, obs_id) -> PredictedStep
        self._eval_buffer: Dict[Tuple[int, str], PredictedStep] = {}
        self.total_evaluations: int = 0
        self.accurate_hits: float = 0.0  # 1.0 for exact cell, 0.5 for adjacent 1-cell margin

    def reset(self) -> None:
        self.observed_tracks.clear()
        self.last_patterns.clear()
        self.last_velocities.clear()
        self.predictions.clear()
        self._eval_buffer.clear()
        self.total_evaluations = 0
        self.accurate_hits = 0.0

    def update_observations(
        self,
        observed_dynamic: Dict[Coord, DynamicObstacle],
        occupancy: OccupancyGrid,
        current_tick: int,
    ) -> None:
        """
        Ingest currently observed obstacles, evaluate prior predictions,
        and forecast future trajectories for the next `horizon` steps.
        """
        # 1. Evaluate previous predictions against actual observations at current_tick
        for pos, obs in observed_dynamic.items():
            key = (current_tick, obs.obstacle_id)
            if key in self._eval_buffer:
                pred = self._eval_buffer.pop(key)
                dist = abs(pred.pos[0] - pos[0]) + abs(pred.pos[1] - pos[1])
                self.total_evaluations += 1
                if dist == 0:
                    self.accurate_hits += 1.0
                elif dist == 1:
                    self.accurate_hits += 0.6

            # Update track history
            track = self.observed_tracks.setdefault(obs.obstacle_id, deque(maxlen=20))
            if not track or track[-1][2] != current_tick:
                track.append((pos[0], pos[1], current_tick))
            self.last_patterns[obs.obstacle_id] = obs.pattern

            # Estimate instantaneous velocity from last 2 observations
            if len(track) >= 2:
                r1, c1, t1 = track[-2]
                r2, c2, t2 = track[-1]
                dt = max(1, t2 - t1)
                vr = int(round((r2 - r1) / dt))
                vc = int(round((c2 - c1) / dt))
                if (vr, vc) != (0, 0):
                    self.last_velocities[obs.obstacle_id] = (
                        max(-1, min(1, vr)),
                        max(-1, min(1, vc)),
                    )
                else:
                    self.last_velocities[obs.obstacle_id] = obs.velocity
            else:
                self.last_velocities[obs.obstacle_id] = obs.velocity

        # Prune stale eval entries older than current_tick
        stale_keys = [k for k in self._eval_buffer if k[0] < current_tick]
        for k in stale_keys:
            self._eval_buffer.pop(k, None)

        # 2. Forecast trajectories for tracked obstacles seen recently (within 6 ticks)
        self.predictions.clear()
        for obs_id, track in list(self.observed_tracks.items()):
            if not track:
                continue
            last_r, last_c, last_t = track[-1]
            age = current_tick - last_t
            if age > 6:
                continue

            vel = self.last_velocities.get(obs_id, (0, 0))
            pattern = self.last_patterns.get(obs_id, ObstaclePattern.PATROL)
            # Propagate from last_t up to current_tick + horizon
            forecast = self._extrapolate_trajectory(
                obs_id=obs_id,
                start_pos=(last_r, last_c),
                start_tick=last_t,
                current_tick=current_tick,
                velocity=vel,
                pattern=pattern,
                track=list(track),
                occupancy=occupancy,
            )
            self.predictions[obs_id] = forecast
            for pstep in forecast:
                # Store step_offset == 1..3 for empirical verification
                if 1 <= pstep.step_offset <= 3:
                    self._eval_buffer[(pstep.target_tick, obs_id)] = pstep

    def _extrapolate_trajectory(
        self,
        obs_id: str,
        start_pos: Coord,
        start_tick: int,
        current_tick: int,
        velocity: Tuple[int, int],
        pattern: ObstaclePattern,
        track: List[Tuple[int, int, int]],
        occupancy: OccupancyGrid,
    ) -> List[PredictedStep]:
        """Predict next `horizon` positions using kinematics + known map walls."""
        r, c = start_pos
        vr, vc = velocity
        results: List[PredictedStep] = []

        # Detect cyclic loop if same sequence occurred in track
        cycle_next: Optional[List[Coord]] = None
        if pattern in (ObstaclePattern.LOOP, ObstaclePattern.INTERCEPTOR) and len(track) >= 6:
            coords = [(x[0], x[1]) for x in track]
            if coords[-1] in coords[:-1]:
                prev_idx = len(coords) - 1 - list(reversed(coords[:-1])).index(coords[-1]) - 1
                period = len(coords) - 1 - prev_idx
                if period >= 2:
                    cycle_next = coords[prev_idx + 1 :]

        total_steps = (current_tick - start_tick) + self.horizon
        for s in range(1, total_steps + 1):
            sim_tick = start_tick + s
            if cycle_next:
                r, c = cycle_next[(s - 1) % len(cycle_next)]
            elif (vr, vc) != (0, 0):
                nr, nc = r + vr, c + vc
                if occupancy.in_bounds((nr, nc)) and occupancy.get_state((nr, nc)) != CellState.WALL:
                    r, c = nr, nc
                else:
                    # Bounce off known wall
                    rev_r, rev_c = r - vr, c - vc
                    if occupancy.in_bounds((rev_r, rev_c)) and occupancy.get_state((rev_r, rev_c)) != CellState.WALL:
                        vr, vc = -vr, -vc
                        r, c = rev_r, rev_c

            step_offset = sim_tick - current_tick
            if 1 <= step_offset <= self.horizon:
                base_decay = 0.84 if pattern == ObstaclePattern.ERRATIC else 0.93
                prob = max(0.20, (base_decay ** step_offset))
                spread = 0.25 + 0.14 * step_offset if pattern == ObstaclePattern.ERRATIC else 0.18 + 0.08 * step_offset
                results.append(
                    PredictedStep(
                        obstacle_id=obs_id,
                        step_offset=step_offset,
                        target_tick=sim_tick,
                        pos=(r, c),
                        probability=round(prob, 3),
                        spread_radius=round(spread, 2),
                    )
                )
        return results

    def risk_at(self, pos: Coord, step_offset: int) -> float:
        """
        Compute predicted dynamic collision risk at `pos` for future step `step_offset`.
        Checks matching step_offset (+/- 1 temporal tolerance) and spatial proximity.
        """
        risk = 0.0
        for psteps in self.predictions.values():
            for p in psteps:
                dt = abs(p.step_offset - step_offset)
                if dt > 1:
                    continue
                dist = abs(p.pos[0] - pos[0]) + abs(p.pos[1] - pos[1])
                temporal_weight = 1.0 if dt == 0 else 0.45
                if dist == 0:
                    risk += 4.5 * p.probability * temporal_weight
                elif dist == 1:
                    risk += 1.6 * p.probability * temporal_weight
                elif dist == 2:
                    risk += 0.4 * p.probability * temporal_weight
        return risk

    def detect_path_conflicts(
        self,
        planned_path: List[Coord],
        safety_margin: float = 1.1,
    ) -> List[PathConflict]:
        """
        Evaluate whether `planned_path` conflicts with any predicted obstacle trajectory.
        Index `i` in `planned_path` corresponds to future step `i` (index 0 is current pos).
        """
        conflicts: List[PathConflict] = []
        if len(planned_path) <= 1:
            return conflicts

        horizon_limit = min(len(planned_path) - 1, self.horizon)
        for step_idx in range(1, horizon_limit + 1):
            r_pos = planned_path[step_idx]
            for obs_id, psteps in self.predictions.items():
                for p in psteps:
                    if abs(p.step_offset - step_idx) <= 1:
                        dist = ((p.pos[0] - r_pos[0]) ** 2 + (p.pos[1] - r_pos[1]) ** 2) ** 0.5
                        if dist <= safety_margin:
                            severity = "CRITICAL" if dist < 0.6 else "WARNING"
                            conflicts.append(
                                PathConflict(
                                    step_index=step_idx,
                                    robot_pos=r_pos,
                                    obstacle_id=obs_id,
                                    predicted_obstacle_pos=p.pos,
                                    distance=round(dist, 2),
                                    severity=severity,
                                )
                            )
        return conflicts

    def accuracy_percent(self) -> Optional[float]:
        """Return measured prediction accuracy (0-100%), or None if no evaluations yet."""
        if self.total_evaluations == 0:
            return None
        return round((self.accurate_hits / self.total_evaluations) * 100.0, 1)
