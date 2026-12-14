"""
Experience-Based Learning Memory (Module E).
Transparent spatial risk & failure-hotspot memory that updates route costs
across repeated navigation trials without disguising search as deep learning.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import numpy as np

Coord = Tuple[int, int]


@dataclass
class TrialSummary:
    """Measured outcome of a single navigation trial."""
    trial_id: int
    algorithm: str
    seed: int
    learning_enabled: bool
    goal_reached: bool
    path_length: int
    travel_time_steps: int
    collisions: int
    near_collisions: int
    energy_consumed: float
    replans: int


class ExperienceMemory:
    """
    Episodic & Spatial Risk Memory across repeated missions.

    Tracks per-cell empirical danger (collisions, near-collisions, hazards),
    subsystem fault hotspots, dead-end penalties, and proven safe corridors.
    When learning is enabled, the adaptive planner incorporates these empirical
    risk penalties into future route evaluations.
    """

    def __init__(self, rows: int, cols: int, storage_path: Optional[Path] = None) -> None:
        self.rows = rows
        self.cols = cols
        self.storage_path = storage_path
        self.enabled: bool = True

        self.danger_map = np.zeros((rows, cols), dtype=np.float32)
        self.fault_hotspot_map = np.zeros((rows, cols), dtype=np.float32)
        self.dead_end_map = np.zeros((rows, cols), dtype=np.float32)
        self.safe_visits = np.zeros((rows, cols), dtype=np.int32)
        self.trial_history: List[TrialSummary] = []

        if self.storage_path and self.storage_path.exists():
            self.load()

    def resize_if_needed(self, rows: int, cols: int) -> None:
        if (rows, cols) != (self.rows, self.cols):
            self.rows = rows
            self.cols = cols
            self.danger_map = np.zeros((rows, cols), dtype=np.float32)
            self.fault_hotspot_map = np.zeros((rows, cols), dtype=np.float32)
            self.dead_end_map = np.zeros((rows, cols), dtype=np.float32)
            self.safe_visits = np.zeros((rows, cols), dtype=np.int32)

    def reset(self) -> None:
        """Clear all accumulated spatial experience and trial history."""
        self.danger_map.fill(0.0)
        self.fault_hotspot_map.fill(0.0)
        self.dead_end_map.fill(0.0)
        self.safe_visits.fill(0)
        self.trial_history.clear()
        if self.storage_path and self.storage_path.exists():
            try:
                self.storage_path.unlink()
            except OSError:
                pass

    def _in_bounds(self, pos: Coord) -> bool:
        return 0 <= pos[0] < self.rows and 0 <= pos[1] < self.cols

    def record_incident(self, pos: Coord, incident_type: str, severity: float = 1.0) -> None:
        """
        Update spatial memory with an observed negative event:
        - 'collision' / 'near_collision' / 'hazard' -> updates danger_map (+ spatial spillover)
        - 'fault' -> updates fault_hotspot_map
        - 'dead_end' -> updates dead_end_map
        """
        if not self.enabled or not self._in_bounds(pos):
            return

        r, c = pos
        if incident_type == "collision":
            boost = severity * 3.0
        elif incident_type == "hazard":
            boost = severity * 2.0
        elif incident_type == "near_collision":
            boost = severity * 0.45
        elif incident_type == "dynamic_conflict":
            boost = severity * 0.25
        else:
            boost = 0.0

        if boost > 0.0:
            self.danger_map[r, c] = min(10.0, float(self.danger_map[r, c]) + boost)
            # Mild spatial generalization to immediate 4-neighbors
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nr, nc = r + dr, c + dc
                if self._in_bounds((nr, nc)):
                    self.danger_map[nr, nc] = min(8.0, float(self.danger_map[nr, nc]) + boost * 0.25)
        elif incident_type == "fault":
            self.fault_hotspot_map[r, c] = min(8.0, float(self.fault_hotspot_map[r, c]) + severity * 1.5)
        elif incident_type == "dead_end":
            self.dead_end_map[r, c] = min(8.0, float(self.dead_end_map[r, c]) + severity * 1.2)

    def record_safe_traversal(self, pos: Coord) -> None:
        """Reinforce safe traversal and gently decay stale transient danger."""
        if not self.enabled or not self._in_bounds(pos):
            return
        r, c = pos
        self.safe_visits[r, c] += 1
        if self.danger_map[r, c] > 0:
            self.danger_map[r, c] = max(0.0, float(self.danger_map[r, c]) * 0.96)

    def record_failed_route(self, route: List[Coord], weight: float = 1.0) -> None:
        """Penalize a trajectory segment that led to a collision or dead-end failure."""
        if not self.enabled:
            return
        for pos in route:
            self.record_incident(pos, "dead_end", severity=0.6 * weight)

    def get_cell_penalty(self, pos: Coord) -> float:
        """
        Return learned risk penalty for `pos`.
        Returns 0.0 if learning is disabled.
        """
        if not self.enabled or not self._in_bounds(pos):
            return 0.0
        r, c = pos
        penalty = (
            float(self.danger_map[r, c]) * 1.0
            + float(self.fault_hotspot_map[r, c]) * 0.85
            + float(self.dead_end_map[r, c]) * 0.70
        )
        # Small familiarity discount only when no danger recorded
        if penalty < 0.1 and self.safe_visits[r, c] > 0:
            return 0.0
        return min(12.0, penalty)

    def combined_risk_grid(self) -> np.ndarray:
        """Return total learned penalty matrix for visualization."""
        return self.danger_map + 0.85 * self.fault_hotspot_map + 0.70 * self.dead_end_map

    def record_trial(self, summary: TrialSummary) -> None:
        self.trial_history.append(summary)
        if self.storage_path:
            self.save()

    def learning_comparison_stats(self) -> Dict[str, Optional[float]]:
        """Compare first-half vs recent trials (or learning-off vs learning-on)."""
        if not self.trial_history:
            return {
                "total_trials": 0,
                "first_collisions": None,
                "latest_collisions": None,
                "avg_energy_early": None,
                "avg_energy_recent": None,
            }
        early = self.trial_history[: max(1, len(self.trial_history) // 2)]
        recent = self.trial_history[max(1, len(self.trial_history) // 2) :]
        return {
            "total_trials": len(self.trial_history),
            "first_collisions": float(self.trial_history[0].collisions),
            "latest_collisions": float(self.trial_history[-1].collisions),
            "avg_energy_early": round(sum(t.energy_consumed for t in early) / len(early), 2),
            "avg_energy_recent": round(sum(t.energy_consumed for t in recent) / len(recent), 2),
        }

    def save(self) -> None:
        if not self.storage_path:
            return
        self.storage_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "rows": self.rows,
            "cols": self.cols,
            "danger_map": self.danger_map.tolist(),
            "fault_hotspot_map": self.fault_hotspot_map.tolist(),
            "dead_end_map": self.dead_end_map.tolist(),
            "safe_visits": self.safe_visits.tolist(),
            "trial_history": [asdict(t) for t in self.trial_history[-50:]],
        }
        try:
            self.storage_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        except OSError:
            pass

    def load(self) -> None:
        if not self.storage_path or not self.storage_path.exists():
            return
        try:
            data = json.loads(self.storage_path.read_text(encoding="utf-8"))
            if data.get("rows") == self.rows and data.get("cols") == self.cols:
                self.danger_map = np.array(data["danger_map"], dtype=np.float32)
                self.fault_hotspot_map = np.array(data["fault_hotspot_map"], dtype=np.float32)
                self.dead_end_map = np.array(data["dead_end_map"], dtype=np.float32)
                self.safe_visits = np.array(data["safe_visits"], dtype=np.int32)
                self.trial_history = [TrialSummary(**t) for t in data.get("trial_history", [])]
        except Exception:
            pass
