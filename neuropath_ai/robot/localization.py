"""
Robot Localization & Pose Uncertainty Module.
Tracks estimated pose vs true pose, simulates drift/uncertainty faults,
and performs scan-matching recalibration recovery.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple
import numpy as np

from neuropath_ai.environment.maze_generator import EnvironmentMap

Coord = Tuple[int, int]


@dataclass
class PoseEstimate:
    estimated_pos: Coord
    uncertainty_radius: float  # In grid cells (0.05 = crisp, >1.0 = degraded)
    confident: bool


class LocalizationModule:
    """Simulates pose estimation and localization uncertainty recovery."""

    def __init__(self, start_pos: Coord = (1, 1), seed: int = 42) -> None:
        self.rng = np.random.default_rng(seed)
        self.estimated_pos: Coord = start_pos
        self.uncertainty_radius: float = 0.08
        self.drift_offset: Tuple[int, int] = (0, 0)
        self.degraded: bool = False

    def reset(self, start_pos: Coord) -> None:
        self.estimated_pos = start_pos
        self.uncertainty_radius = 0.08
        self.drift_offset = (0, 0)
        self.degraded = False

    def update(self, true_pos: Coord, env: EnvironmentMap, moved: bool) -> PoseEstimate:
        """Update estimated pose after a robot motion step."""
        if not self.degraded:
            self.estimated_pos = true_pos
            self.uncertainty_radius = max(0.05, min(0.22, self.uncertainty_radius * 0.9 + 0.01))
        else:
            # Apply drift offset constrained inside bounds
            dr, dc = self.drift_offset
            cand = (
                max(0, min(env.rows - 1, true_pos[0] + dr)),
                max(0, min(env.cols - 1, true_pos[1] + dc)),
            )
            self.estimated_pos = cand
            if moved:
                self.uncertainty_radius = min(2.5, self.uncertainty_radius + 0.12)

        return PoseEstimate(
            estimated_pos=self.estimated_pos,
            uncertainty_radius=round(self.uncertainty_radius, 2),
            confident=self.uncertainty_radius < 0.8,
        )

    def inject_drift(self) -> None:
        """Simulate odometry/localization uncertainty spike."""
        self.degraded = True
        self.uncertainty_radius = 1.65
        offsets = [(0, 1), (1, 0), (0, -1), (-1, 0)]
        self.drift_offset = offsets[int(self.rng.integers(0, len(offsets)))]

    def recalibrate(self, true_pos: Coord, sensor_healthy: bool) -> bool:
        """
        Attempt landmark/wall-scan localization recovery.
        Requires healthy proximity sensors to match local geometry.
        """
        if not sensor_healthy:
            return False
        self.degraded = False
        self.drift_offset = (0, 0)
        self.estimated_pos = true_pos
        self.uncertainty_radius = 0.10
        return True
