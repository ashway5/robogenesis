"""
Autonomous Recovery Manager (Module D).
Executes multi-step diagnostic & recovery procedures for detected faults.
Never falsely claims recovery if a fault is permanent or unsolvable.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from neuropath_ai.config import FaultType
from neuropath_ai.intelligence.failure_detector import FaultEvent
from neuropath_ai.robot.localization import LocalizationModule
from neuropath_ai.robot.sensors import SimulatedSensors
from neuropath_ai.robot.virtual_robot import VirtualRobot


@dataclass
class RecoveryResult:
    """Outcome of a recovery cycle."""
    in_progress: bool
    recovered: bool
    unrecoverable: bool
    requires_replan: bool
    message: str


class RecoveryManager:
    """Coordinates staged recovery routines and tracks real success rates."""

    def __init__(self, max_attempts: int = 3, recovery_energy_cost: float = 1.2) -> None:
        self.max_attempts = max_attempts
        self.recovery_energy_cost = recovery_energy_cost

        self.attempts: int = 0
        self.successes: int = 0
        self.failures: int = 0

        self._active_fault: Optional[FaultEvent] = None
        self._diagnostic_ticks_remaining: int = 0
        self._attempt_count_for_current: int = 0

    def reset(self) -> None:
        self.attempts = 0
        self.successes = 0
        self.failures = 0
        self._active_fault = None
        self._diagnostic_ticks_remaining = 0
        self._attempt_count_for_current = 0

    @property
    def is_recovering(self) -> bool:
        return self._active_fault is not None

    def success_rate_percent(self) -> Optional[float]:
        if self.attempts == 0:
            return None
        return round((self.successes / self.attempts) * 100.0, 1)

    def start_or_step_recovery(
        self,
        fault: Optional[FaultEvent],
        robot: VirtualRobot,
        sensors: SimulatedSensors,
        localization: LocalizationModule,
    ) -> RecoveryResult:
        """
        Begin recovery for `fault` or advance an in-progress recovery sequence.
        """
        if self._active_fault is None:
            if fault is None:
                return RecoveryResult(
                    in_progress=False,
                    recovered=True,
                    unrecoverable=False,
                    requires_replan=False,
                    message="All subsystems nominal.",
                )
            self._active_fault = fault
            self._attempt_count_for_current = 1
            self.attempts += 1

            # Immediate fatal check: 0 battery cannot be recovered
            if robot.battery <= 0.0:
                self.failures += 1
                self._active_fault = None
                return RecoveryResult(
                    in_progress=False,
                    recovered=False,
                    unrecoverable=True,
                    requires_replan=False,
                    message="Recovery impossible: battery depleted.",
                )

            # Sensor/localization/movement faults run a brief visible diagnostic phase
            if fault.fault_type in (
                FaultType.SENSOR_FAILURE,
                FaultType.LOCALIZATION_UNCERTAINTY,
                FaultType.MOVEMENT_FAILURE,
            ):
                self._diagnostic_ticks_remaining = 1
                robot.consume_energy(self.recovery_energy_cost * 0.5)
                return RecoveryResult(
                    in_progress=True,
                    recovered=False,
                    unrecoverable=False,
                    requires_replan=False,
                    message=f"Diagnosing {fault.subsystem}: isolating {fault.fault_type.value}...",
                )

            # Path blocked / unexpected obstacle resolves via immediate replanning
            self.successes += 1
            self._active_fault = None
            return RecoveryResult(
                in_progress=False,
                recovered=True,
                unrecoverable=False,
                requires_replan=True,
                message=f"Obstacle isolated at {fault.pos}; triggering immediate route replan.",
            )

        # Advance active diagnostic recovery
        active = self._active_fault
        if self._diagnostic_ticks_remaining > 0:
            self._diagnostic_ticks_remaining -= 1
            robot.consume_energy(self.recovery_energy_cost * 0.5)
            return RecoveryResult(
                in_progress=True,
                recovered=False,
                unrecoverable=False,
                requires_replan=False,
                message=f"Executing recovery protocol for {active.subsystem}...",
            )

        # Execute final repair check
        if active.fault_type == FaultType.SENSOR_FAILURE:
            ok = sensors.repair()
            if ok:
                self.successes += 1
                self._active_fault = None
                return RecoveryResult(
                    in_progress=False,
                    recovered=True,
                    unrecoverable=False,
                    requires_replan=True,
                    message="Sensor array recalibrated and validated. Resuming autonomous scan.",
                )
            return self._handle_failed_repair(active, "Permanent LiDAR hardware fault: sensor cannot be restored.")

        if active.fault_type == FaultType.LOCALIZATION_UNCERTAINTY:
            ok = localization.recalibrate(robot.pos, sensor_healthy=sensors.healthy)
            if ok:
                self.successes += 1
                self._active_fault = None
                return RecoveryResult(
                    in_progress=False,
                    recovered=True,
                    unrecoverable=False,
                    requires_replan=True,
                    message="Localization re-anchored via scan-matching landmark alignment.",
                )
            return self._handle_failed_repair(active, "Localization recovery blocked: healthy sensors unavailable.")

        if active.fault_type == FaultType.MOVEMENT_FAILURE:
            ok = robot.clear_movement_fault()
            if ok:
                self.successes += 1
                self._active_fault = None
                return RecoveryResult(
                    in_progress=False,
                    recovered=True,
                    unrecoverable=False,
                    requires_replan=True,
                    message="Drive actuators unstuck via reverse torque pulse. Recomputing path.",
                )
            return self._handle_failed_repair(active, "Permanent drive actuator failure: robot immobilized.")

        self._active_fault = None
        return RecoveryResult(
            in_progress=False,
            recovered=True,
            unrecoverable=False,
            requires_replan=True,
            message="Recovery step complete.",
        )

    def _handle_failed_repair(self, fault: FaultEvent, reason: str) -> RecoveryResult:
        if self._attempt_count_for_current < self.max_attempts:
            self._attempt_count_for_current += 1
            self._diagnostic_ticks_remaining = 1
            return RecoveryResult(
                in_progress=True,
                recovered=False,
                unrecoverable=False,
                requires_replan=False,
                message=f"Retry {self._attempt_count_for_current}/{self.max_attempts} on {fault.subsystem}...",
            )
        self.failures += 1
        self._active_fault = None
        return RecoveryResult(
            in_progress=False,
            recovered=False,
            unrecoverable=True,
            requires_replan=False,
            message=reason,
        )
