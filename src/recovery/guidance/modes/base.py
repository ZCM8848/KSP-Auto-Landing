"""Shared command and lifecycle contracts for reusable GNC flight modes."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol

from ..constraints import Vec3
from ..plan import Plan

__all__ = [
    "FlightMode",
    "ModeCommand",
    "ModeStatus",
]


class ModeStatus(StrEnum):
    """Execution status reported by a flight mode on each control tick."""

    RUNNING = "running"
    COMPLETE = "complete"
    ABORT = "abort"


@dataclass(frozen=True, slots=True)
class ModeCommand:
    """Raw (pre-CommandGuard) actuator & telemetry output from a flight mode."""

    status: ModeStatus
    throttle: float
    nose: Vec3
    engine_lit: bool
    tilt_limit_deg: float | None = None
    active_plan: Plan | None = None
    desired_position: Vec3 | None = None
    desired_velocity: Vec3 | None = None
    legs: bool | None = None
    brakes: bool | None = None
    center_engine_only: bool = False
    solver_error: str | None = None
    stage: str | None = None
    reason: str | None = None


class FlightMode(Protocol):
    """Lifecycle protocol implemented by composite GNC flight modes."""

    def close(self) -> None:
        """Release any background planner threads owned by the mode."""
