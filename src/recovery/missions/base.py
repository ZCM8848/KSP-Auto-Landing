"""Pure-math mission contracts consumed by fleet orchestration (zero kRPC imports)."""

from __future__ import annotations

from typing import Protocol

from ..guidance.constraints import Vec3
from ..guidance.plan import Plan
from ..types import FlightState

__all__ = [
    "MissionCommandProtocol",
    "MissionProtocol",
]


class MissionCommandProtocol(Protocol):
    """Minimal command surface required by :class:`~recovery.fleet.FleetRunner`."""

    @property
    def phase(self) -> str: ...

    @property
    def throttle(self) -> float: ...

    @property
    def nose(self) -> Vec3: ...

    @property
    def legs(self) -> bool | None: ...

    @property
    def rcs(self) -> bool: ...

    @property
    def brakes(self) -> bool | None: ...

    @property
    def active_plan(self) -> Plan | None: ...

    @property
    def done(self) -> bool: ...

    @property
    def solver_error(self) -> str | None: ...

    @property
    def center_engine_only(self) -> bool: ...


class MissionProtocol(Protocol):
    """Lifecycle protocol implemented by mission orchestrators."""

    @property
    def phase(self) -> str: ...

    def start(self, initial_state: FlightState) -> None: ...

    def step(self, state: FlightState, *, dt: float | None = None) -> MissionCommandProtocol: ...

    def close(self) -> None: ...
