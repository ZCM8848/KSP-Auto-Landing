"""Extensible multi-booster kRPC rocket recovery framework."""

from .clock import FramePacer, wait_initial_snapshot
from .fleet import (
    BoosterResult,
    BoosterTask,
    BoosterTickEvent,
    FleetRunner,
    FleetState,
    PhysicsBubbleGuard,
)
from .ksp import (
    AsyncDebugDrawer,
    BodyInfo,
    ConnectionManager,
    DebugLine,
    DebugMarker,
    DebugProxy,
    DebugTrajectory,
    FlightState,
    Quaternion,
    Situation,
    Vector3,
    VesselControls,
    VesselHandle,
)

__all__ = [
    "AsyncDebugDrawer",
    "BodyInfo",
    "BoosterResult",
    "BoosterTask",
    "BoosterTickEvent",
    "FleetRunner",
    "FleetState",
    "FramePacer",
    "wait_initial_snapshot",
    "ConnectionManager",
    "PhysicsBubbleGuard",
    "VesselHandle",
    "VesselControls",
    "DebugProxy",
    "DebugLine",
    "DebugMarker",
    "DebugTrajectory",
    "FlightState",
    "Situation",
    "Vector3",
    "Quaternion",
]
