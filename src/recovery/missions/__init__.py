"""Pure-math mission orchestrators (zero kRPC imports).

Each module composes the mission-agnostic GNC building blocks from
:mod:`recovery.guidance` for one flight profile.
"""

from .base import MissionCommandProtocol, MissionProtocol
from .grasshopper import GrasshopperMission, MissionCommand
from .hop_sizing import (
    AscentMecoDecision,
    DerivedMissionParams,
    GrasshopperConfig,
    HopMode,
    HopPhase,
    derive_mission_params,
    evaluate_ascent_meco,
)

__all__ = [
    "AscentMecoDecision",
    "DerivedMissionParams",
    "GrasshopperConfig",
    "GrasshopperMission",
    "HopMode",
    "HopPhase",
    "MissionCommand",
    "MissionCommandProtocol",
    "MissionProtocol",
    "derive_mission_params",
    "evaluate_ascent_meco",
]
