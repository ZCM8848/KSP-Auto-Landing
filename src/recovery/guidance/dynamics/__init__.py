"""Physics models, virtual-control schedules, and forward trajectory propagation."""

from .aerodynamics import LiftDragModel, LiftTableModel
from .ballistics import (
    BallisticModel,
    ballistic_accel,
    density_at,
    predict_ballistic_apogee,
    predict_hoverslam_ignition,
    propagate_ballistic_for,
)
from .predictor import ControlledPredictor, ImpactResult, Trajectory
from .schedule import (
    BrakeToThrottle,
    ConstantThrottle,
    ControlSegment,
    FixedNose,
    NoseRule,
    RetrogradeNose,
    ThrottleRule,
    TowardTargetNose,
    Trigger,
    TriggerKind,
    UpNose,
    VirtualControl,
)

__all__ = [
    "BallisticModel",
    "BrakeToThrottle",
    "ConstantThrottle",
    "ControlSegment",
    "ControlledPredictor",
    "FixedNose",
    "ImpactResult",
    "LiftDragModel",
    "LiftTableModel",
    "NoseRule",
    "RetrogradeNose",
    "ThrottleRule",
    "TowardTargetNose",
    "Trajectory",
    "Trigger",
    "TriggerKind",
    "UpNose",
    "VirtualControl",
    "ballistic_accel",
    "density_at",
    "predict_ballistic_apogee",
    "predict_hoverslam_ignition",
    "propagate_ballistic_for",
]
