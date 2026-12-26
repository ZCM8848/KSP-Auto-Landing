"""Closed-loop control, estimation, propulsion clustering, and ignition logic."""

from .estimation import Correction, DisturbanceObserver, PlantModel, TerminalCorrector
from .ignition import (
    RelightConfig,
    RelightDecision,
    compute_braking_floor_accel,
    compute_descent_funnel,
    evaluate_coast_relight,
)
from .propulsion import ClusterPolicyConfig, EngineClusterPolicy
from .terminal import (
    PolynomialConfig,
    PolynomialTerminalGuidance,
    TerminalTouchdownController,
)
from .tracking import (
    HoverController,
    PlanTrackingController,
    available_thrust_of,
    clamp_angle_to_ref,
    coast_aero_nose,
)
from .tuning import (
    LandingTuning,
    LandingTuningConfig,
    compute_center_engine_terminal_flare,
    compute_landing_gate,
    derive_landing_tuning,
)

__all__ = [
    "ClusterPolicyConfig",
    "Correction",
    "DisturbanceObserver",
    "EngineClusterPolicy",
    "HoverController",
    "LandingTuning",
    "LandingTuningConfig",
    "PlanTrackingController",
    "PlantModel",
    "PolynomialConfig",
    "PolynomialTerminalGuidance",
    "RelightConfig",
    "RelightDecision",
    "TerminalCorrector",
    "TerminalTouchdownController",
    "available_thrust_of",
    "clamp_angle_to_ref",
    "coast_aero_nose",
    "compute_braking_floor_accel",
    "compute_center_engine_terminal_flare",
    "compute_descent_funnel",
    "compute_landing_gate",
    "derive_landing_tuning",
    "evaluate_coast_relight",
]
