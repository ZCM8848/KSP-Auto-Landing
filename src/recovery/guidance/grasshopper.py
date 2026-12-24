"""Pure adaptive VTVL Grasshopper hop mission guidance and state machine.

Coordinates a complete, constraint-compliant vertical takeoff, lateral divert,
optional stabilized hover or ballistic coast + single relight, powered descent
to a matched terminal alignment gate, and soft vertical touchdown using the
framework's :class:`~recovery.guidance.gfold.GfoldSolver` /
:class:`~recovery.guidance.gfold.GfoldPlanner` and
:class:`~recovery.guidance.constraints.CommandGuard`.

All dimensional thresholds, control gains, tilt margins, MECO targets, and
relight gates are derived analytically from :class:`VehicleCapabilities`,
:class:`~recovery.specs.BodySpec`, and :class:`~recovery.specs.DragSpec` so
the exact same mission configuration adapts cleanly across arbitrary rockets
(hover-capable boosters, high-TWR hoverslam stages, and low-gravity landers).

Zero kRPC imports — the exact same mission controller runs inside offline
nonlinear simulations and live KSP flights.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import StrEnum

import numpy as np

from ..specs import BodySpec, DragSpec
from ..types import FlightState, Vector3
from .constraints import (
    CommandGuard,
    FlightEnvelope,
    GuardedCommand,
    PropulsionConstraints,
    Vec3,
    VehicleCapabilities,
    _clamp_to_cone,
    allocate_accel,
    tilt_angle_deg,
)
from .gfold import GfoldConfig, GfoldPlanner, GfoldSolver
from .plan import Plan, TerminalTarget

_UP = np.array([0.0, 0.0, 1.0], dtype=float)


class HopMode(StrEnum):
    """Propulsion profile for the VTVL hop."""

    CONTINUOUS = "continuous"
    """Single continuous burn (0 restarts): Grasshopper / Zhuque-3 style."""

    COAST_RELIGHT = "coast_relight"
    """Boost → MECO → ballistic coast → single relight → powered descent."""


class HopPhase(StrEnum):
    """Mission phases for :class:`GrasshopperMission`."""

    PRELAUNCH = "prelaunch"
    PAD_CLEAR = "pad_clear"
    ASCENT_DIVERT = "ascent_divert"
    COAST = "coast"
    APEX_HOVER = "apex_hover"
    POWERED_DESCENT = "powered_descent"
    TERMINAL_TOUCHDOWN = "terminal_touchdown"
    SETTLE = "settle"
    COMPLETE = "complete"
    ABORT = "abort"


@dataclass(frozen=True)
class GrasshopperConfig:
    """Mission goals, constraints, and dimensionless adaptive policy knobs.

    Vehicle-dependent scales (gains, pad-clear height/throttle, terminal gate,
    flare height, tilt margin, MECO target, and relight trigger) are derived
    automatically from live telemetry and planetary specs.
    """

    # Mission goals
    mode: HopMode = HopMode.CONTINUOUS
    hop_altitude: float = 350.0
    """Target apex height above pad CoM (m)."""

    divert_xy: tuple[float, float] = (100.0, 0.0)
    """Lateral divert target in the target frame (m) before returning to pad."""

    hover_duration: float = 3.0
    """Duration to stabilize at the divert apex in ``CONTINUOUS`` mode (s)."""

    # Engineering constraints
    propulsion: PropulsionConstraints = field(default_factory=PropulsionConstraints)
    envelope: FlightEnvelope = field(default_factory=FlightEnvelope)

    # Dimensionless policy ratios
    throttle_margin: float = 0.05
    """Throttle safety margin reserved for closed-loop tracking & aero/altitude loss."""

    liftoff_twr: float = 1.35
    """Target initial thrust-to-weight ratio during pad clearance."""

    pad_clear_lengths: float = 2.0
    """Vertical clearance above pad before tilting, in vehicle lengths."""

    damping_ratio: float = 0.90
    """Closed-loop damping ratio for pole-placed tracking/hover controllers."""

    bandwidth_separation: float = 4.5
    """Ratio of actuator response bandwidth to outer-loop position bandwidth."""

    feedback_authority_fraction: float = 0.45
    """Fraction of net acceleration authority reserved for tracking feedback."""

    terminal_decel_fraction: float = 0.25
    """Fraction of vertical braking authority / g used in terminal flare."""

    braking_safety_factor: float = 0.78
    """Conservative fraction of planned braking accel used by emergency relight."""

    glide_slope_relight_fraction: float = 0.80
    """Fraction of glide-slope cone boundary triggering early lateral relight."""

    relight_throttle_fraction: float = 0.55
    """Normalized optimal-plan ignition throttle threshold for hover-capable relight."""

    # Actuator / solver timings
    gear_deploy_lead_time: float = 4.0
    """Estimated time-to-touchdown at which landing legs begin deploying (s)."""

    touchdown_debounce_s: float = 0.15
    """Continuous ground-contact duration before engine cutoff (hover-capable, s)."""

    settle_duration: float = 1.5
    """Hold upright at zero throttle after touchdown before ``COMPLETE`` (s)."""

    replan_period: float = 0.25
    """MPC background replanning interval (s)."""

    n_steps: int = 30
    """Number of G-FOLD discretization intervals per horizon."""

    # Optional vehicle metadata / explicit overrides
    vessel_length: float | None = None
    """Optional overall vehicle length (m); inferred from pad CoM height if omitted."""

    autopilot_smoothing_s: float | None = None
    """Optional server-side autopilot smoothing time (s); derived from torque/MOI if omitted."""

    powered_pitch_torque_nm: float | None = None
    """Optional analytical powered pitch/yaw torque (N·m) used when on-pad telemetry reports 0."""

    pad_clear_height: float | None = None
    """Optional explicit vertical pad-clearance height override (m)."""

    terminal_handoff_alt: float | None = None
    """Optional explicit terminal alignment gate altitude override (m)."""

    def __post_init__(self) -> None:
        if self.hop_altitude <= 20.0:
            raise ValueError(f"hop_altitude must be > 20 m, got {self.hop_altitude}")
        if self.hover_duration < 0.0:
            raise ValueError(f"hover_duration must be >= 0, got {self.hover_duration}")
        if self.replan_period <= 0.0:
            raise ValueError(f"replan_period must be positive, got {self.replan_period}")
        if self.liftoff_twr <= 1.0:
            raise ValueError(f"liftoff_twr must be > 1.0, got {self.liftoff_twr}")
        if self.pad_clear_lengths <= 0.0:
            raise ValueError(
                f"pad_clear_lengths must be positive, got {self.pad_clear_lengths}"
            )
        if self.damping_ratio <= 0.0:
            raise ValueError(f"damping_ratio must be positive, got {self.damping_ratio}")
        if self.bandwidth_separation <= 1.0:
            raise ValueError(
                f"bandwidth_separation must be > 1.0, got {self.bandwidth_separation}"
            )
        if not 0.05 <= self.feedback_authority_fraction <= 1.0:
            raise ValueError(
                "feedback_authority_fraction must be in [0.05, 1.0], got "
                f"{self.feedback_authority_fraction}"
            )
        if not 0.05 <= self.braking_safety_factor <= 1.0:
            raise ValueError(
                "braking_safety_factor must be in [0.05, 1.0], got "
                f"{self.braking_safety_factor}"
            )
        if self.terminal_handoff_alt is not None and self.terminal_handoff_alt <= 1.0:
            raise ValueError(
                f"terminal_handoff_alt must be > 1.0 m, got {self.terminal_handoff_alt}"
            )
        if self.pad_clear_height is not None and self.pad_clear_height <= 0.0:
            raise ValueError(
                f"pad_clear_height must be positive, got {self.pad_clear_height}"
            )
        if self.vessel_length is not None and self.vessel_length <= 0.0:
            raise ValueError(f"vessel_length must be positive, got {self.vessel_length}")


@dataclass(frozen=True)
class DerivedMissionParams:
    """All dimensional control/sizing parameters derived from vehicle physics."""

    capabilities: VehicleCapabilities
    vessel_length: float
    pad_clear_height: float
    pad_clear_throttle: float
    cmd_max_tilt_deg: float
    plan_max_tilt_deg: float
    h_gate: float
    v_gate: float
    a_term: float
    h_flare: float
    t_term_est: float
    replan_min_tgo: float
    kp_xy: float
    kd_xy: float
    kp_z: float
    kd_z: float
    max_fb_xy: float
    max_fb_z: float
    hover_kp_xy: float
    hover_kd_xy: float
    hover_kp_z: float
    hover_kd_z: float
    terminal_kz: float
    terminal_kp_xy: float
    terminal_kd_xy: float
    terminal_entry_tilt_deg: float
    meco_target: TerminalTarget | None
    meco_h_agl: float
    meco_t_up: float


@dataclass(frozen=True)
class MissionCommand:
    """One control-tick command returned by :meth:`GrasshopperMission.step`."""

    phase: HopPhase
    throttle: float
    nose: Vec3
    legs: bool | None
    rcs: bool
    engine_lit: bool
    active_plan: Plan | None
    guarded: GuardedCommand
    done: bool
    desired_position: Vec3 | None = None
    desired_velocity: Vec3 | None = None
    restarts_used: int = 0
    solver_error: str | None = None
    brakes: bool | None = None


def _available_thrust(state: FlightState) -> float:
    return float(
        state.available_thrust if state.available_thrust > 0.0 else state.max_thrust
    )


def _density_at(drag: DragSpec | None, position: np.ndarray) -> float:
    if drag is None or drag.cd_area is None or drag.cd_area <= 0.0:
        return 0.0
    center = np.asarray(drag.body_center, dtype=float)
    alt = float(np.linalg.norm(position - center)) - float(drag.sea_level_radius)
    alts = drag.density_alts
    vals = drag.density_vals
    if len(alts) == 0 or alt > float(alts[-1]):
        return 0.0
    if alt <= float(alts[0]):
        return float(vals[0])
    return float(np.interp(alt, alts, vals))


def _ballistic_accel(
    body: BodySpec,
    drag: DragSpec | None,
    r: np.ndarray,
    v: np.ndarray,
    mass: float,
) -> np.ndarray:
    center = np.asarray(body.body_center, dtype=float)
    omega = np.asarray(body.omega, dtype=float)
    d = r - center
    dist = float(np.linalg.norm(d))
    grav: np.ndarray = -float(body.mu) * d / max(dist * dist * dist, 1.0)
    rot: np.ndarray = -2.0 * np.cross(omega, v) - np.cross(omega, np.cross(omega, d))
    rho = _density_at(drag, r)
    if rho > 0.0 and drag is not None and drag.cd_area is not None and mass > 0.0:
        spd = float(np.linalg.norm(v))
        if spd > 1e-6:
            drag_a = -0.5 * rho * float(drag.cd_area) * spd * v / mass
            out_drag: np.ndarray = grav + rot + drag_a
            return out_drag
    out: np.ndarray = grav + rot
    return out


def propagate_ballistic_for(
    body: BodySpec,
    drag: DragSpec | None,
    r0: np.ndarray,
    v0: np.ndarray,
    mass: float,
    duration: float,
    *,
    dt: float = 0.05,
) -> tuple[np.ndarray, np.ndarray]:
    """Propagate an unpowered ballistic state forward by *duration* seconds (RK4)."""
    r = np.asarray(r0, dtype=float).copy()
    v = np.asarray(v0, dtype=float).copy()
    rem = float(duration)
    if rem <= 0.0:
        return r, v
    m = max(float(mass), 1.0)
    step_nom = max(float(dt), 1e-3)
    while rem > 1e-9:
        h = min(step_nom, rem)
        a1 = _ballistic_accel(body, drag, r, v, m)
        p2, v2 = r + 0.5 * h * v, v + 0.5 * h * a1
        a2 = _ballistic_accel(body, drag, p2, v2, m)
        p3, v3 = r + 0.5 * h * v2, v + 0.5 * h * a2
        a3 = _ballistic_accel(body, drag, p3, v3, m)
        p4, v4 = r + h * v3, v + h * a3
        a4 = _ballistic_accel(body, drag, p4, v4, m)
        r = r + (h / 6.0) * (v + 2.0 * v2 + 2.0 * v3 + v4)
        v = v + (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
        rem -= h
    return r, v


def predict_ballistic_apogee(
    body: BodySpec,
    drag: DragSpec | None,
    r0: np.ndarray,
    v0: np.ndarray,
    mass: float,
    pad_z: float,
    *,
    dt: float = 0.1,
    max_time: float = 180.0,
) -> tuple[float, np.ndarray, float]:
    """Predict ``(apogee_agl, apogee_xy, t_to_apogee)`` from an unpowered state."""
    r = np.asarray(r0, dtype=float).copy()
    v = np.asarray(v0, dtype=float).copy()
    if float(v[2]) <= 0.0:
        return max(float(r[2]) - float(pad_z), 0.0), r[:2].copy(), 0.0
    m = max(float(mass), 1.0)
    h = max(float(dt), 1e-2)
    t = 0.0
    while t < max_time:
        a1 = _ballistic_accel(body, drag, r, v, m)
        p2, v2 = r + 0.5 * h * v, v + 0.5 * h * a1
        a2 = _ballistic_accel(body, drag, p2, v2, m)
        p3, v3 = r + 0.5 * h * v2, v + 0.5 * h * a2
        a3 = _ballistic_accel(body, drag, p3, v3, m)
        p4, v4 = r + h * v3, v + h * a3
        a4 = _ballistic_accel(body, drag, p4, v4, m)
        r_next = r + (h / 6.0) * (v + 2.0 * v2 + 2.0 * v3 + v4)
        v_next = v + (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
        if float(v_next[2]) <= 0.0:
            denom = float(v[2] - v_next[2])
            frac = float(v[2]) / denom if denom > 1e-9 else 0.0
            frac = min(max(frac, 0.0), 1.0)
            r_cross = r + frac * (r_next - r)
            return (
                max(float(r_cross[2]) - float(pad_z), 0.0),
                r_cross[:2].copy(),
                t + frac * h,
            )
        r, v = r_next, v_next
        t += h
    return max(float(r[2]) - float(pad_z), 0.0), r[:2].copy(), t


def _coast_aero_nose(vel: np.ndarray, *, max_tilt_deg: float) -> Vec3:
    """Compute a zero-AoA aerodynamic attitude clamped inside *max_tilt_deg*.

    Holds prograde while ascending and retrograde while descending so top
    grid fins stabilize at near-zero angle of attack. Blends on vertical speed
    ``|vz|`` so point-to-point hops with nonzero horizontal coast velocity stay
    upright across apogee instead of snapping between prograde and retrograde.
    """
    speed = float(np.linalg.norm(vel))
    vz = float(vel[2])
    abs_vz = abs(vz)
    if speed <= 1e-6 or abs_vz <= 15.0:
        return (0.0, 0.0, 1.0)
    u = (vel / speed) if vz > 0.0 else (-vel / speed)
    if abs_vz < 65.0:
        alpha = (abs_vz - 15.0) / 50.0
        u = (1.0 - alpha) * _UP + alpha * u
    clamped, _ = _clamp_to_cone(u, max_tilt_deg)
    return (float(clamped[0]), float(clamped[1]), float(clamped[2]))


def _predict_hoverslam_ignition(
    body: BodySpec,
    drag: DragSpec | None,
    r0: np.ndarray,
    v0: np.ndarray,
    mass: float,
    *,
    pad_z: float,
    h_gate: float,
    v_gate: float,
    a_nom_brake: float,
    dt: float = 0.1,
    max_time: float = 120.0,
) -> tuple[float, np.ndarray, np.ndarray] | None:
    """Propagate ballistically to find the first hoverslam ignition crossing."""
    r = np.asarray(r0, dtype=float).copy()
    v = np.asarray(v0, dtype=float).copy()
    m = max(float(mass), 1.0)
    h = max(float(dt), 1e-2)
    t = 0.0
    while t < max_time:
        a1 = _ballistic_accel(body, drag, r, v, m)
        p2, v2 = r + 0.5 * h * v, v + 0.5 * h * a1
        a2 = _ballistic_accel(body, drag, p2, v2, m)
        p3, v3 = r + 0.5 * h * v2, v + 0.5 * h * a2
        a3 = _ballistic_accel(body, drag, p3, v3, m)
        p4, v4 = r + h * v3, v + h * a3
        a4 = _ballistic_accel(body, drag, p4, v4, m)
        r = r + (h / 6.0) * (v + 2.0 * v2 + 2.0 * v3 + v4)
        v = v + (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
        t += h
        h_cur = float(r[2]) - float(pad_z)
        if h_cur <= h_gate:
            return None
        if float(v[2]) < 0.0:
            v_dn = -float(v[2])
            if v_dn * v_dn - v_gate * v_gate >= 2.0 * a_nom_brake * (h_cur - h_gate):
                return t, r, v
    return None


def _compute_gate_params(
    caps: VehicleCapabilities, cfg: GrasshopperConfig
) -> tuple[float, float, float, float, float]:
    """Derive ``(a_term, h_flare, v_gate, h_gate, t_term_est)`` from live physics."""
    v_td = float(cfg.envelope.touchdown_speed)
    if caps.can_hover:
        a_term = max(
            min(0.30 * caps.a_brake_plan, 0.25 * caps.gravity),
            0.12 * caps.gravity,
        )
        t_flare = max(2.0 * caps.tau_att, 2.5 * caps.tau_thr, 2.5)
        h_flare = v_td * t_flare
        t_decel = max(3.5 * caps.tau_att, 3.5)
        v_gate = v_td + a_term * t_decel
        h_gate = h_flare + (v_gate * v_gate - v_td * v_td) / (2.0 * a_term)
    else:
        a_up_min = max(caps.a_min_plan - caps.gravity, 0.0)
        a_term = a_up_min + 0.35 * max(caps.a_brake_plan - a_up_min, 0.1 * caps.gravity)
        h_flare = 0.0
        t_decel = max(2.5 * caps.tau_att, 1.5)
        v_gate = v_td + a_term * t_decel
        h_gate = (v_gate * v_gate - v_td * v_td) / (2.0 * a_term)

    if cfg.terminal_handoff_alt is not None:
        h_gate = max(float(cfg.terminal_handoff_alt), h_flare + 1.0)
        v_gate = math.sqrt(v_td * v_td + 2.0 * a_term * max(h_gate - h_flare, 0.0))

    max_h_gate = 0.25 * float(cfg.hop_altitude)
    if h_gate > max_h_gate:
        h_gate = max_h_gate
        h_flare = min(h_flare, 0.5 * h_gate)
        v_gate = math.sqrt(v_td * v_td + 2.0 * a_term * max(h_gate - h_flare, 0.0))

    t_term_est = (v_gate - v_td) / max(a_term, 0.1) + h_flare / max(v_td, 0.1)
    return a_term, h_flare, v_gate, h_gate, t_term_est


def _solve_vz_for_apogee(
    body: BodySpec,
    drag: DragSpec | None,
    *,
    pad_z: float,
    h_meco: float,
    target_alt: float,
    mass: float,
    gravity: float,
) -> tuple[float, float]:
    """Bisect for the vertical MECO speed whose ballistic coast reaches *target_alt*."""
    dh = max(float(target_alt) - float(h_meco), 0.0)
    if dh <= 0.1:
        return 0.0, 0.0
    lo = 0.0
    hi = math.sqrt(2.0 * gravity * dh) * 1.8 + 5.0
    r_m = np.array([0.0, 0.0, float(pad_z) + float(h_meco)], dtype=float)
    t_up = 0.0
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        v_m = np.array([0.0, 0.0, mid], dtype=float)
        ap_agl, _, t_ap = predict_ballistic_apogee(
            body, drag, r_m, v_m, mass, pad_z, dt=0.1
        )
        t_up = t_ap
        if ap_agl < target_alt:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi), t_up


def _compute_meco_target(
    body: BodySpec,
    drag: DragSpec | None,
    *,
    caps: VehicleCapabilities,
    cfg: GrasshopperConfig,
    pad_z: float,
    pad_clear_height: float,
    pad_clear_throttle: float,
    h_gate: float,
    launch_pos: np.ndarray | None = None,
) -> tuple[TerminalTarget, float, float]:
    """Compute the ballistic-apex MECO target for ``COAST_RELIGHT`` ascent."""
    g = caps.gravity
    a_up = max(0.80 * caps.a_brake_plan, 0.25 * g)
    lp = (
        np.array([0.0, 0.0, pad_z], dtype=float)
        if launch_pos is None
        else np.asarray(launch_pos, dtype=float)
    )
    launch_xy = lp[:2]
    launch_h_agl = max(float(lp[2]) - pad_z, 0.0)
    dist_launch = float(np.linalg.norm(launch_xy))

    h_floor = launch_h_agl + pad_clear_height
    h_lo = h_floor + 0.15 * max(cfg.hop_altitude - h_floor, 1.0)
    h_hi = 0.82 * cfg.hop_altitude
    h_meco = min(max(cfg.hop_altitude * g / (g + a_up), h_lo), min(0.78 * cfg.hop_altitude, h_hi))

    dx, dy = float(cfg.divert_xy[0]), float(cfg.divert_xy[1])
    dest_xy = np.array([dx, dy], dtype=float)
    dist_xy = float(np.linalg.norm(dest_xy - launch_xy))

    a_clear_net = max(pad_clear_throttle * caps.available_thrust / caps.mass - g, 0.1 * g)
    v_clr = math.sqrt(2.0 * a_clear_net * pad_clear_height)
    a_l = max(0.80 * caps.a_lat_plan, 0.1 * g)
    t_lat_est = 2.0 * math.sqrt(dist_xy / a_l) if (dist_launch <= 1.0 and dist_xy > 0.0) else 0.0

    def evaluate(h_m: float) -> tuple[float, float, float]:
        vz_m, t_up = _solve_vz_for_apogee(
            body,
            drag,
            pad_z=pad_z,
            h_meco=h_m,
            target_alt=cfg.hop_altitude,
            mass=caps.mass,
            gravity=g,
        )
        t_boost = max(
            (vz_m - v_clr) / a_up,
            2.0 * max(h_m - h_floor, 0.0) / max(vz_m + v_clr, 1.0),
            0.5,
        )
        return vz_m, t_up, t_boost

    vz_meco, t_up, t_boost = evaluate(h_meco)
    a_climb_ref = max(caps.a_brake_plan, 0.25 * g)
    for _ in range(12):
        h_accel_need = 1.35 * (vz_meco * vz_meco) / (2.0 * a_climb_ref)
        need_higher = (h_meco - h_floor) < h_accel_need or (
            dist_launch <= 1.0
            and dist_xy > 0.0
            and h_meco < 0.85 * cfg.hop_altitude
            and t_boost < 0.85 * t_lat_est
        )
        if not need_higher or h_meco >= h_hi - 0.5:
            break
        h_meco = min(h_meco + max(0.03 * cfg.hop_altitude, 4.0), h_hi)
        vz_meco, t_up, t_boost = evaluate(h_meco)

    if dist_launch <= 1.0:
        # Return-to-pad: zero horizontal drift at MECO so the ballistic coast
        # rises and falls cleanly over the divert target.
        target = TerminalTarget(
            position=(dx, dy, pad_z + h_meco),
            velocity=(0.0, 0.0, float(vz_meco)),
        )
        return target, float(h_meco), float(t_up)

    # Point-to-point: solve coast horizontal velocity via 2-iteration ballistic
    # shooting to absorb Coriolis drift and atmospheric drag.
    delta_xy = dest_xy - launch_xy
    a_br_est = max(0.85 * caps.a_brake_plan, 0.25 * g)
    dh_total = max(cfg.hop_altitude - h_gate, 1.0)
    dh_dn = dh_total * a_br_est / (g + a_br_est)
    t_dn_est = math.sqrt(2.0 * dh_dn / g)
    t_coast_est = t_up + t_dn_est
    v_ig_est = g * t_dn_est
    t_burn_est = max(v_ig_est / a_br_est, 1.0)

    v_h_max = min(
        0.35 * caps.a_lat_plan * t_boost,
        0.35 * caps.a_lat_plan * t_burn_est,
        max(vz_meco, 30.0) * math.tan(math.radians(0.65 * caps.plan_max_tilt_deg)),
    )
    t_eff = max(0.5 * t_boost + t_coast_est + 0.35 * t_burn_est, 1.0)

    def _clamp_vxy(v: np.ndarray) -> np.ndarray:
        norm = float(np.linalg.norm(v))
        if norm > v_h_max and norm > 1e-9:
            return v * (v_h_max / norm)
        return v

    v_xy = _clamp_vxy(delta_xy / t_eff)
    r_meco_xy = launch_xy + 0.5 * v_xy * t_boost
    for _ in range(2):
        r0 = np.array([r_meco_xy[0], r_meco_xy[1], pad_z + h_meco], dtype=float)
        v0 = np.array([v_xy[0], v_xy[1], vz_meco], dtype=float)
        r_end, v_end = propagate_ballistic_for(
            body, drag, r0, v0, caps.mass, t_coast_est, dt=0.2
        )
        r_pred_xy = r_end[:2] + 0.35 * v_end[:2] * t_burn_est
        err_xy = dest_xy - r_pred_xy
        v_xy = _clamp_vxy(v_xy + err_xy / t_eff)
        r_meco_xy = launch_xy + 0.5 * v_xy * t_boost

    target = TerminalTarget(
        position=(float(r_meco_xy[0]), float(r_meco_xy[1]), pad_z + h_meco),
        velocity=(float(v_xy[0]), float(v_xy[1]), float(vz_meco)),
    )
    return target, float(h_meco), float(t_up)


def _derive_mission_params(
    body: BodySpec,
    drag: DragSpec | None,
    state: FlightState,
    cfg: GrasshopperConfig,
    *,
    pad_z: float,
    launch_pos: np.ndarray | None = None,
    include_meco: bool = True,
) -> DerivedMissionParams:
    caps = VehicleCapabilities.from_state(
        body,
        state,
        cfg.propulsion,
        cfg.envelope,
        throttle_margin=cfg.throttle_margin,
        autopilot_smoothing_s=cfg.autopilot_smoothing_s,
        powered_pitch_torque_nm=cfg.powered_pitch_torque_nm,
    )
    vessel_length = (
        max(float(cfg.vessel_length), 1.0)
        if cfg.vessel_length is not None
        else max(2.0 * max(pad_z, 1.0), 2.0)
    )
    pad_clear_raw = (
        float(cfg.pad_clear_height)
        if cfg.pad_clear_height is not None
        else cfg.pad_clear_lengths * vessel_length
    )
    pad_clear_height = min(max(pad_clear_raw, 1.0), 0.25 * cfg.hop_altitude)

    raw_clear_thr = cfg.liftoff_twr * caps.gravity * caps.mass / caps.available_thrust
    pad_clear_throttle = min(
        max(raw_clear_thr, cfg.propulsion.min_throttle),
        cfg.propulsion.max_throttle,
    )

    a_term, h_flare, v_gate, h_gate, t_term_est = _compute_gate_params(caps, cfg)
    replan_min_tgo = max(3.0 * caps.tau_att, 2.0 * cfg.replan_period + 0.5)

    # Pole-placed outer-loop gains separated cleanly from actuator lag.
    zeta = cfg.damping_ratio
    wn_xy = min(
        1.0 / (cfg.bandwidth_separation * caps.tau_att),
        math.sqrt(2.0 * max(caps.a_lat_plan, 0.1 * caps.gravity) / max(vessel_length, 2.0)),
    )
    wn_z = 1.0 / (cfg.bandwidth_separation * max(caps.tau_thr, 0.12))

    kp_xy = wn_xy * wn_xy
    kd_xy = 2.0 * zeta * wn_xy
    kp_z = wn_z * wn_z
    kd_z = 2.0 * zeta * wn_z
    max_fb_xy = cfg.feedback_authority_fraction * max(caps.a_lat_plan, 0.1 * caps.gravity)
    max_fb_z = cfg.feedback_authority_fraction * max(
        caps.a_brake_max, caps.a_nom - caps.a_min, 0.2 * caps.gravity
    )

    h_wn_xy = 0.80 * wn_xy
    h_wn_z = 0.85 * wn_z
    t_wn_xy = 0.75 * wn_xy
    term_entry_tilt = min(
        caps.cmd_max_tilt_deg,
        max(2.5 * cfg.envelope.terminal_max_tilt_deg, cfg.envelope.terminal_max_tilt_deg + 2.0),
    )

    meco_target: TerminalTarget | None = None
    meco_h_agl = float(cfg.hop_altitude)
    meco_t_up = 0.0
    if include_meco and cfg.mode == HopMode.COAST_RELIGHT:
        meco_target, meco_h_agl, meco_t_up = _compute_meco_target(
            body,
            drag,
            caps=caps,
            cfg=cfg,
            pad_z=pad_z,
            pad_clear_height=pad_clear_height,
            pad_clear_throttle=pad_clear_throttle,
            h_gate=h_gate,
            launch_pos=launch_pos,
        )

    return DerivedMissionParams(
        capabilities=caps,
        vessel_length=vessel_length,
        pad_clear_height=pad_clear_height,
        pad_clear_throttle=pad_clear_throttle,
        cmd_max_tilt_deg=caps.cmd_max_tilt_deg,
        plan_max_tilt_deg=caps.plan_max_tilt_deg,
        h_gate=h_gate,
        v_gate=v_gate,
        a_term=a_term,
        h_flare=h_flare,
        t_term_est=t_term_est,
        replan_min_tgo=replan_min_tgo,
        kp_xy=kp_xy,
        kd_xy=kd_xy,
        kp_z=kp_z,
        kd_z=kd_z,
        max_fb_xy=max_fb_xy,
        max_fb_z=max_fb_z,
        hover_kp_xy=h_wn_xy * h_wn_xy,
        hover_kd_xy=2.0 * zeta * h_wn_xy,
        hover_kp_z=h_wn_z * h_wn_z,
        hover_kd_z=2.0 * zeta * h_wn_z,
        terminal_kz=2.0 * wn_z,
        terminal_kp_xy=t_wn_xy * t_wn_xy,
        terminal_kd_xy=2.0 * zeta * t_wn_xy,
        terminal_entry_tilt_deg=term_entry_tilt,
        meco_target=meco_target,
        meco_h_agl=meco_h_agl,
        meco_t_up=meco_t_up,
    )


class HoverController:
    """Damped PD position-hold controller honoring throttle & tilt limits."""

    def __init__(
        self,
        *,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        gravity: float,
        kp_xy: float,
        kd_xy: float,
        kp_z: float,
        kd_z: float,
        max_tilt_deg: float | None = None,
    ) -> None:
        self._prop = propulsion
        self._env = envelope
        self._g = float(gravity)
        self._kp_xy = float(kp_xy)
        self._kd_xy = float(kd_xy)
        self._kp_z = float(kp_z)
        self._kd_z = float(kd_z)
        self._max_tilt_deg = (
            float(max_tilt_deg) if max_tilt_deg is not None else envelope.plan_max_tilt_deg
        )

    def configure(
        self,
        *,
        gravity: float,
        kp_xy: float,
        kd_xy: float,
        kp_z: float,
        kd_z: float,
        max_tilt_deg: float,
    ) -> None:
        self._g = float(gravity)
        self._kp_xy = float(kp_xy)
        self._kd_xy = float(kd_xy)
        self._kp_z = float(kp_z)
        self._kd_z = float(kd_z)
        self._max_tilt_deg = float(max_tilt_deg)

    def compute(self, state: FlightState, target: np.ndarray) -> tuple[float, np.ndarray]:
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        err = np.asarray(target, dtype=float) - pos
        a_xy = self._kp_xy * err[:2] - self._kd_xy * vel[:2]
        a_z = self._g + self._kp_z * float(err[2]) - self._kd_z * float(vel[2])
        throttle, nose, _, _ = allocate_accel(
            np.array([a_xy[0], a_xy[1], a_z], dtype=float),
            mass=float(state.mass),
            available_thrust=_available_thrust(state),
            min_throttle=self._prop.min_throttle,
            max_throttle=self._prop.max_throttle,
            max_tilt_deg=self._max_tilt_deg,
        )
        return throttle, nose


class TerminalTouchdownController:
    """Final-metres vertical touchdown law with matched gate and tapered tilt."""

    def __init__(
        self,
        *,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        gravity: float,
        handoff_alt: float,
        decel: float,
        flare_alt: float,
        max_vz: float,
        kz: float,
        kp_xy: float,
        kd_xy: float,
        entry_tilt_deg: float,
    ) -> None:
        self._prop = propulsion
        self._env = envelope
        self._g = float(gravity)
        self._handoff_alt = float(handoff_alt)
        self._decel = float(decel)
        self._flare_alt = max(float(flare_alt), 0.0)
        self._max_vz = float(max_vz)
        self._kz = float(kz)
        self._kp_xy = float(kp_xy)
        self._kd_xy = float(kd_xy)
        self._entry_tilt_deg = min(float(entry_tilt_deg), envelope.max_tilt_deg)

    def configure(
        self,
        *,
        gravity: float,
        handoff_alt: float,
        decel: float,
        flare_alt: float,
        max_vz: float,
        kz: float,
        kp_xy: float,
        kd_xy: float,
        entry_tilt_deg: float,
    ) -> None:
        self._g = float(gravity)
        self._handoff_alt = float(handoff_alt)
        self._decel = float(decel)
        self._flare_alt = max(float(flare_alt), 0.0)
        self._max_vz = float(max_vz)
        self._kz = float(kz)
        self._kp_xy = float(kp_xy)
        self._kd_xy = float(kd_xy)
        self._entry_tilt_deg = min(float(entry_tilt_deg), self._env.max_tilt_deg)

    def tilt_limit_deg(self, h_agl: float) -> float:
        """Linearly taper tilt limit from ``entry_tilt_deg`` to ``terminal_max_tilt_deg``."""
        low_h = max(self._flare_alt, 0.25 * self._handoff_alt)
        high_h = max(self._handoff_alt, low_h + 1.0)
        frac = min(max((float(h_agl) - low_h) / (high_h - low_h), 0.0), 1.0)
        return self._env.terminal_max_tilt_deg + frac * (
            self._entry_tilt_deg - self._env.terminal_max_tilt_deg
        )

    def compute(
        self, state: FlightState, *, pad_position: np.ndarray, h_agl: float
    ) -> tuple[float, np.ndarray, float]:
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        h_eff = max(float(h_agl) - self._flare_alt, 0.0)
        v_prof = math.sqrt(
            self._env.touchdown_speed * self._env.touchdown_speed
            + 2.0 * self._decel * h_eff
        )
        v_target = -min(self._max_vz, v_prof)
        v_dn = max(-float(vel[2]), 0.0)
        if h_eff > 0.0 and v_prof < self._max_vz:
            a_req = max(v_dn * v_dn - self._env.touchdown_speed**2, 0.0) / max(
                2.0 * h_eff, 0.5
            )
            a_ff = max(self._decel, a_req)
        else:
            a_ff = 0.0
        a_z = self._g + a_ff + self._kz * (v_target - float(vel[2]))
        r_xy = pos[:2] - pad_position[:2]
        a_xy = -self._kp_xy * r_xy - self._kd_xy * vel[:2]
        limit_deg = self.tilt_limit_deg(h_agl)
        throttle, nose, _, _ = allocate_accel(
            np.array([a_xy[0], a_xy[1], a_z], dtype=float),
            mass=float(state.mass),
            available_thrust=_available_thrust(state),
            min_throttle=self._prop.min_throttle,
            max_throttle=self._prop.max_throttle,
            max_tilt_deg=limit_deg,
        )
        return throttle, nose, limit_deg


class GrasshopperMission:
    """State-machine orchestrator for a vehicle-adaptive VTVL Grasshopper hop.

    Call :meth:`start` once on the launchpad with the initial snapshot, then
    call :meth:`step` on every control tick until ``cmd.done`` is ``True``.
    Always call :meth:`close` (e.g. in a ``finally`` block) to stop background
    solver threads cleanly.
    """

    def __init__(
        self,
        body: BodySpec,
        drag: DragSpec | None,
        *,
        config: GrasshopperConfig | None = None,
        ascent_planner: GfoldPlanner | None = None,
        descent_planner: GfoldPlanner | None = None,
    ) -> None:
        self._body = body
        self._drag = drag
        self._config = config if config is not None else GrasshopperConfig()
        self._injected_ascent = ascent_planner
        self._injected_descent = descent_planner
        self._ascent: GfoldPlanner | None = ascent_planner
        self._descent: GfoldPlanner | None = descent_planner

        self._guard = CommandGuard(
            propulsion=self._config.propulsion,
            envelope=self._config.envelope,
        )
        self._hover: HoverController | None = None
        self._terminal: TerminalTouchdownController | None = None
        self._derived: DerivedMissionParams | None = None

        self._phase = HopPhase.PRELAUNCH
        self._launch_pos = np.zeros(3, dtype=float)
        self._standing_height = 0.0
        self._pad_pos = np.zeros(3, dtype=float)
        self._apex_target = TerminalTarget((0.0, 0.0, 0.0))
        self._ascent_target = TerminalTarget((0.0, 0.0, 0.0))
        self._gate_target = TerminalTarget((0.0, 0.0, 0.0))
        self._landing_target = TerminalTarget((0.0, 0.0, 0.0))
        self._active_plan: Plan | None = None
        self._prev_ut: float | None = None
        self._last_replan_ut: float = -1e9
        self._last_solve_s: float = 0.15
        self._hover_start_ut: float | None = None
        self._contact_start_ut: float | None = None
        self._settle_start_ut: float | None = None
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd: bool | None = True
        self._brakes_cmd = False
        self._started = False

    @property
    def config(self) -> GrasshopperConfig:
        return self._config

    @property
    def derived(self) -> DerivedMissionParams | None:
        return self._derived

    @property
    def phase(self) -> HopPhase:
        return self._phase

    @property
    def pad_position(self) -> np.ndarray:
        return self._pad_pos.copy()

    @property
    def apex_target(self) -> TerminalTarget:
        return self._apex_target

    @property
    def gate_target(self) -> TerminalTarget:
        return self._gate_target

    @property
    def landing_target(self) -> TerminalTarget:
        return self._landing_target

    @property
    def restarts_used(self) -> int:
        return self._restarts_used

    def _build_planners(
        self, plan_max_tilt_deg: float, *, can_hover: bool = True
    ) -> tuple[GfoldPlanner, GfoldPlanner]:
        env_plan = replace(
            self._config.envelope,
            plan_tilt_margin_deg=max(
                self._config.envelope.max_tilt_deg - plan_max_tilt_deg, 0.0
            ),
        )
        if self._injected_ascent is not None:
            ascent = self._injected_ascent
        else:
            asc_upright = (
                3 if (can_hover or self._config.mode == HopMode.CONTINUOUS) else 1
            )
            asc_cfg = GfoldConfig(
                n_steps=self._config.n_steps,
                propulsion=self._config.propulsion,
                envelope=env_plan,
                throttle_margin=self._config.throttle_margin,
                enforce_glide_slope=False,
                terminal_upright_nodes=asc_upright,
            )
            ascent = GfoldPlanner(
                GfoldSolver(self._body, self._drag, config=asc_cfg),
                name="gfold-ascent",
            )

        if self._injected_descent is not None:
            descent = self._injected_descent
        else:
            des_cfg = GfoldConfig(
                n_steps=self._config.n_steps,
                propulsion=self._config.propulsion,
                envelope=env_plan,
                throttle_margin=self._config.throttle_margin,
                enforce_glide_slope=True,
                terminal_upright_nodes=4,
            )
            descent = GfoldPlanner(
                GfoldSolver(self._body, self._drag, config=des_cfg),
                name="gfold-descent",
            )
        return ascent, descent

    def _apply_derived(self, derived: DerivedMissionParams) -> None:
        self._derived = derived
        pad_z = float(self._pad_pos[2])
        self._gate_target = TerminalTarget(
            position=(0.0, 0.0, pad_z + derived.h_gate),
            velocity=(0.0, 0.0, -derived.v_gate),
        )
        if self._hover is None:
            self._hover = HoverController(
                propulsion=self._config.propulsion,
                envelope=self._config.envelope,
                gravity=derived.capabilities.gravity,
                kp_xy=derived.hover_kp_xy,
                kd_xy=derived.hover_kd_xy,
                kp_z=derived.hover_kp_z,
                kd_z=derived.hover_kd_z,
                max_tilt_deg=derived.plan_max_tilt_deg,
            )
        else:
            self._hover.configure(
                gravity=derived.capabilities.gravity,
                kp_xy=derived.hover_kp_xy,
                kd_xy=derived.hover_kd_xy,
                kp_z=derived.hover_kp_z,
                kd_z=derived.hover_kd_z,
                max_tilt_deg=derived.plan_max_tilt_deg,
            )

        if self._terminal is None:
            self._terminal = TerminalTouchdownController(
                propulsion=self._config.propulsion,
                envelope=self._config.envelope,
                gravity=derived.capabilities.gravity,
                handoff_alt=derived.h_gate,
                decel=derived.a_term,
                flare_alt=derived.h_flare,
                max_vz=max(derived.v_gate * 1.25, self._config.envelope.touchdown_speed * 2.0),
                kz=derived.terminal_kz,
                kp_xy=derived.terminal_kp_xy,
                kd_xy=derived.terminal_kd_xy,
                entry_tilt_deg=derived.terminal_entry_tilt_deg,
            )
        else:
            self._terminal.configure(
                gravity=derived.capabilities.gravity,
                handoff_alt=derived.h_gate,
                decel=derived.a_term,
                flare_alt=derived.h_flare,
                max_vz=max(derived.v_gate * 1.25, self._config.envelope.touchdown_speed * 2.0),
                kz=derived.terminal_kz,
                kp_xy=derived.terminal_kp_xy,
                kd_xy=derived.terminal_kd_xy,
                entry_tilt_deg=derived.terminal_entry_tilt_deg,
            )

    def _refresh_gate_for_mass(self, state: FlightState) -> None:
        pad_z = float(self._pad_pos[2])
        derived = _derive_mission_params(
            self._body,
            self._drag,
            state,
            self._config,
            pad_z=pad_z,
            include_meco=False,
        )
        if self._derived is not None:
            derived = replace(
                derived,
                meco_target=self._derived.meco_target,
                meco_h_agl=self._derived.meco_h_agl,
                meco_t_up=self._derived.meco_t_up,
            )
        self._apply_derived(derived)

    def start(self, initial_state: FlightState) -> None:
        """Capture launchpad reference, derive physics params, start planners."""
        # Close any previously running owned planners on restart.
        self.close()

        self._launch_pos = np.array(
            [
                float(initial_state.position.x),
                float(initial_state.position.y),
                float(initial_state.position.z),
            ],
            dtype=float,
        )
        self._standing_height = (
            float(initial_state.surface_altitude)
            if float(initial_state.surface_altitude) > 0.5
            else float(initial_state.position.z)
        )
        is_p2p = math.hypot(float(self._launch_pos[0]), float(self._launch_pos[1])) > 1.0
        landing_z = self._standing_height if is_p2p else float(initial_state.position.z)
        self._pad_pos = np.array([0.0, 0.0, landing_z], dtype=float)
        pad_z = float(self._pad_pos[2])
        dx, dy = self._config.divert_xy
        self._apex_target = TerminalTarget(
            position=(float(dx), float(dy), pad_z + float(self._config.hop_altitude)),
            velocity=(0.0, 0.0, 0.0),
        )
        self._landing_target = TerminalTarget(
            position=(0.0, 0.0, pad_z),
            velocity=(0.0, 0.0, -float(self._config.envelope.touchdown_speed)),
        )

        derived = _derive_mission_params(
            self._body,
            self._drag,
            initial_state,
            self._config,
            pad_z=pad_z,
            launch_pos=self._launch_pos,
        )
        self._apply_derived(derived)
        self._ascent_target = (
            derived.meco_target
            if (self._config.mode == HopMode.COAST_RELIGHT and derived.meco_target is not None)
            else self._apex_target
        )

        self._ascent, self._descent = self._build_planners(
            derived.plan_max_tilt_deg, can_hover=derived.capabilities.can_hover
        )
        self._guard.reset(initial_nose=(0.0, 0.0, 1.0), initial_throttle=0.0, engine_lit=False)
        self._ascent.reset()
        self._descent.reset()
        self._ascent.start()
        self._descent.start()
        self._ascent.refresh(initial_state, target=self._ascent_target)

        self._phase = HopPhase.PAD_CLEAR
        self._active_plan = None
        self._prev_ut = float(initial_state.ut)
        self._last_replan_ut = float(initial_state.ut)
        self._last_solve_s = 0.15
        self._hover_start_ut = None
        self._contact_start_ut = None
        self._settle_start_ut = None
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd = True
        self._brakes_cmd = False
        self._started = True

    def close(self) -> None:
        """Stop background planner threads."""
        if self._ascent is not None:
            self._ascent.stop()
        if self._descent is not None:
            self._descent.stop()

    def _track_plan(
        self,
        plan: Plan,
        state: FlightState,
        *,
        max_tilt_deg: float | None = None,
        min_accel_z: float | None = None,
    ) -> tuple[float, np.ndarray, Vec3, Vec3]:
        assert self._derived is not None
        elapsed = max(0.0, float(state.ut) - float(plan.t0_ut))
        des_p, des_v, _ = plan.state_at(elapsed)
        ff_thrust = np.asarray(plan.thrust_at(elapsed), dtype=float)
        mass = max(float(state.mass), 1.0)
        a_ff = ff_thrust / mass

        err_p = np.asarray(des_p, dtype=float) - np.asarray(state.position, dtype=float)
        err_v = np.asarray(des_v, dtype=float) - np.asarray(state.velocity, dtype=float)
        a_fb_xy = self._derived.kp_xy * err_p[:2] + self._derived.kd_xy * err_v[:2]
        fb_xy_norm = float(np.linalg.norm(a_fb_xy))
        if fb_xy_norm > self._derived.max_fb_xy and fb_xy_norm > 1e-9:
            a_fb_xy = a_fb_xy * (self._derived.max_fb_xy / fb_xy_norm)
        a_fb_z = float(
            np.clip(
                self._derived.kp_z * float(err_p[2]) + self._derived.kd_z * float(err_v[2]),
                -self._derived.max_fb_z,
                self._derived.max_fb_z,
            )
        )
        a_fb = np.array([a_fb_xy[0], a_fb_xy[1], a_fb_z], dtype=float)
        total_a = a_ff + a_fb
        if min_accel_z is not None:
            total_a[2] = max(float(total_a[2]), float(min_accel_z))

        cmd_max_tilt = self._derived.cmd_max_tilt_deg
        limit_deg = cmd_max_tilt if max_tilt_deg is None else min(float(max_tilt_deg), cmd_max_tilt)
        throttle, nose, _, _ = allocate_accel(
            total_a,
            mass=mass,
            available_thrust=_available_thrust(state),
            min_throttle=self._config.propulsion.min_throttle,
            max_throttle=self._config.propulsion.max_throttle,
            max_tilt_deg=limit_deg,
        )
        return (
            throttle,
            nose,
            (float(des_p[0]), float(des_p[1]), float(des_p[2])),
            (float(des_v[0]), float(des_v[1]), float(des_v[2])),
        )

    def _accept_replan(self, cand: Plan | None, now_ut: float) -> None:
        if cand is None:
            return
        if self._active_plan is None:
            self._active_plan = cand
            return
        if cand.t0_ut <= self._active_plan.t0_ut:
            return
        rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
        if rem <= 0.5 or cand.duration <= max(rem * 1.6 + 3.0, 10.0):
            self._active_plan = cand

    def _maybe_replan(
        self,
        planner: GfoldPlanner,
        state: FlightState,
        target: TerminalTarget,
        *,
        now_ut: float,
        h_agl: float,
        use_warm_start: bool = True,
    ) -> None:
        assert self._derived is not None
        if now_ut - self._last_replan_ut < self._config.replan_period:
            return
        if use_warm_start and self._active_plan is not None:
            rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            pos = np.asarray(state.position, dtype=float)
            speed = float(np.linalg.norm(np.asarray(state.velocity, dtype=float)))
            dist_to_target = float(
                np.linalg.norm(pos - np.asarray(target.position, dtype=float))
            )
            freeze_radius = max(
                4.0 * self._derived.h_gate,
                3.0 * self._derived.vessel_length,
                speed * self._derived.replan_min_tgo * 1.5,
            )
            if 0.0 < rem < self._derived.replan_min_tgo and dist_to_target <= freeze_radius:
                return
        planner.refresh(state, target=target, use_warm_start=use_warm_start)
        self._last_replan_ut = now_ut

    def _update_legs(self, h_agl: float, vz: float) -> bool | None:
        assert self._derived is not None
        if self._phase == HopPhase.ASCENT_DIVERT:
            if h_agl >= self._derived.pad_clear_height + self._derived.vessel_length * 0.5:
                self._legs_cmd = False
        elif self._phase in (
            HopPhase.POWERED_DESCENT,
            HopPhase.TERMINAL_TOUCHDOWN,
            HopPhase.SETTLE,
            HopPhase.COMPLETE,
        ) or (self._phase == HopPhase.COAST and vz < -0.5):
            if self._active_plan is not None and self._prev_ut is not None:
                rem = max(
                    self._active_plan.duration - max(self._prev_ut - self._active_plan.t0_ut, 0.0),
                    0.0,
                )
                t_go_est = rem + self._derived.t_term_est
            else:
                t_go_est = h_agl / max(-vz, 1.0)
            if (
                t_go_est <= self._config.gear_deploy_lead_time
                or h_agl <= 2.5 * self._derived.h_gate
            ):
                self._legs_cmd = True
        return self._legs_cmd

    def _update_brakes(self, *, vz: float, t_to_apex: float | None = None) -> bool:
        """Keep deployable aero surfaces stowed on ascent, deployed for descent."""
        if self._phase in (
            HopPhase.PRELAUNCH,
            HopPhase.PAD_CLEAR,
            HopPhase.ASCENT_DIVERT,
        ):
            self._brakes_cmd = False
        elif self._phase == HopPhase.COAST:
            if vz <= 0.0 or (t_to_apex is not None and t_to_apex <= 2.0):
                self._brakes_cmd = True
        else:
            self._brakes_cmd = True
        return self._brakes_cmd

    def _record_lit_transition(self, engine_lit: bool) -> None:
        if engine_lit and not self._was_lit:
            if self._phase in (HopPhase.POWERED_DESCENT, HopPhase.COAST):
                self._restarts_used += 1
        self._was_lit = engine_lit

    def _evaluate_coast_relight(
        self,
        state: FlightState,
        *,
        now_ut: float,
        h_agl: float,
        pos: np.ndarray,
        vel: np.ndarray,
        aero_nose: Vec3 | None = None,
    ) -> tuple[bool, bool, Vec3 | None]:
        """Evaluate predictive relight gates and pre-align attitude during coast.

        Returns ``(should_relight, use_sol_plan, prealign_nose)``.
        """
        assert self._derived is not None
        assert self._descent is not None
        caps = self._derived.capabilities
        pad_z = float(self._pad_pos[2])

        sol = self._descent.latest_solution()
        if sol is not None:
            self._last_solve_s = min(max(sol.solve_time_ms / 1000.0, 0.10), 0.50)

        sol_fresh = False
        if sol is not None:
            sol_fresh = abs(now_ut - sol.plan.t0_ut) <= max(
                2.0 * self._config.replan_period + 0.8, 1.5
            )

        t_prealign = max(
            3.0 * caps.tau_att,
            math.radians(self._derived.plan_max_tilt_deg)
            / math.radians(self._config.envelope.max_angular_rate_deg_s)
            + 2.0 * caps.tau_att,
        )

        if float(vel[2]) >= 0.0 or h_agl <= self._derived.h_gate:
            return False, False, None

        t_guard = max(2.0 * caps.tau_att + self._config.replan_period, 0.8)
        r_la, v_la = propagate_ballistic_for(
            self._body, self._drag, pos, vel, float(state.mass), t_guard, dt=0.05
        )
        dh_la = max(float(r_la[2]) - (pad_z + self._derived.h_gate), 0.0)
        v_dn_la = max(-float(v_la[2]), 0.0)
        r_xy_la = float(np.linalg.norm(r_la[:2]))
        v_xy_la = float(np.linalg.norm(v_la[:2]))

        # Gate 1: emergency kinematic braking floor (works even if solver failed).
        a_brake_safe = max(self._config.braking_safety_factor * caps.a_brake_plan, 0.5)
        h_stop_need = max(v_dn_la * v_dn_la - self._derived.v_gate * self._derived.v_gate, 0.0) / (
            2.0 * a_brake_safe
        )
        gate_braking = dh_la <= h_stop_need

        if not caps.can_hover:
            prealign_nose: Vec3 | None = None
            if sol is not None and sol.plan.t0_ut - now_ut <= t_prealign:
                t0_thrust = np.asarray(sol.plan.thrusts[0], dtype=float)
                t0_norm = float(np.linalg.norm(t0_thrust))
                if t0_norm > 1e-6:
                    u0_dir = t0_thrust / t0_norm
                    prealign_nose = (float(u0_dir[0]), float(u0_dir[1]), float(u0_dir[2]))
            # Predictive hoverslam ignition: fire right at the precomputed t0.
            hs_ready = (
                sol is not None
                and sol.slack_violation < 1.0
                and now_ut >= sol.plan.t0_ut - 0.05
                and now_ut - sol.plan.t0_ut <= 1.0
            )
            use_sol = sol is not None and abs(now_ut - sol.plan.t0_ut) <= 1.0
            if gate_braking or hs_ready:
                return True, use_sol, prealign_nose
            return False, False, prealign_nose

        # Gate 2: lateral glide-slope corridor boundary.
        tan_gs = math.tan(math.radians(self._config.envelope.glide_slope_deg))
        r_xy_min = max(0.5 * self._derived.vessel_length, 3.0)
        gate_glideslope = (
            r_xy_la > r_xy_min
            and r_xy_la >= self._config.glide_slope_relight_fraction * dh_la * tan_gs
        )

        # Gate 3: lateral arrest + transit time vs estimated remaining burn time.
        a_lat_eff = max(0.70 * caps.a_lat_plan, 0.25)
        t_lat_need = 0.0
        if r_xy_la > r_xy_min:
            # Time to arrest outward speed + rest-to-rest transit to pad center.
            outward_speed = (
                float(np.dot(r_la[:2], v_la[:2])) / max(r_xy_la, 1e-6)
                if r_xy_la > 1e-6
                else 0.0
            )
            if outward_speed > 0.0:
                t_stop = outward_speed / a_lat_eff
                r_after = r_xy_la + 0.5 * outward_speed * t_stop
                t_lat_need = t_stop + math.sqrt(4.0 * r_after / a_lat_eff)
            else:
                v_in = max(v_xy_la, 0.0)
                t_lat_need = max(
                    v_in / a_lat_eff,
                    math.sqrt(4.0 * r_xy_la / a_lat_eff),
                )
        t_burn_est = (
            float(sol.tf)
            if (sol_fresh and sol is not None)
            else max(v_dn_la / max(caps.a_brake_plan, 0.5), 1.0)
        )
        gate_lateral = r_xy_la > r_xy_min and t_lat_need >= 0.85 * t_burn_est

        # Pre-align only shortly before relight so high-q coast stays near zero AoA.
        u_lo, u_hi = self._config.propulsion.planning_bounds(self._config.throttle_margin)
        u_span = max(u_hi - u_lo, 1e-3)
        u_trig = u_lo + self._config.relight_throttle_fraction * u_span
        a_trig = max(
            u_trig * _available_thrust(state) / max(float(state.mass), 1.0) - caps.gravity,
            0.5 * caps.a_brake_plan,
            0.5,
        )
        dh = max(h_agl - self._derived.h_gate, 0.0)
        v_dn = max(-float(vel[2]), 0.0)
        margin = max(2.0 * a_trig * dh + self._derived.v_gate**2 - v_dn * v_dn, 0.0)
        t_to_relight = (
            -v_dn
            + math.sqrt(v_dn * v_dn + caps.gravity * margin / (caps.gravity + a_trig))
        ) / caps.gravity
        approaching_lateral = sol_fresh and r_xy_la > r_xy_min and (
            r_xy_la >= 0.70 * dh_la * tan_gs or t_lat_need >= 0.70 * t_burn_est
        )
        prealign_nose = None
        if sol is not None and (t_to_relight <= t_prealign or approaching_lateral):
            t0_thrust = np.asarray(sol.plan.thrusts[0], dtype=float)
            t0_norm = float(np.linalg.norm(t0_thrust))
            if t0_norm > 1e-6:
                u0_dir = t0_thrust / t0_norm
                prealign_nose = (float(u0_dir[0]), float(u0_dir[1]), float(u0_dir[2]))

        # Gate 4: optimal G-FOLD ignition window.
        gate_optimal = False
        if sol_fresh and sol is not None and sol.slack_violation < 1.0:
            t_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
            avail = _available_thrust(state)
            u_arr = t_mag / max(avail, 1e-6)
            u0 = float(u_arr[0])
            u_mean = float(np.mean(u_arr))
            gate_optimal = (
                u0 >= u_lo + self._config.relight_throttle_fraction * u_span
                and u_mean >= u_lo + 0.45 * u_span
            )

        # Gate 5: attitude-divergence safety relight to restore engine gimbal authority.
        q_now = (
            0.5 * _density_at(self._drag, pos) * float(np.dot(vel, vel))
            if self._drag is not None
            else float("inf")
        )
        gate_attitude = False
        if float(vel[2]) < -20.0 and q_now >= 500.0:
            cmd_ref = (
                prealign_nose
                if prealign_nose is not None
                else (aero_nose if aero_nose is not None else (0.0, 0.0, 1.0))
            )
            ref_arr = np.asarray(cmd_ref, dtype=float)
            ref_n = float(np.linalg.norm(ref_arr))
            ref_u = ref_arr / ref_n if ref_n > 1e-6 else _UP
            dir_arr = np.asarray(state.direction, dtype=float)
            dir_n = float(np.linalg.norm(dir_arr))
            dir_u = dir_arr / dir_n if dir_n > 1e-6 else _UP
            body_tilt = tilt_angle_deg(dir_u)
            cmd_ref_tilt = tilt_angle_deg(ref_u)
            att_err_deg = math.degrees(
                math.acos(float(np.clip(np.dot(dir_u, ref_u), -1.0, 1.0)))
            )
            div_margin = max(4.0, 2.0 * caps.cmd_tilt_margin_deg)
            gate_attitude = (
                body_tilt >= self._derived.cmd_max_tilt_deg
                and body_tilt >= cmd_ref_tilt + div_margin
                and att_err_deg >= div_margin
            )

        if gate_braking or gate_attitude:
            return True, sol_fresh, prealign_nose
        if sol_fresh and (gate_glideslope or gate_lateral or gate_optimal):
            return True, True, prealign_nose
        return False, False, prealign_nose

    def step(self, state: FlightState, *, dt: float | None = None) -> MissionCommand:
        """Advance the mission state machine by one control tick."""
        if not self._started:
            self.start(state)

        assert self._derived is not None
        assert self._ascent is not None
        assert self._descent is not None
        assert self._hover is not None
        assert self._terminal is not None

        now_ut = float(state.ut)
        if dt is None:
            step_dt = 0.02 if self._prev_ut is None else max(now_ut - self._prev_ut, 0.005)
        else:
            step_dt = max(float(dt), 1e-4)
        self._prev_ut = now_ut

        pad_z = float(self._pad_pos[2])
        h_agl = max(float(state.position.z) - pad_z, 0.0)
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        speed = float(np.linalg.norm(vel))

        raw_throttle = 0.0
        raw_nose: Vec3 = (0.0, 0.0, 1.0)
        engine_lit = False
        tilt_override: float | None = self._derived.cmd_max_tilt_deg
        des_p: Vec3 | None = None
        des_v: Vec3 | None = None
        solver_err: str | None = None
        t_to_apex_coast: float | None = None

        if self._phase == HopPhase.PAD_CLEAR:
            engine_lit = True
            raw_throttle = self._derived.pad_clear_throttle
            raw_nose = (0.0, 0.0, 1.0)
            tilt_override = self._config.envelope.terminal_max_tilt_deg
            cand = self._ascent.latest_plan()
            if cand is not None:
                self._active_plan = cand
            h_pad_clear = max(float(state.position.z) - float(self._launch_pos[2]), 0.0)
            if h_pad_clear >= self._derived.pad_clear_height:
                self._ascent.refresh(state, target=self._ascent_target)
                self._last_replan_ut = now_ut
                self._phase = HopPhase.ASCENT_DIVERT

        elif self._phase == HopPhase.ASCENT_DIVERT:
            engine_lit = True
            solver_err = self._ascent.last_error
            self._accept_replan(self._ascent.latest_plan(), now_ut)
            self._maybe_replan(
                self._ascent, state, self._ascent_target, now_ut=now_ut, h_agl=h_agl
            )

            if self._active_plan is not None:
                raw_throttle, nose_arr, des_p, des_v = self._track_plan(
                    self._active_plan, state
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            else:
                fb_target = (
                    self._apex_target.position
                    if self._config.mode == HopMode.COAST_RELIGHT
                    else self._ascent_target.position
                )
                raw_throttle, nose_arr = self._hover.compute(
                    state, np.asarray(fb_target, dtype=float)
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = 999.0

            if self._config.mode == HopMode.COAST_RELIGHT:
                pred_apogee_agl = h_agl
                if float(vel[2]) > 0.0:
                    pred_apogee_agl, _, _ = predict_ballistic_apogee(
                        self._body, self._drag, pos, vel, float(state.mass), pad_z, dt=0.1
                    )
                lat_err = float(
                    np.linalg.norm(
                        pos[:2] - np.asarray(self._ascent_target.position[:2], dtype=float)
                    )
                )
                lat_tol = max(0.5 * self._derived.vessel_length, 8.0)
                lat_spd_err = (
                    vel[:2]
                    if self._ascent_target.velocity is None
                    else vel[:2] - np.asarray(self._ascent_target.velocity[:2], dtype=float)
                )
                lat_spd_ok = (
                    True
                    if self._derived.capabilities.can_hover
                    else float(np.linalg.norm(lat_spd_err))
                    <= max(0.35 * self._derived.capabilities.a_lat_plan * 2.0, 4.0)
                )
                meco_due = (
                    (
                        h_agl >= 0.80 * self._derived.meco_h_agl
                        and pred_apogee_agl >= self._config.hop_altitude
                        and lat_err <= lat_tol
                        and lat_spd_ok
                    )
                    or (
                        pred_apogee_agl >= self._config.hop_altitude * 1.03
                        and h_agl >= self._derived.pad_clear_height
                    )
                    or rem <= 0.15
                    or (h_agl >= self._config.hop_altitude and float(vel[2]) <= 0.0)
                )
                if meco_due:
                    self._refresh_gate_for_mass(state)
                    self._active_plan = None
                    self._descent.reset()
                    self._last_replan_ut = -1e9
                    engine_lit = False
                    raw_throttle = 0.0
                    raw_nose = (0.0, 0.0, 1.0)
                    self._phase = HopPhase.COAST
                elif self._derived.capabilities.can_hover:
                    t_settle_meco = max(3.0 * self._derived.capabilities.tau_att, 1.5)
                    near_meco_xy = lat_err <= lat_tol and (
                        rem <= t_settle_meco
                        or pred_apogee_agl >= 0.94 * self._config.hop_altitude
                    )
                    if near_meco_xy or pred_apogee_agl >= 0.98 * self._config.hop_altitude:
                        raw_nose = (0.0, 0.0, 1.0)
                        tilt_override = self._config.envelope.terminal_max_tilt_deg
            else:
                apex_err = float(
                    np.linalg.norm(pos - np.asarray(self._apex_target.position, dtype=float))
                )
                if (
                    (apex_err <= max(0.35 * self._derived.vessel_length, 3.0) and speed <= 2.5)
                    or rem <= 0.15
                    or (
                        h_agl >= self._config.hop_altitude + self._derived.vessel_length
                        and vel[2] <= 0.0
                    )
                ):
                    self._refresh_gate_for_mass(state)
                    self._hover_start_ut = now_ut
                    self._active_plan = None
                    self._descent.reset()
                    self._descent.refresh(state, target=self._gate_target)
                    self._last_replan_ut = now_ut
                    self._phase = HopPhase.APEX_HOVER

        elif self._phase == HopPhase.APEX_HOVER:
            engine_lit = True
            solver_err = self._descent.last_error
            cand = self._descent.latest_plan()
            if cand is not None:
                self._active_plan = cand
            self._maybe_replan(
                self._descent, state, self._gate_target, now_ut=now_ut, h_agl=h_agl
            )
            raw_throttle, nose_arr = self._hover.compute(
                state, np.asarray(self._apex_target.position, dtype=float)
            )
            raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            des_p = self._apex_target.position
            des_v = (0.0, 0.0, 0.0)
            apex_err = float(
                np.linalg.norm(pos - np.asarray(self._apex_target.position, dtype=float))
            )
            if apex_err <= max(0.65 * self._derived.vessel_length, 6.0) and speed <= 2.5:
                if self._hover_start_ut is None:
                    self._hover_start_ut = now_ut
            else:
                self._hover_start_ut = None
            hover_elapsed = (
                0.0 if self._hover_start_ut is None else now_ut - self._hover_start_ut
            )
            plan_age = (
                float("inf")
                if self._active_plan is None
                else now_ut - self._active_plan.t0_ut
            )
            plan_fresh = (
                self._active_plan is not None
                and plan_age <= 2.5
                and (self._active_plan.duration - max(plan_age, 0.0)) > self._derived.replan_min_tgo
            )
            if hover_elapsed >= self._config.hover_duration and plan_fresh:
                self._refresh_gate_for_mass(state)
                self._descent.refresh(state, target=self._gate_target)
                self._last_replan_ut = now_ut
                self._phase = HopPhase.POWERED_DESCENT

        elif self._phase == HopPhase.COAST:
            engine_lit = False
            raw_throttle = 0.0
            aero_nose: Vec3 = (
                _coast_aero_nose(vel, max_tilt_deg=0.75 * self._derived.plan_max_tilt_deg)
                if (self._drag is not None and _density_at(self._drag, pos) > 1e-5)
                else (0.0, 0.0, 1.0)
            )
            raw_nose = aero_nose
            solver_err = self._descent.last_error

            _, _, t_to_apex = predict_ballistic_apogee(
                self._body, self._drag, pos, vel, float(state.mass), pad_z, dt=0.1
            )
            t_to_apex_coast = t_to_apex
            caps_c = self._derived.capabilities
            if caps_c.can_hover:
                if (
                    (float(vel[2]) <= 0.5 or t_to_apex <= 1.0)
                    and now_ut - self._last_replan_ut >= self._config.replan_period
                ):
                    lead_s = min(max(self._last_solve_s, 0.15), 0.40)
                    r_pred, v_pred = propagate_ballistic_for(
                        self._body,
                        self._drag,
                        pos,
                        vel,
                        float(state.mass),
                        lead_s,
                        dt=0.05,
                    )
                    pred_state = replace(
                        state,
                        ut=now_ut + lead_s,
                        position=Vector3(float(r_pred[0]), float(r_pred[1]), float(r_pred[2])),
                        velocity=Vector3(float(v_pred[0]), float(v_pred[1]), float(v_pred[2])),
                    )
                    self._descent.refresh(
                        pred_state,
                        target=self._gate_target,
                        use_warm_start=False,
                    )
                    self._last_replan_ut = now_ut
            elif float(vel[2]) <= 0.5 or t_to_apex <= 3.0:
                have_sol = self._descent.latest_solution() is not None
                query_period = (
                    max(4.0 * self._config.replan_period, 1.0)
                    if have_sol
                    else self._config.replan_period
                )
                if now_ut - self._last_replan_ut >= query_period:
                    a_min_net = max(caps_c.a_min_plan - caps_c.gravity, 0.1 * caps_c.gravity)
                    a_nom_brake = a_min_net + 0.25 * max(
                        caps_c.a_brake_plan - a_min_net, 0.1 * caps_c.gravity
                    )
                    ig = _predict_hoverslam_ignition(
                        self._body,
                        self._drag,
                        pos,
                        vel,
                        float(state.mass),
                        pad_z=pad_z,
                        h_gate=self._derived.h_gate,
                        v_gate=self._derived.v_gate,
                        a_nom_brake=a_nom_brake,
                    )
                    if ig is not None and ig[0] > 0.15:
                        t_ig, r_ig, v_ig = ig
                        pred_state = replace(
                            state,
                            ut=now_ut + t_ig,
                            position=Vector3(float(r_ig[0]), float(r_ig[1]), float(r_ig[2])),
                            velocity=Vector3(float(v_ig[0]), float(v_ig[1]), float(v_ig[2])),
                        )
                        self._descent.refresh(
                            pred_state,
                            target=self._gate_target,
                            use_warm_start=have_sol,
                        )
                    self._last_replan_ut = now_ut

            should_relight, use_sol_plan, prealign_nose = self._evaluate_coast_relight(
                state,
                now_ut=now_ut,
                h_agl=h_agl,
                pos=pos,
                vel=vel,
                aero_nose=aero_nose,
            )
            if prealign_nose is not None:
                raw_nose = prealign_nose

            if should_relight:
                if self._restarts_used >= self._config.propulsion.max_restarts:
                    self._phase = HopPhase.ABORT
                else:
                    sol = self._descent.latest_solution()
                    self._active_plan = (
                        sol.plan if (use_sol_plan and sol is not None) else None
                    )
                    self._phase = HopPhase.POWERED_DESCENT
                    engine_lit = True
                    self._descent.refresh(
                        state, target=self._gate_target, use_warm_start=True
                    )
                    self._last_replan_ut = now_ut
                    if self._active_plan is not None:
                        raw_throttle, nose_arr, des_p, des_v = self._track_plan(
                            self._active_plan, state
                        )
                        raw_nose = (
                            float(nose_arr[0]),
                            float(nose_arr[1]),
                            float(nose_arr[2]),
                        )
                    else:
                        raw_throttle, nose_arr, tilt_override = self._terminal.compute(
                            state, pad_position=self._pad_pos, h_agl=h_agl
                        )
                        raw_nose = (
                            float(nose_arr[0]),
                            float(nose_arr[1]),
                            float(nose_arr[2]),
                        )

        elif self._phase == HopPhase.POWERED_DESCENT:
            engine_lit = True
            solver_err = self._descent.last_error
            self._accept_replan(self._descent.latest_plan(), now_ut)
            self._maybe_replan(
                self._descent, state, self._gate_target, now_ut=now_ut, h_agl=h_agl
            )

            if self._active_plan is not None:
                min_accel_z: float | None = None
                if float(vel[2]) < -self._derived.v_gate and h_agl > self._derived.h_gate:
                    v_dn = -float(vel[2])
                    a_req_stop = max(
                        v_dn * v_dn - self._derived.v_gate * self._derived.v_gate, 0.0
                    ) / (2.0 * max(h_agl - self._derived.h_gate, 1.0))
                    _, u_hi_plan = self._config.propulsion.planning_bounds(
                        self._config.throttle_margin
                    )
                    g_cur = self._derived.capabilities.gravity
                    a_brake_plan_now = max(
                        u_hi_plan
                        * _available_thrust(state)
                        / max(float(state.mass), 1.0)
                        * math.cos(math.radians(self._derived.plan_max_tilt_deg))
                        - g_cur,
                        0.5,
                    )
                    if a_req_stop >= 0.80 * a_brake_plan_now:
                        min_accel_z = g_cur + 1.08 * a_req_stop
                raw_throttle, nose_arr, des_p, des_v = self._track_plan(
                    self._active_plan, state, min_accel_z=min_accel_z
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            else:
                raw_throttle, nose_arr, tilt_override = self._terminal.compute(
                    state, pad_position=self._pad_pos, h_agl=h_agl
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = 999.0

            if (
                not self._derived.capabilities.can_hover
                and float(vel[2]) > 5.0
                and h_agl > 2.0 * self._derived.h_gate
            ):
                self._phase = HopPhase.ABORT
                engine_lit = False
                raw_throttle = 0.0
                raw_nose = (0.0, 0.0, 1.0)
            elif h_agl <= self._derived.h_gate or (
                rem <= 0.25 and h_agl <= 1.15 * self._derived.h_gate
            ):
                self._refresh_gate_for_mass(state)
                self._phase = HopPhase.TERMINAL_TOUCHDOWN
                self._contact_start_ut = None

        elif self._phase == HopPhase.TERMINAL_TOUCHDOWN:
            engine_lit = True
            over_lz = math.hypot(float(pos[0]), float(pos[1])) < 25.0
            h_td = (
                max(float(state.surface_altitude) - self._standing_height, 0.0)
                if (over_lz and float(state.surface_altitude) > 0.0)
                else h_agl
            )
            raw_throttle, nose_arr, tilt_override = self._terminal.compute(
                state, pad_position=self._pad_pos, h_agl=h_td
            )
            raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            des_p = self._landing_target.position
            des_v = self._landing_target.velocity

            v_td = self._config.envelope.touchdown_speed
            if float(vel[2]) > max(2.5 * v_td, 2.5) and (
                not self._derived.capabilities.can_hover
                or h_td > max(1.5 * self._derived.h_gate, 15.0)
                or h_td <= 1.0
                or float(vel[2]) > 5.0
            ):
                self._phase = HopPhase.ABORT
                engine_lit = False
                raw_throttle = 0.0
                raw_nose = (0.0, 0.0, 1.0)
                tilt_override = self._config.envelope.terminal_max_tilt_deg
            else:
                debounce = (
                    self._config.touchdown_debounce_s
                    if self._derived.capabilities.can_hover
                    else min(self._config.touchdown_debounce_s, 0.04)
                )
                in_contact = (
                    state.landed and h_td < max(0.25 * self._derived.vessel_length, 2.0)
                ) or (
                    h_td <= 0.08
                    and abs(float(vel[2])) < max(1.5 * v_td, 1.2)
                    and speed < max(2.2 * v_td, 1.8)
                )
                if in_contact:
                    if self._contact_start_ut is None:
                        self._contact_start_ut = now_ut
                    if now_ut - self._contact_start_ut >= debounce:
                        engine_lit = False
                        raw_throttle = 0.0
                        raw_nose = (0.0, 0.0, 1.0)
                        tilt_override = self._config.envelope.terminal_max_tilt_deg
                        self._settle_start_ut = now_ut
                        self._phase = HopPhase.SETTLE
                else:
                    self._contact_start_ut = None

        elif self._phase == HopPhase.SETTLE:
            engine_lit = False
            raw_throttle = 0.0
            raw_nose = (0.0, 0.0, 1.0)
            tilt_override = self._config.envelope.terminal_max_tilt_deg
            if (
                self._settle_start_ut is not None
                and now_ut - self._settle_start_ut >= self._config.settle_duration
            ):
                self._phase = HopPhase.COMPLETE

        elif self._phase in (HopPhase.COMPLETE, HopPhase.ABORT):
            engine_lit = False
            raw_throttle = 0.0
            raw_nose = (0.0, 0.0, 1.0)
            tilt_override = self._config.envelope.terminal_max_tilt_deg

        self._record_lit_transition(engine_lit)
        guarded = self._guard.apply(
            raw_throttle,
            raw_nose,
            step_dt,
            engine_lit=engine_lit,
            max_tilt_deg=tilt_override,
        )
        legs_cmd = self._update_legs(h_agl, float(vel[2]))
        brakes_cmd = self._update_brakes(vz=float(vel[2]), t_to_apex=t_to_apex_coast)
        return MissionCommand(
            phase=self._phase,
            throttle=guarded.throttle,
            nose=guarded.nose,
            legs=legs_cmd,
            rcs=self._phase not in (HopPhase.COMPLETE, HopPhase.ABORT),
            engine_lit=engine_lit,
            active_plan=self._active_plan,
            guarded=guarded,
            done=self._phase in (HopPhase.COMPLETE, HopPhase.ABORT),
            desired_position=des_p,
            desired_velocity=des_v,
            restarts_used=self._restarts_used,
            solver_error=solver_err,
            brakes=brakes_cmd,
        )
