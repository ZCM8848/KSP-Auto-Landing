"""Mission-agnostic adaptive gain and landing-gate synthesizer.

Derives all dimensional touchdown gates, feedback gains, tilt limits, and
center-engine flare parameters analytically from :class:`VehicleCapabilities`
and :class:`~recovery.specs.BodySpec` with zero vehicle- or planet-specific
magic numbers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ...specs import BodySpec
from ...types import FlightState
from ..constraints import FlightEnvelope, PropulsionConstraints, VehicleCapabilities

__all__ = [
    "LandingTuning",
    "LandingTuningConfig",
    "compute_center_engine_terminal_flare",
    "compute_landing_gate",
    "derive_landing_tuning",
]


@dataclass(frozen=True, slots=True)
class LandingTuningConfig:
    """Dimensionless tuning ratios and optional vehicle metadata for vertical landing."""

    propulsion: PropulsionConstraints = field(default_factory=PropulsionConstraints)
    envelope: FlightEnvelope = field(default_factory=FlightEnvelope)
    throttle_margin: float = 0.05
    damping_ratio: float = 0.90
    bandwidth_separation: float = 4.5
    feedback_authority_fraction: float = 0.45
    terminal_decel_fraction: float = 0.25
    replan_period: float = 0.25
    vessel_length: float | None = None
    autopilot_smoothing_s: float | None = None
    powered_pitch_torque_nm: float | None = None
    terminal_handoff_alt: float | None = None
    center_thrust_fraction: float | None = None

    def __post_init__(self) -> None:
        if self.replan_period <= 0.0:
            raise ValueError(f"replan_period must be positive, got {self.replan_period}")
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
        if self.terminal_handoff_alt is not None and self.terminal_handoff_alt <= 1.0:
            raise ValueError(
                f"terminal_handoff_alt must be > 1.0 m, got {self.terminal_handoff_alt}"
            )
        if self.vessel_length is not None and self.vessel_length <= 0.0:
            raise ValueError(f"vessel_length must be positive, got {self.vessel_length}")
        if self.center_thrust_fraction is not None and not (
            0.0 < float(self.center_thrust_fraction) < 1.0
        ):
            raise ValueError(
                "center_thrust_fraction must be in (0, 1), got "
                f"{self.center_thrust_fraction}"
            )


@dataclass(frozen=True, slots=True)
class LandingTuning:
    """Physics-derived landing gate, tilt limits, and closed-loop controller gains."""

    capabilities: VehicleCapabilities
    vessel_length: float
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


def compute_landing_gate(
    caps: VehicleCapabilities,
    cfg: LandingTuningConfig,
    *,
    center_engine_only: bool = False,
    h_ref_for_mass: float | None = None,
    max_h_gate: float | None = None,
) -> tuple[float, float, float, float, float]:
    """Derive ``(a_term, h_flare, v_gate, h_gate, t_term_est)`` from live physics."""
    v_td = float(cfg.envelope.touchdown_speed)
    if caps.can_hover:
        a_term_cap = max(0.60 * caps.a_brake_max, 0.02 * caps.gravity)
        a_term = min(
            max(
                min(0.30 * caps.a_brake_plan, 0.25 * caps.gravity),
                min(0.12 * caps.gravity, a_term_cap),
            ),
            a_term_cap,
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

        f_c = cfg.center_thrust_fraction
        if f_c is not None and not center_engine_only:
            h_ref = 0.0 if h_ref_for_mass is None else max(float(h_ref_for_mass), 0.0)
            dv_est = math.sqrt(2.0 * caps.gravity * h_ref)
            m_land_est = max(
                caps.mass * math.exp(-dv_est / max(caps.exhaust_velocity, 500.0)),
                caps.dry_mass,
            )
            t_center = caps.available_thrust * float(f_c)
            a_min_c = cfg.propulsion.min_throttle * t_center / m_land_est
            a_max_c = (
                cfg.propulsion.max_throttle
                * t_center
                * math.cos(math.radians(cfg.envelope.terminal_max_tilt_deg))
                / m_land_est
            )
            a_brake_c_term = a_max_c - caps.gravity
            if a_min_c < 0.90 * caps.gravity and a_brake_c_term >= 0.05 * caps.gravity:
                u_hover_c = caps.gravity * m_land_est / max(t_center, 1e-6)
                tau_ramp = (
                    max(u_hover_c - cfg.propulsion.min_throttle, 0.0)
                    / cfg.propulsion.max_throttle_rate
                )
                dv_ramp = 0.5 * max(caps.gravity - a_min_c, 0.0) * tau_ramp
                v_gate = max(2.0 * v_td, 1.6)
                v_post = v_gate + dv_ramp
                a_term_c = min(0.55 * a_brake_c_term, 0.25 * caps.gravity)
                h_flare_c = v_td * max(2.0 * caps.tau_att, 2.5 * caps.tau_thr, 2.5)
                dh_ramp = (v_gate + 0.5 * dv_ramp) * tau_ramp
                h_gate = (
                    h_flare_c
                    + dh_ramp
                    + max(v_post * v_post - v_td * v_td, 0.0) / (2.0 * max(a_term_c, 0.1))
                )

    if cfg.terminal_handoff_alt is not None:
        h_gate = max(float(cfg.terminal_handoff_alt), h_flare + 1.0)
        v_gate = math.sqrt(v_td * v_td + 2.0 * a_term * max(h_gate - h_flare, 0.0))

    if max_h_gate is not None and h_gate > max_h_gate:
        h_gate = float(max_h_gate)
        h_flare = min(h_flare, 0.5 * h_gate)
        v_gate = math.sqrt(v_td * v_td + 2.0 * a_term * max(h_gate - h_flare, 0.0))

    t_term_est = (v_gate - v_td) / max(a_term, 0.1) + h_flare / max(v_td, 0.1)
    return a_term, h_flare, v_gate, h_gate, t_term_est


def derive_landing_tuning(
    body: BodySpec,
    state: FlightState,
    cfg: LandingTuningConfig,
    *,
    pad_z: float,
    center_engine_only: bool = False,
    h_ref_for_mass: float | None = None,
    max_h_gate: float | None = None,
    powered_pitch_torque_nm: float | None = None,
) -> LandingTuning:
    """Derive adaptive vertical-landing gate and controller gains from live state."""
    caps = VehicleCapabilities.from_state(
        body,
        state,
        cfg.propulsion,
        cfg.envelope,
        throttle_margin=cfg.throttle_margin,
        autopilot_smoothing_s=cfg.autopilot_smoothing_s,
        powered_pitch_torque_nm=(
            cfg.powered_pitch_torque_nm
            if powered_pitch_torque_nm is None
            else powered_pitch_torque_nm
        ),
    )
    vessel_length = (
        max(float(cfg.vessel_length), 1.0)
        if cfg.vessel_length is not None
        else max(2.0 * max(pad_z, 1.0), 2.0)
    )
    a_term, h_flare, v_gate, h_gate, t_term_est = compute_landing_gate(
        caps,
        cfg,
        center_engine_only=center_engine_only,
        h_ref_for_mass=h_ref_for_mass,
        max_h_gate=max_h_gate,
    )
    replan_min_tgo = max(3.0 * caps.tau_att, 2.0 * cfg.replan_period + 0.5)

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
    slew_term_budget = (
        0.5 * caps.cmd_max_angular_rate_deg_s * max(t_term_est - 2.0 * caps.tau_att, 0.0)
    )
    term_entry_tilt = min(
        caps.cmd_max_tilt_deg,
        max(
            2.5 * cfg.envelope.terminal_max_tilt_deg,
            cfg.envelope.terminal_max_tilt_deg + 2.0,
        ),
        cfg.envelope.terminal_max_tilt_deg + slew_term_budget,
    )

    return LandingTuning(
        capabilities=caps,
        vessel_length=vessel_length,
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
    )


def compute_center_engine_terminal_flare(
    caps: VehicleCapabilities,
    propulsion: PropulsionConstraints,
    envelope: FlightEnvelope,
    *,
    mass: float,
    center_thrust: float,
) -> tuple[float, float] | None:
    """Return ``(a_term_c, h_flare_c)`` after center-engine switchdown, if hover-capable."""
    g = caps.gravity
    m = max(float(mass), 1.0)
    a_brake_c_term = (
        propulsion.max_throttle
        * float(center_thrust)
        * math.cos(math.radians(envelope.terminal_max_tilt_deg))
        / m
        - g
    )
    if a_brake_c_term < 0.05 * g:
        return None
    v_td = float(envelope.touchdown_speed)
    a_term_c = min(0.55 * a_brake_c_term, 0.25 * g)
    h_flare_c = v_td * max(2.0 * caps.tau_att, 2.5 * caps.tau_thr, 2.5)
    return a_term_c, h_flare_c
