"""Mission configuration, phases, and physics-derived sizing for VTVL hops.

All dimensional thresholds, control gains, tilt margins, MECO targets, and
relight gates are derived analytically from :class:`VehicleCapabilities`,
:class:`~recovery.specs.BodySpec`, and :class:`~recovery.specs.DragSpec` with
zero vehicle- or planet-specific magic numbers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import StrEnum

import numpy as np

from ..specs import BodySpec, DragSpec
from ..types import FlightState
from .ballistics import predict_ballistic_apogee, propagate_ballistic_for
from .constraints import FlightEnvelope, PropulsionConstraints, VehicleCapabilities
from .plan import TerminalTarget


class HopMode(StrEnum):
    """Propulsion profile for the VTVL hop."""

    CONTINUOUS = "continuous"
    """Single continuous burn (0 restarts): Grasshopper / Zhuque-3 style."""

    COAST_RELIGHT = "coast_relight"
    """Boost -> MECO -> ballistic coast -> single relight -> powered descent."""


class HopPhase(StrEnum):
    """Mission phases for :class:`~recovery.guidance.grasshopper.GrasshopperMission`."""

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

    n_steps: int = 21
    """Number of OpenSCvx PDG transcription nodes per horizon."""

    # Optional vehicle metadata / explicit overrides
    vessel_length: float | None = None
    """Optional overall vehicle length (m); inferred from pad CoM height if omitted."""

    autopilot_smoothing_s: float | None = None
    """Optional server-side autopilot smoothing time (s); derived from torque/MOI if omitted."""

    powered_pitch_torque_nm: float | None = None
    """Optional analytical powered pitch/yaw torque (N*m) used when on-pad telemetry reports 0."""

    pad_clear_height: float | None = None
    """Optional explicit vertical pad-clearance height override (m)."""

    terminal_handoff_alt: float | None = None
    """Optional explicit terminal alignment gate altitude override (m)."""

    center_thrust_fraction: float | None = None
    """Optional fraction of full thrust retained in center-engine-only mode (0..1)."""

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
        if self.center_thrust_fraction is not None and not (
            0.0 < float(self.center_thrust_fraction) < 1.0
        ):
            raise ValueError(
                "center_thrust_fraction must be in (0, 1), got "
                f"{self.center_thrust_fraction}"
            )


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


def compute_gate_params(
    caps: VehicleCapabilities,
    cfg: GrasshopperConfig,
    *,
    center_engine_only: bool = False,
    h_ref_for_mass: float | None = None,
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
            h_ref = (
                float(cfg.hop_altitude)
                if h_ref_for_mass is None
                else max(float(h_ref_for_mass), 0.0)
            )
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

    max_h_gate = 0.25 * float(cfg.hop_altitude)
    if h_gate > max_h_gate:
        h_gate = max_h_gate
        h_flare = min(h_flare, 0.5 * h_gate)
        v_gate = math.sqrt(v_td * v_td + 2.0 * a_term * max(h_gate - h_flare, 0.0))

    t_term_est = (v_gate - v_td) / max(a_term, 0.1) + h_flare / max(v_td, 0.1)
    return a_term, h_flare, v_gate, h_gate, t_term_est


def solve_vz_for_apogee(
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


def compute_meco_target(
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
    h_meco = min(
        max(cfg.hop_altitude * g / (g + a_up), h_lo),
        min(0.78 * cfg.hop_altitude, h_hi),
    )

    dx, dy = float(cfg.divert_xy[0]), float(cfg.divert_xy[1])
    dest_xy = np.array([dx, dy], dtype=float)
    dist_xy = float(np.linalg.norm(dest_xy - launch_xy))

    a_clear_net = max(pad_clear_throttle * caps.available_thrust / caps.mass - g, 0.1 * g)
    v_clr = math.sqrt(2.0 * a_clear_net * pad_clear_height)
    a_l = max(0.80 * caps.a_lat_plan, 0.1 * g)
    t_lat_est = (
        2.0 * math.sqrt(dist_xy / a_l)
        if (dist_launch <= 1.0 and dist_xy > 0.0)
        else 0.0
    )

    def evaluate(h_m: float) -> tuple[float, float, float]:
        vz_m, t_up = solve_vz_for_apogee(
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
        target = TerminalTarget(
            position=(dx, dy, pad_z + h_meco),
            velocity=(0.0, 0.0, float(vz_meco)),
        )
        return target, float(h_meco), float(t_up)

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
            return np.asarray(v * (v_h_max / norm), dtype=float)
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


def derive_mission_params(
    body: BodySpec,
    drag: DragSpec | None,
    state: FlightState,
    cfg: GrasshopperConfig,
    *,
    pad_z: float,
    launch_pos: np.ndarray | None = None,
    include_meco: bool = True,
    center_engine_only: bool = False,
    h_ref_for_mass: float | None = None,
    powered_pitch_torque_nm: float | None = None,
) -> DerivedMissionParams:
    """Derive all dimensional mission parameters from live vehicle specs."""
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

    a_term, h_flare, v_gate, h_gate, t_term_est = compute_gate_params(
        caps,
        cfg,
        center_engine_only=center_engine_only,
        h_ref_for_mass=h_ref_for_mass,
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
        0.5
        * caps.cmd_max_angular_rate_deg_s
        * max(t_term_est - 2.0 * caps.tau_att, 0.0)
    )
    term_entry_tilt = min(
        caps.cmd_max_tilt_deg,
        max(
            2.5 * cfg.envelope.terminal_max_tilt_deg,
            cfg.envelope.terminal_max_tilt_deg + 2.0,
        ),
        cfg.envelope.terminal_max_tilt_deg + slew_term_budget,
    )

    meco_target: TerminalTarget | None = None
    meco_h_agl = float(cfg.hop_altitude)
    meco_t_up = 0.0
    if include_meco and cfg.mode == HopMode.COAST_RELIGHT:
        meco_target, meco_h_agl, meco_t_up = compute_meco_target(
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
