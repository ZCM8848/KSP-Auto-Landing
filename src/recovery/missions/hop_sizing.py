"""Mission configuration, phases, MECO logic, and ascent sizing for VTVL hops.

Adaptive touchdown gates and closed-loop controller gains are delegated to
:mod:`recovery.guidance.control.tuning`; this module contains only
Grasshopper-specific mission goals, pad-clear sizing, and ballistic-apex MECO
logic.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import StrEnum

import numpy as np

from ..guidance.constraints import (
    FlightEnvelope,
    PropulsionConstraints,
    Vec3,
    VehicleCapabilities,
    tilt_angle_deg,
)
from ..guidance.control.ignition import RelightConfig
from ..guidance.control.propulsion import ClusterPolicyConfig
from ..guidance.control.tracking import clamp_angle_to_ref, coast_aero_nose
from ..guidance.control.tuning import (
    LandingTuning,
    LandingTuningConfig,
    derive_landing_tuning,
)
from ..guidance.dynamics.ballistics import BallisticModel
from ..guidance.modes.landing import VerticalLandingConfig
from ..guidance.plan import TerminalTarget
from ..specs import BodySpec, DragSpec
from ..types import FlightState


class HopMode(StrEnum):
    """Propulsion profile for the VTVL hop."""

    CONTINUOUS = "continuous"
    """Single continuous burn (0 restarts): Grasshopper / Zhuque-3 style."""

    COAST_RELIGHT = "coast_relight"
    """Boost -> MECO -> ballistic coast -> single relight -> powered descent."""


class HopPhase(StrEnum):
    """Mission phases for :class:`~recovery.missions.grasshopper.GrasshopperMission`."""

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


@dataclass(frozen=True, slots=True)
class GrasshopperConfig:
    """Mission goals, constraints, and dimensionless adaptive policy knobs."""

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
    liftoff_twr: float = 1.35
    pad_clear_lengths: float = 2.0
    damping_ratio: float = 0.90
    bandwidth_separation: float = 4.5
    feedback_authority_fraction: float = 0.45
    terminal_decel_fraction: float = 0.25
    braking_safety_factor: float = 0.78
    glide_slope_relight_fraction: float = 0.80
    relight_throttle_fraction: float = 0.55

    # Actuator / solver timings
    gear_deploy_lead_time: float = 4.0
    touchdown_debounce_s: float = 0.15
    settle_duration: float = 1.5
    replan_period: float = 0.25
    n_steps: int = 21

    # Optional vehicle metadata / explicit overrides
    vessel_length: float | None = None
    autopilot_smoothing_s: float | None = None
    powered_pitch_torque_nm: float | None = None
    pad_clear_height: float | None = None
    terminal_handoff_alt: float | None = None
    center_thrust_fraction: float | None = None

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

    def tuning_config(self) -> LandingTuningConfig:
        """Build the reusable config for :func:`derive_landing_tuning`."""
        return LandingTuningConfig(
            propulsion=self.propulsion,
            envelope=self.envelope,
            throttle_margin=self.throttle_margin,
            damping_ratio=self.damping_ratio,
            bandwidth_separation=self.bandwidth_separation,
            feedback_authority_fraction=self.feedback_authority_fraction,
            terminal_decel_fraction=self.terminal_decel_fraction,
            replan_period=self.replan_period,
            vessel_length=self.vessel_length,
            autopilot_smoothing_s=self.autopilot_smoothing_s,
            powered_pitch_torque_nm=self.powered_pitch_torque_nm,
            terminal_handoff_alt=self.terminal_handoff_alt,
            center_thrust_fraction=self.center_thrust_fraction,
        )

    def landing_config(self) -> VerticalLandingConfig:
        """Build the reusable config for :class:`VerticalLandingMode`."""
        return VerticalLandingConfig(
            tuning=self.tuning_config(),
            braking_safety_factor=self.braking_safety_factor,
            glide_slope_relight_fraction=self.glide_slope_relight_fraction,
            relight_throttle_fraction=self.relight_throttle_fraction,
            gear_deploy_lead_time=self.gear_deploy_lead_time,
            touchdown_debounce_s=self.touchdown_debounce_s,
            settle_duration=self.settle_duration,
            n_steps=self.n_steps,
            max_h_gate=0.25 * float(self.hop_altitude),
            default_h_ref_for_mass=float(self.hop_altitude),
        )

    def cluster_policy_config(self) -> ClusterPolicyConfig:
        """Build the mission-agnostic config for :class:`EngineClusterPolicy`."""
        return self.landing_config().cluster_policy_config()

    def relight_config(self) -> RelightConfig:
        """Build the mission-agnostic config for :func:`evaluate_coast_relight`."""
        return self.landing_config().relight_config()


@dataclass(frozen=True, slots=True)
class DerivedMissionParams:
    """Grasshopper-specific sizing bundled with derived :class:`LandingTuning`."""

    tuning: LandingTuning
    pad_clear_height: float
    pad_clear_throttle: float
    meco_target: TerminalTarget | None
    meco_h_agl: float
    meco_t_up: float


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
    ballistics = BallisticModel.from_specs(body, drag)
    t_up = 0.0
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        v_m = np.array([0.0, 0.0, mid], dtype=float)
        ap_agl, _, t_ap = ballistics.predict_apogee(r_m, v_m, mass, pad_z, dt=0.1)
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
    ballistics = BallisticModel.from_specs(body, drag)
    for _ in range(2):
        r0 = np.array([r_meco_xy[0], r_meco_xy[1], pad_z + h_meco], dtype=float)
        v0 = np.array([v_xy[0], v_xy[1], vz_meco], dtype=float)
        r_end, v_end = ballistics.propagate_for(r0, v0, caps.mass, t_coast_est, dt=0.2)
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
    """Derive Grasshopper pad-clear, MECO, and reusable :class:`LandingTuning`."""
    tuning = derive_landing_tuning(
        body,
        state,
        cfg.tuning_config(),
        pad_z=pad_z,
        center_engine_only=center_engine_only,
        h_ref_for_mass=(cfg.hop_altitude if h_ref_for_mass is None else h_ref_for_mass),
        max_h_gate=0.25 * float(cfg.hop_altitude),
        powered_pitch_torque_nm=powered_pitch_torque_nm,
    )
    caps = tuning.capabilities
    pad_clear_raw = (
        float(cfg.pad_clear_height)
        if cfg.pad_clear_height is not None
        else cfg.pad_clear_lengths * tuning.vessel_length
    )
    pad_clear_height = min(max(pad_clear_raw, 1.0), 0.25 * cfg.hop_altitude)
    raw_clear_thr = cfg.liftoff_twr * caps.gravity * caps.mass / caps.available_thrust
    pad_clear_throttle = min(
        max(raw_clear_thr, cfg.propulsion.min_throttle),
        cfg.propulsion.max_throttle,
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
            h_gate=tuning.h_gate,
            launch_pos=launch_pos,
        )

    return DerivedMissionParams(
        tuning=tuning,
        pad_clear_height=pad_clear_height,
        pad_clear_throttle=pad_clear_throttle,
        meco_target=meco_target,
        meco_h_agl=meco_h_agl,
        meco_t_up=meco_t_up,
    )


@dataclass(frozen=True, slots=True)
class AscentMecoDecision:
    """Result of evaluating MECO and pre-MECO aero alignment during ascent."""

    meco_due: bool
    meco_nose: Vec3
    override_nose: Vec3 | None = None
    tilt_override: float | None = None


def evaluate_ascent_meco(
    *,
    config: GrasshopperConfig,
    derived: DerivedMissionParams,
    ballistics: BallisticModel,
    has_drag: bool,
    ascent_target: TerminalTarget,
    ascent_has_error: bool,
    state: FlightState,
    pos: np.ndarray,
    vel: np.ndarray,
    h_agl: float,
    pad_z: float,
    rem: float,
    cmd_throttle: float,
    cmd_nose: Vec3,
) -> AscentMecoDecision:
    """Evaluate MECO cutoff and high-q prograde settle for ``COAST_RELIGHT``."""
    tuning = derived.tuning
    pred_apogee_agl = h_agl
    if float(vel[2]) > 0.0:
        pred_apogee_agl, _, _ = ballistics.predict_apogee(
            pos, vel, float(state.mass), pad_z, dt=0.1
        )
    lat_err = float(
        np.linalg.norm(pos[:2] - np.asarray(ascent_target.position[:2], dtype=float))
    )
    lat_tol = max(0.5 * tuning.vessel_length, 8.0)
    lat_spd_err = (
        vel[:2]
        if ascent_target.velocity is None
        else vel[:2] - np.asarray(ascent_target.velocity[:2], dtype=float)
    )
    t_coast_ref = max(2.0 * derived.meco_t_up, 5.0)
    lat_spd_tol = min(
        max(0.35 * tuning.capabilities.a_lat_plan * 2.0, 1.5),
        max(15.0 / t_coast_ref, 1.5),
    )
    high_alt = derived.meco_h_agl >= 1500.0
    caps_a = tuning.capabilities
    in_high_q_ascent = (
        has_drag and ballistics.density_at(pos) > 1e-5 and float(vel[2]) > 60.0
    )
    if in_high_q_ascent:
        t_lead_asc = min(caps_a.autopilot_smoothing_s + 0.5 * caps_a.tau_att, 0.75)
        vel_meco_lead = vel + ballistics.accel(pos, vel, float(state.mass)) * t_lead_asc
        meco_nose: Vec3 = coast_aero_nose(
            vel_meco_lead, max_tilt_deg=0.75 * tuning.plan_max_tilt_deg
        )
    else:
        meco_nose = (0.0, 0.0, 1.0)
    lat_spd_ok = (
        True
        if (caps_a.can_hover or high_alt)
        else float(np.linalg.norm(lat_spd_err)) <= lat_spd_tol
    )
    meco_due = (
        (
            h_agl >= 0.80 * derived.meco_h_agl
            and pred_apogee_agl >= config.hop_altitude
            and lat_err <= lat_tol
            and lat_spd_ok
        )
        or (
            pred_apogee_agl >= config.hop_altitude * 1.03
            and h_agl >= derived.pad_clear_height
        )
        or (
            rem <= 0.15
            and (
                caps_a.can_hover
                or (pred_apogee_agl >= config.hop_altitude and lat_spd_ok)
            )
        )
        or (h_agl >= config.hop_altitude and float(vel[2]) <= 0.0)
    )
    if meco_due:
        return AscentMecoDecision(meco_due=True, meco_nose=meco_nose)

    if caps_a.can_hover or high_alt or lat_spd_ok:
        aoa_cap_plan = min(
            0.5 * tuning.plan_max_tilt_deg,
            2.0 * config.envelope.terminal_max_tilt_deg,
        )
        t_settle_meco = (
            max(
                aoa_cap_plan / max(caps_a.cmd_max_angular_rate_deg_s, 1.0)
                + 2.5 * caps_a.tau_att,
                3.5 * caps_a.tau_att,
                2.0,
            )
            if high_alt
            else max(3.0 * caps_a.tau_att, 1.5)
        )
        if pred_apogee_agl >= config.hop_altitude:
            t_meco_kin = 0.0
        elif float(vel[2]) > 5.0:
            a_thr_est = max(
                cmd_throttle * caps_a.available_thrust / max(float(state.mass), 1.0),
                caps_a.a_min,
            )
            dh_apo_dt = float(vel[2]) * (a_thr_est / max(caps_a.gravity, 0.1))
            t_meco_kin = (config.hop_altitude - pred_apogee_agl) / max(dh_apo_dt, 1.0)
        else:
            t_meco_kin = float("inf")
        t_rem_meco = min(rem, t_meco_kin) if not ascent_has_error else t_meco_kin
        near_meco_xy = lat_err <= lat_tol and (
            t_rem_meco <= t_settle_meco
            or pred_apogee_agl >= 0.94 * config.hop_altitude
        )
        if (
            (high_alt and t_rem_meco <= t_settle_meco)
            or near_meco_xy
            or pred_apogee_agl >= 0.98 * config.hop_altitude
        ):
            tilt_ov = min(
                tuning.cmd_max_tilt_deg,
                max(
                    config.envelope.terminal_max_tilt_deg,
                    tilt_angle_deg(meco_nose) + 0.5,
                ),
            )
            return AscentMecoDecision(
                meco_due=False,
                meco_nose=meco_nose,
                override_nose=meco_nose,
                tilt_override=tilt_ov,
            )
        if high_alt and in_high_q_ascent:
            aoa_cap = (
                config.envelope.terminal_max_tilt_deg
                if ascent_has_error
                else aoa_cap_plan
            )
            return AscentMecoDecision(
                meco_due=False,
                meco_nose=meco_nose,
                override_nose=clamp_angle_to_ref(cmd_nose, meco_nose, aoa_cap),
            )
    return AscentMecoDecision(meco_due=False, meco_nose=meco_nose)
