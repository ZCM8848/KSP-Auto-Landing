"""Mission-agnostic relight gating, CBF braking floor, and terminal tilt funnel."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

from ...types import FlightState
from ..constraints import (
    FlightEnvelope,
    PropulsionConstraints,
    Vec3,
    VehicleCapabilities,
    tilt_angle_deg,
)
from ..dynamics.ballistics import BallisticModel

if TYPE_CHECKING:
    from ..planning.pdg import PdgSolution

_UP = np.array([0.0, 0.0, 1.0], dtype=float)


@dataclass(frozen=True, slots=True)
class RelightConfig:
    """Configuration for :func:`evaluate_coast_relight`."""

    propulsion: PropulsionConstraints = field(default_factory=PropulsionConstraints)
    envelope: FlightEnvelope = field(default_factory=FlightEnvelope)
    throttle_margin: float = 0.05
    replan_period: float = 0.25
    braking_safety_factor: float = 0.78
    glide_slope_relight_fraction: float = 0.80
    relight_throttle_fraction: float = 0.55


@dataclass(frozen=True, slots=True)
class RelightDecision:
    """Outcome of the predictive coast-relight evaluator."""

    should_relight: bool
    use_solution_plan: bool
    prealign_nose: Vec3 | None


def _plan_initial_nose(sol: PdgSolution | None) -> Vec3 | None:
    if sol is None:
        return None
    t0_thrust = sol.plan.thrusts[0]
    t0_norm = float(np.linalg.norm(t0_thrust))
    if t0_norm <= 1e-6:
        return None
    u0_dir = t0_thrust / t0_norm
    return (float(u0_dir[0]), float(u0_dir[1]), float(u0_dir[2]))


def _evaluate_attitude_divergence_gate(
    *,
    state: FlightState,
    pos: np.ndarray,
    vel: np.ndarray,
    ballistics: BallisticModel,
    has_drag: bool,
    capabilities: VehicleCapabilities,
    cmd_max_tilt_deg: float,
    prealign_nose: Vec3 | None,
    aero_nose: Vec3 | None,
) -> bool:
    q_now = (
        0.5 * ballistics.density_at(pos) * float(np.dot(vel, vel))
        if has_drag
        else float("inf")
    )
    if float(vel[2]) >= -20.0 or q_now < 500.0:
        return False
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
    att_err_deg = math.degrees(
        math.acos(float(np.clip(np.dot(dir_u, ref_u), -1.0, 1.0)))
    )
    div_margin = max(4.0, 2.0 * capabilities.cmd_tilt_margin_deg)
    return (
        body_tilt >= cmd_max_tilt_deg
        and body_tilt > tilt_angle_deg(ref_u)
        and att_err_deg >= div_margin
    )


def evaluate_coast_relight(
    *,
    config: RelightConfig,
    capabilities: VehicleCapabilities,
    plan_max_tilt_deg: float,
    cmd_max_tilt_deg: float,
    h_gate: float,
    v_gate: float,
    vessel_length: float,
    ballistics: BallisticModel,
    has_drag: bool,
    state: FlightState,
    sol: PdgSolution | None,
    available_thrust: float,
    pad_z: float,
    now_ut: float,
    h_agl: float,
    pos: np.ndarray,
    vel: np.ndarray,
    aero_nose: Vec3 | None = None,
    pad_xy: tuple[float, float] = (0.0, 0.0),
) -> RelightDecision:
    """Evaluate predictive relight gates and pre-align attitude during coast."""
    caps = capabilities
    sol_fresh = sol is not None and abs(now_ut - sol.plan.t0_ut) <= max(
        2.0 * config.replan_period + 0.8, 1.5
    )
    t_prealign = max(
        3.0 * caps.tau_att,
        math.radians(plan_max_tilt_deg)
        / math.radians(max(caps.coast_max_angular_rate_deg_s, 1.0))
        + 2.0 * caps.tau_att,
    )
    if float(vel[2]) >= 0.0 or h_agl <= h_gate:
        return RelightDecision(False, False, None)

    t_guard = max(2.0 * caps.tau_att + config.replan_period, 0.8)
    r_la, v_la = ballistics.propagate_for(pos, vel, float(state.mass), t_guard, dt=0.05)
    dh_la = max(float(r_la[2]) - (pad_z + h_gate), 0.0)
    v_dn_la = max(-float(v_la[2]), 0.0)
    rel_xy_la = r_la[:2] - np.asarray(pad_xy, dtype=float)
    r_xy_la = float(np.linalg.norm(rel_xy_la))
    v_xy_la = float(np.linalg.norm(v_la[:2]))

    a_brake_safe = max(config.braking_safety_factor * caps.a_brake_plan, 0.5)
    h_stop_need = max(v_dn_la * v_dn_la - v_gate * v_gate, 0.0) / (2.0 * a_brake_safe)
    gate_braking = dh_la <= h_stop_need

    if not caps.can_hover:
        prealign_nose = (
            _plan_initial_nose(sol)
            if (sol is not None and sol.plan.t0_ut - now_ut <= t_prealign)
            else None
        )
        hs_ready = (
            sol is not None
            and sol.slack_violation < 1.0
            and now_ut >= sol.plan.t0_ut - 0.05
            and now_ut - sol.plan.t0_ut <= 1.0
        )
        use_sol = sol is not None and abs(now_ut - sol.plan.t0_ut) <= 1.0
        if gate_braking or hs_ready:
            return RelightDecision(True, use_sol, prealign_nose)
        return RelightDecision(False, False, prealign_nose)

    tan_gs = math.tan(math.radians(config.envelope.glide_slope_deg))
    r_xy_min = max(0.5 * vessel_length, 3.0)
    gate_glideslope = (
        r_xy_la > r_xy_min
        and r_xy_la >= config.glide_slope_relight_fraction * dh_la * tan_gs
    )

    a_lat_eff = max(0.70 * caps.a_lat_plan, 0.25)
    t_lat_need = 0.0
    if r_xy_la > r_xy_min:
        outward_speed = (
            float(np.dot(rel_xy_la, v_la[:2])) / max(r_xy_la, 1e-6)
            if r_xy_la > 1e-6
            else 0.0
        )
        if outward_speed > 0.0:
            t_stop = outward_speed / a_lat_eff
            r_after = r_xy_la + 0.5 * outward_speed * t_stop
            t_lat_need = t_stop + math.sqrt(4.0 * r_after / a_lat_eff)
        else:
            t_lat_need = max(
                max(v_xy_la, 0.0) / a_lat_eff,
                math.sqrt(4.0 * r_xy_la / a_lat_eff),
            )
    t_burn_est = (
        float(sol.tf)
        if (sol_fresh and sol is not None)
        else max(v_dn_la / max(caps.a_brake_plan, 0.5), 1.0)
    )
    gate_lateral = r_xy_la > r_xy_min and t_lat_need >= 0.85 * t_burn_est

    u_lo, u_hi = config.propulsion.planning_bounds(config.throttle_margin)
    u_span = max(u_hi - u_lo, 1e-3)
    u_trig = u_lo + config.relight_throttle_fraction * u_span
    a_trig = max(
        u_trig * available_thrust / max(float(state.mass), 1.0) - caps.gravity,
        0.5 * caps.a_brake_plan,
        0.5,
    )
    dh = max(h_agl - h_gate, 0.0)
    v_dn = max(-float(vel[2]), 0.0)
    margin = max(2.0 * a_trig * dh + v_gate**2 - v_dn * v_dn, 0.0)
    t_to_relight = (
        -v_dn + math.sqrt(v_dn * v_dn + caps.gravity * margin / (caps.gravity + a_trig))
    ) / caps.gravity
    approaching_lateral = sol_fresh and r_xy_la > r_xy_min and (
        r_xy_la >= 0.70 * dh_la * tan_gs or t_lat_need >= 0.70 * t_burn_est
    )
    prealign_nose = (
        _plan_initial_nose(sol)
        if (t_to_relight <= t_prealign or approaching_lateral)
        else None
    )

    gate_optimal = False
    if sol_fresh and sol is not None and sol.slack_violation < 1.0:
        t_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
        u_arr = t_mag / max(available_thrust, 1e-6)
        gate_optimal = (
            float(u_arr[0]) >= u_lo + config.relight_throttle_fraction * u_span
            and float(np.mean(u_arr)) >= u_lo + 0.45 * u_span
        )

    gate_attitude = _evaluate_attitude_divergence_gate(
        state=state,
        pos=pos,
        vel=vel,
        ballistics=ballistics,
        has_drag=has_drag,
        capabilities=caps,
        cmd_max_tilt_deg=cmd_max_tilt_deg,
        prealign_nose=prealign_nose,
        aero_nose=aero_nose,
    )

    if gate_braking or gate_attitude:
        return RelightDecision(True, sol_fresh, prealign_nose)
    if sol_fresh and (gate_glideslope or gate_lateral or gate_optimal):
        return RelightDecision(True, True, prealign_nose)
    return RelightDecision(False, False, prealign_nose)


def compute_braking_floor_accel(
    *,
    h_agl: float,
    vz: float,
    mass: float,
    dry_mass: float,
    available_thrust: float,
    exhaust_velocity: float,
    gravity: float,
    h_gate: float,
    v_gate: float,
    u_hi_plan: float,
    plan_max_tilt_deg: float,
    tau_cbf: float,
) -> float | None:
    """Return a continuous Tsiolkovsky-aware CBF minimum vertical thrust acceleration.

    Models the stopping envelope with propellant depletion and applies a smooth
    control-barrier-function relaxation over time constant ``tau_cbf`` so
    fuel-optimal powered-descent plans are never intercepted by a discontinuous
    switching surface while still guaranteeing safe braking on stale plans.
    """
    if (
        float(vz) >= -float(v_gate)
        or float(h_agl) <= float(h_gate)
        or float(available_thrust) <= 0.0
    ):
        return None
    v_dn = -float(vz)
    h_g = float(h_gate)
    v_g = float(v_gate)
    g = float(gravity)
    dh = max(float(h_agl) - h_g, max(0.1 * h_g, 0.5))
    a_req = max(v_dn * v_dn - v_g * v_g, 0.0) / (2.0 * dh)
    t_stop = 2.0 * dh / max(v_dn + v_g, 1.0)
    dv_stop = max(v_dn - v_g, 0.0) + g * t_stop
    m_now = max(float(mass), 1.0)
    m_dry = max(float(dry_mass), 1.0)
    ve = max(float(exhaust_velocity), 500.0)
    m_end = min(max(m_now * math.exp(-dv_stop / ve), m_dry), m_now)
    m_eff = 0.5 * (m_now + m_end)
    a_brake_cap = max(
        float(u_hi_plan)
        * float(available_thrust)
        / m_eff
        * math.cos(math.radians(float(plan_max_tilt_deg)))
        - g,
        0.05 * g,
    )
    tau = max(float(tau_cbf), 0.1)
    a_net_min = a_req - (dh / (tau * max(v_dn, 1e-3))) * (a_brake_cap - a_req)
    return g + a_net_min


def compute_descent_funnel(
    *,
    capabilities: VehicleCapabilities,
    plan_max_tilt_deg: float,
    cmd_max_tilt_deg: float,
    terminal_max_tilt_deg: float,
    h_gate: float,
    v_gate: float,
    use_funnel: bool,
    h_agl: float,
    vz: float,
    rem_est: float,
    d_hat: np.ndarray,
) -> tuple[float | None, np.ndarray]:
    """Compute upright terminal tilt funnel cap and laterally faded DOB vector."""
    if vz < -v_gate and h_agl > h_gate:
        t_gate_kin = 2.0 * (h_agl - h_gate) / max(-vz + v_gate, 1.0)
        t_rem_funnel = min(rem_est, t_gate_kin)
    elif h_agl <= h_gate:
        t_rem_funnel = 0.0
    else:
        t_rem_funnel = rem_est
    term_deg = float(terminal_max_tilt_deg)
    om_plan = max(0.85 * capabilities.cmd_max_angular_rate_deg_s, 1.0)
    t_hold = 2.0 * capabilities.tau_att if use_funnel else 0.0
    t_funnel = max(plan_max_tilt_deg - term_deg, 0.0) / om_plan + t_hold
    funnel_tilt_deg: float | None = (
        min(
            cmd_max_tilt_deg,
            term_deg + om_plan * max(t_rem_funnel - t_hold, 0.0),
        )
        if use_funnel
        else None
    )
    s_lat = min(max((t_rem_funnel - 0.5 * t_funnel) / max(0.5 * t_funnel, 0.5), 0.0), 1.0)
    dob_for_track = np.array([d_hat[0] * s_lat, d_hat[1] * s_lat, d_hat[2]], dtype=float)
    return funnel_tilt_deg, dob_for_track
