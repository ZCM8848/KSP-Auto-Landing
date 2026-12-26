"""VTVL feedback controllers, disturbance observer, and attitude helpers.

Pure NumPy/stdlib module (zero kRPC imports) consumed by
:mod:`recovery.guidance.grasshopper`.
"""

from __future__ import annotations

import math

import numpy as np

from ..specs import BodySpec, DragSpec
from ..types import FlightState
from .ballistics import density_at
from .constraints import (
    FlightEnvelope,
    PropulsionConstraints,
    Vec3,
    VehicleCapabilities,
    allocate_accel,
    clamp_to_cone,
)

_UP = np.array([0.0, 0.0, 1.0], dtype=float)


def available_thrust_of(state: FlightState) -> float:
    """Return active available thrust, falling back to max thrust if zero."""
    return float(
        state.available_thrust if state.available_thrust > 0.0 else state.max_thrust
    )


def coast_aero_nose(vel: np.ndarray, *, max_tilt_deg: float) -> Vec3:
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
    clamped, _ = clamp_to_cone(u, max_tilt_deg)
    return (float(clamped[0]), float(clamped[1]), float(clamped[2]))


def clamp_angle_to_ref(direction: Vec3, ref: Vec3, max_angle_deg: float) -> Vec3:
    """Clamp *direction* within a cone of half-angle *max_angle_deg* around *ref*."""
    d = np.asarray(direction, dtype=float)
    r = np.asarray(ref, dtype=float)
    d_n = float(np.linalg.norm(d))
    r_n = float(np.linalg.norm(r))
    if d_n <= 1e-9 or r_n <= 1e-9 or max_angle_deg >= 180.0:
        return direction
    d = d / d_n
    r = r / r_n
    max_rad = math.radians(max(float(max_angle_deg), 0.0))
    cos_a = float(np.clip(np.dot(d, r), -1.0, 1.0))
    cos_lim = math.cos(max_rad)
    if cos_a >= cos_lim:
        return (float(d[0]), float(d[1]), float(d[2]))
    perp = d - cos_a * r
    perp_n = float(np.linalg.norm(perp))
    if perp_n <= 1e-9:
        return (float(r[0]), float(r[1]), float(r[2]))
    out = cos_lim * r + math.sin(max_rad) * (perp / perp_n)
    out = out / max(float(np.linalg.norm(out)), 1e-12)
    return (float(out[0]), float(out[1]), float(out[2]))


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

    def compute(
        self,
        state: FlightState,
        target: np.ndarray,
        *,
        available_thrust: float | None = None,
    ) -> tuple[float, np.ndarray]:
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        err = np.asarray(target, dtype=float) - pos
        a_xy = self._kp_xy * err[:2] - self._kd_xy * vel[:2]
        a_z = self._g + self._kp_z * float(err[2]) - self._kd_z * float(vel[2])
        avail = (
            available_thrust_of(state)
            if available_thrust is None
            else float(available_thrust)
        )
        throttle, nose, _, _ = allocate_accel(
            np.array([a_xy[0], a_xy[1], a_z], dtype=float),
            mass=float(state.mass),
            available_thrust=avail,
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
        """Taper tilt ceiling from ``entry_tilt_deg`` to ``terminal_max_tilt_deg``,
        then smoothly to ``0.0`` across the final hover flare for upright touchdown.
        """
        low_h = max(self._flare_alt, 0.25 * self._handoff_alt)
        high_h = max(self._handoff_alt, low_h + 1.0)
        h = float(h_agl)
        if h >= low_h:
            frac = min(max((h - low_h) / (high_h - low_h), 0.0), 1.0)
            return self._env.terminal_max_tilt_deg + frac * (
                self._entry_tilt_deg - self._env.terminal_max_tilt_deg
            )
        if self._flare_alt <= 0.0:
            return self._env.terminal_max_tilt_deg
        standup_lo = 0.25 * self._flare_alt
        standup_hi = max(self._flare_alt, standup_lo + 0.5)
        frac_up = min(max((h - standup_lo) / (standup_hi - standup_lo), 0.0), 1.0)
        return self._env.terminal_max_tilt_deg * frac_up

    def compute(
        self,
        state: FlightState,
        *,
        pad_position: np.ndarray,
        h_agl: float,
        available_thrust: float | None = None,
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
            a_ff = max(v_dn * v_dn - self._env.touchdown_speed**2, 0.0) / max(
                2.0 * h_eff, 0.5
            )
        else:
            a_ff = 0.0
        a_z = self._g + a_ff + self._kz * (v_target - float(vel[2]))
        r_xy = pos[:2] - pad_position[:2]
        a_xy = -self._kp_xy * r_xy - self._kd_xy * vel[:2]
        limit_deg = self.tilt_limit_deg(h_agl)
        avail = (
            available_thrust_of(state)
            if available_thrust is None
            else float(available_thrust)
        )
        throttle, nose, _, _ = allocate_accel(
            np.array([a_xy[0], a_xy[1], a_z], dtype=float),
            mass=float(state.mass),
            available_thrust=avail,
            min_throttle=self._prop.min_throttle,
            max_throttle=self._prop.max_throttle,
            max_tilt_deg=limit_deg,
        )
        return throttle, nose, limit_deg


class DisturbanceObserver:
    """First-order low-pass acceleration-residual observer for powered descent."""

    def __init__(self, body: BodySpec, drag: DragSpec | None) -> None:
        self._body = body
        self._drag = drag
        self._prev_ut: float | None = None
        self._prev_vel: np.ndarray | None = None
        self._a_dist_hat: np.ndarray = np.zeros(3, dtype=float)

    @property
    def estimate(self) -> np.ndarray:
        """Current filtered disturbance acceleration estimate (m/s^2)."""
        return self._a_dist_hat.copy()

    def reset(self) -> None:
        self._prev_ut = None
        self._prev_vel = None
        self._a_dist_hat = np.zeros(3, dtype=float)

    def update(
        self,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        now_ut: float,
        caps: VehicleCapabilities,
    ) -> None:
        if self._prev_ut is None or self._prev_vel is None:
            self._prev_ut = now_ut
            self._prev_vel = vel.copy()
            return
        ut_dt = now_ut - self._prev_ut
        if ut_dt < 0.015:
            return
        a_meas = (vel - self._prev_vel) / ut_dt
        self._prev_ut = now_ut
        self._prev_vel = vel.copy()

        mass = float(state.mass)
        if float(state.thrust) <= 0.0 or mass <= 1.0:
            return
        center = np.asarray(self._body.body_center, dtype=float)
        d = pos - center
        dist = float(np.linalg.norm(d))
        if dist <= 1.0:
            return
        g_vec = -float(self._body.mu) * d / (dist * dist * dist)
        omega_p = np.asarray(self._body.omega, dtype=float)
        a_rot = -2.0 * np.cross(omega_p, vel) - np.cross(omega_p, np.cross(omega_p, d))
        a_drag = np.zeros(3, dtype=float)
        if (
            self._drag is not None
            and self._drag.cd_area is not None
            and self._drag.cd_area > 0.0
        ):
            rho = density_at(self._drag, pos)
            spd = float(np.linalg.norm(vel))
            if rho > 0.0 and spd > 1e-6:
                a_drag = -0.5 * rho * float(self._drag.cd_area) * spd * vel / mass
        dir_arr = np.asarray(state.direction, dtype=float)
        dir_n = float(np.linalg.norm(dir_arr))
        nose_meas = dir_arr / dir_n if dir_n > 1e-6 else _UP
        a_thr = (float(state.thrust) / mass) * nose_meas
        a_res = a_meas - (g_vec + a_rot + a_drag + a_thr)
        if float(np.linalg.norm(a_res)) > 2.0 * caps.gravity:
            return
        tau_dob = max(2.0 * caps.tau_att, 0.5)
        alpha_dob = ut_dt / (tau_dob + ut_dt)
        self._a_dist_hat = (1.0 - alpha_dob) * self._a_dist_hat + alpha_dob * a_res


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

    Returns ``None`` when above the gate velocity threshold (not descending
    faster than ``v_gate``), at/below ``h_gate``, or with zero available thrust.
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

