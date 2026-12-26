"""Closed-loop trajectory tracking, hover control, and attitude helpers."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np

from ...types import FlightState
from ..constraints import (
    FlightEnvelope,
    PropulsionConstraints,
    Vec3,
    allocate_accel,
    clamp_to_cone,
)
from ..plan import Plan

if TYPE_CHECKING:
    from .tuning import LandingTuning

_UP = np.array([0.0, 0.0, 1.0], dtype=float)


def available_thrust_of(state: FlightState) -> float:
    """Return active available thrust, falling back to max thrust if zero."""
    return float(
        state.available_thrust if state.available_thrust > 0.0 else state.max_thrust
    )


def coast_aero_nose(vel: np.ndarray, *, max_tilt_deg: float) -> Vec3:
    """Compute a zero-AoA aerodynamic attitude clamped inside *max_tilt_deg*.

    Holds prograde while ascending and retrograde while descending so top
    grid fins stabilize at near-zero angle of attack. Clamps to *max_tilt_deg*
    *before* blending on vertical speed ``|vz|`` so point-to-point hops with
    nonzero horizontal velocity ramp smoothly across apogee instead of
    snapping to the tilt cone ceiling.
    """
    speed = float(np.linalg.norm(vel))
    vz = float(vel[2])
    abs_vz = abs(vz)
    if speed <= 1e-6 or abs_vz <= 15.0:
        return (0.0, 0.0, 1.0)
    u = (vel / speed) if vz > 0.0 else (-vel / speed)
    u, _ = clamp_to_cone(u, max_tilt_deg)
    if abs_vz < 65.0:
        alpha = (abs_vz - 15.0) / 50.0
        u = (1.0 - alpha) * _UP + alpha * u
        u = u / max(float(np.linalg.norm(u)), 1e-12)
    return (float(u[0]), float(u[1]), float(u[2]))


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
        self.configure(
            gravity=gravity,
            kp_xy=kp_xy,
            kd_xy=kd_xy,
            kp_z=kp_z,
            kd_z=kd_z,
            max_tilt_deg=(
                float(max_tilt_deg) if max_tilt_deg is not None else envelope.plan_max_tilt_deg
            ),
        )

    @classmethod
    def from_tuning(
        cls,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        tuning: LandingTuning,
    ) -> HoverController:
        """Construct a :class:`HoverController` from derived :class:`LandingTuning`."""
        return cls(
            propulsion=propulsion,
            envelope=envelope,
            gravity=tuning.capabilities.gravity,
            kp_xy=tuning.hover_kp_xy,
            kd_xy=tuning.hover_kd_xy,
            kp_z=tuning.hover_kp_z,
            kd_z=tuning.hover_kd_z,
            max_tilt_deg=tuning.plan_max_tilt_deg,
        )

    def apply_tuning(self, tuning: LandingTuning) -> None:
        """Update gains and tilt ceiling from derived :class:`LandingTuning`."""
        self.configure(
            gravity=tuning.capabilities.gravity,
            kp_xy=tuning.hover_kp_xy,
            kd_xy=tuning.hover_kd_xy,
            kp_z=tuning.hover_kp_z,
            kd_z=tuning.hover_kd_z,
            max_tilt_deg=tuning.plan_max_tilt_deg,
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


class PlanTrackingController:
    """Feedforward + PD + DOB trajectory tracker honoring propulsion & tilt limits."""

    def __init__(
        self,
        *,
        propulsion: PropulsionConstraints,
        gravity: float,
        kp_xy: float,
        kd_xy: float,
        kp_z: float,
        kd_z: float,
        max_fb_xy: float,
        max_fb_z: float,
        cmd_max_tilt_deg: float,
        a_lat_plan: float,
    ) -> None:
        self._prop = propulsion
        self.configure(
            gravity=gravity,
            kp_xy=kp_xy,
            kd_xy=kd_xy,
            kp_z=kp_z,
            kd_z=kd_z,
            max_fb_xy=max_fb_xy,
            max_fb_z=max_fb_z,
            cmd_max_tilt_deg=cmd_max_tilt_deg,
            a_lat_plan=a_lat_plan,
        )

    @classmethod
    def from_tuning(
        cls,
        propulsion: PropulsionConstraints,
        tuning: LandingTuning,
    ) -> PlanTrackingController:
        """Construct a :class:`PlanTrackingController` from derived :class:`LandingTuning`."""
        return cls(
            propulsion=propulsion,
            gravity=tuning.capabilities.gravity,
            kp_xy=tuning.kp_xy,
            kd_xy=tuning.kd_xy,
            kp_z=tuning.kp_z,
            kd_z=tuning.kd_z,
            max_fb_xy=tuning.max_fb_xy,
            max_fb_z=tuning.max_fb_z,
            cmd_max_tilt_deg=tuning.cmd_max_tilt_deg,
            a_lat_plan=tuning.capabilities.a_lat_plan,
        )

    def apply_tuning(self, tuning: LandingTuning) -> None:
        """Update gains and authority limits from derived :class:`LandingTuning`."""
        self.configure(
            gravity=tuning.capabilities.gravity,
            kp_xy=tuning.kp_xy,
            kd_xy=tuning.kd_xy,
            kp_z=tuning.kp_z,
            kd_z=tuning.kd_z,
            max_fb_xy=tuning.max_fb_xy,
            max_fb_z=tuning.max_fb_z,
            cmd_max_tilt_deg=tuning.cmd_max_tilt_deg,
            a_lat_plan=tuning.capabilities.a_lat_plan,
        )

    def configure(
        self,
        *,
        gravity: float,
        kp_xy: float,
        kd_xy: float,
        kp_z: float,
        kd_z: float,
        max_fb_xy: float,
        max_fb_z: float,
        cmd_max_tilt_deg: float,
        a_lat_plan: float,
    ) -> None:
        self._g = float(gravity)
        self._kp_xy = float(kp_xy)
        self._kd_xy = float(kd_xy)
        self._kp_z = float(kp_z)
        self._kd_z = float(kd_z)
        self._max_fb_xy = float(max_fb_xy)
        self._max_fb_z = float(max_fb_z)
        self._cmd_max_tilt_deg = float(cmd_max_tilt_deg)
        self._a_lat_plan = float(a_lat_plan)

    def compute(
        self,
        plan: Plan,
        state: FlightState,
        *,
        available_thrust: float,
        max_tilt_deg: float | None = None,
        min_accel_z: float | None = None,
        disturbance_accel: np.ndarray | None = None,
    ) -> tuple[float, np.ndarray, Vec3, Vec3]:
        """Track *plan* at ``state.ut`` and return ``(throttle, nose, des_p, des_v)``."""
        elapsed = max(0.0, float(state.ut) - float(plan.t0_ut))
        des_p, des_v, _ = plan.state_at(elapsed)
        ff_thrust = plan.thrust_at(elapsed)
        mass = max(float(state.mass), 1.0)
        a_ff = ff_thrust / mass

        err_p = des_p - np.asarray(state.position, dtype=float)
        err_v = des_v - np.asarray(state.velocity, dtype=float)
        a_fb_xy = self._kp_xy * err_p[:2] + self._kd_xy * err_v[:2]
        fb_xy_norm = float(np.linalg.norm(a_fb_xy))
        if fb_xy_norm > self._max_fb_xy and fb_xy_norm > 1e-9:
            a_fb_xy = a_fb_xy * (self._max_fb_xy / fb_xy_norm)
        a_fb_z = float(
            np.clip(
                self._kp_z * float(err_p[2]) + self._kd_z * float(err_v[2]),
                -self._max_fb_z,
                self._max_fb_z,
            )
        )
        total_a = a_ff + np.array([a_fb_xy[0], a_fb_xy[1], a_fb_z], dtype=float)
        if disturbance_accel is not None:
            d_xy = 0.55 * np.asarray(disturbance_accel[:2], dtype=float)
            d_xy_norm = float(np.linalg.norm(d_xy))
            d_xy_max = 0.45 * self._a_lat_plan
            if d_xy_norm > d_xy_max and d_xy_norm > 1e-9:
                d_xy = d_xy * (d_xy_max / d_xy_norm)
            d_z = float(
                np.clip(
                    0.70 * float(disturbance_accel[2]),
                    -0.35 * self._g,
                    0.35 * self._g,
                )
            )
            total_a = total_a - np.array([d_xy[0], d_xy[1], d_z], dtype=float)
        if min_accel_z is not None:
            total_a[2] = max(float(total_a[2]), float(min_accel_z))

        limit_deg = (
            self._cmd_max_tilt_deg
            if max_tilt_deg is None
            else min(float(max_tilt_deg), self._cmd_max_tilt_deg)
        )
        throttle, nose, _, _ = allocate_accel(
            total_a,
            mass=mass,
            available_thrust=float(available_thrust),
            min_throttle=self._prop.min_throttle,
            max_throttle=self._prop.max_throttle,
            max_tilt_deg=limit_deg,
        )
        return (
            throttle,
            nose,
            (float(des_p[0]), float(des_p[1]), float(des_p[2])),
            (float(des_v[0]), float(des_v[1]), float(des_v[2])),
        )
