"""Terminal guidance laws: cubic polynomial profile and vertical touchdown flare."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from ...types import FlightState
from ..constraints import (
    FlightEnvelope,
    PropulsionConstraints,
    allocate_accel,
    clamp_to_cone,
)
from ..plan import GuidanceCommand, TerminalTarget, Vec3
from .tracking import available_thrust_of

if TYPE_CHECKING:
    from .tuning import LandingTuning

#: Numerical threshold below which the commanded acceleration is treated as
#: zero (m/s²).  Pure floating-point guard, far below any real acceleration.
ACCEL_EPS = 1e-9


@dataclass(frozen=True, slots=True)
class PolynomialConfig:
    """Policy for the terminal polynomial guidance."""

    min_time_to_go: float = 5.0
    """Lower bound on the time-to-go (s): avoids an unbounded acceleration
    command when the vessel is very close to the target."""

    time_to_go_gain: float = 2.0
    """Multiplier on the range/closing-speed estimate.  A value > 1 makes the
    profile more conservative (slower final approach)."""

    min_closing_speed: float = 1e-3
    """Speed floor (m/s) used when estimating the time-to-go at rest."""

    max_tilt_deg: float = 30.0
    """Hard limit on the commanded thrust tilt from local vertical (deg)."""

    min_throttle: float = 0.0
    """Lower throttle bound enforced while the engine is burning."""

    max_throttle: float = 1.0
    """Upper throttle bound enforced while the engine is burning."""


class PolynomialTerminalGuidance:
    """Cubic terminal guidance to a position/velocity target.

    For ``r(t) = r0 + v0 t + a2 t² + a3 t³`` satisfying ``r(T) = rf`` and
    ``v(T) = vf``, the initial acceleration is
    ``a(0) = -6 (r0 - rf) / T² - 4 v0 / T - 2 vf / T``.
    """

    def __init__(self, config: PolynomialConfig | None = None) -> None:
        self._config = config if config is not None else PolynomialConfig()

    def command(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        gravity: Sequence[float],
        available_thrust: float,
        time_to_go: float | None = None,
    ) -> GuidanceCommand:
        """Return the terminal thrust command for *state*."""
        position = np.asarray(state.position, dtype=float)
        velocity = np.asarray(state.velocity, dtype=float)
        target_position = np.asarray(target.position, dtype=float)
        target_velocity = np.asarray(target.velocity, dtype=float)
        gravity_vec = np.asarray(gravity, dtype=float)

        if time_to_go is None:
            time_to_go = self._estimate_time_to_go(
                position, velocity, target_position, target_velocity
            )
        if not np.isfinite(time_to_go) or time_to_go <= 0.0:
            raise ValueError(f"time_to_go must be positive and finite, got {time_to_go}")

        accel_cmd = (
            -6.0 * (position - target_position) / (time_to_go * time_to_go)
            - 4.0 * velocity / time_to_go
            - 2.0 * target_velocity / time_to_go
        )
        accel_thrust = accel_cmd - gravity_vec
        mass = float(state.mass)
        if mass > 0.0 and available_thrust > 0.0:
            accel_max = float(available_thrust) / mass
            vertical = float(accel_thrust[2])
            if abs(vertical) >= accel_max:
                accel_thrust[2] = math.copysign(accel_max, vertical)
                accel_thrust[0] = 0.0
                accel_thrust[1] = 0.0
            else:
                remaining = math.sqrt(max(accel_max * accel_max - vertical * vertical, 0.0))
                horizontal = accel_thrust[:2]
                horizontal_norm = float(np.linalg.norm(horizontal))
                if horizontal_norm > remaining > 0.0:
                    accel_thrust[:2] = horizontal * (remaining / horizontal_norm)

            vertical = float(accel_thrust[2])
            if vertical <= 0.0:
                accel_thrust[:] = 0.0
            else:
                orig_mag = float(np.linalg.norm(accel_thrust))
                if orig_mag > ACCEL_EPS:
                    unit_clamped, was_clamped = clamp_to_cone(
                        accel_thrust, self._config.max_tilt_deg
                    )
                    if was_clamped:
                        scale = vertical / max(float(unit_clamped[2]), 1e-12)
                        accel_thrust = unit_clamped * scale
        magnitude = float(np.linalg.norm(accel_thrust))

        if magnitude <= ACCEL_EPS or available_thrust <= 0.0 or mass <= 0.0:
            coast_nose = (
                _unit(target_velocity)
                if np.linalg.norm(target_velocity) > 0.0
                else (0.0, 0.0, 1.0)
            )
            return GuidanceCommand(
                throttle=0.0,
                nose=coast_nose,
                thrust=(0.0, 0.0, 0.0),
                status="coast",
            )

        unit = accel_thrust / magnitude
        throttle_raw = mass * magnitude / float(available_thrust)
        throttle = min(
            max(throttle_raw, self._config.min_throttle),
            self._config.max_throttle,
        )
        applied_mag = throttle * float(available_thrust)
        force = tuple(float(component) * applied_mag for component in unit)
        return GuidanceCommand(
            throttle=throttle,
            nose=(float(unit[0]), float(unit[1]), float(unit[2])),
            thrust=(force[0], force[1], force[2]),
            status="terminal",
        )

    def _estimate_time_to_go(
        self,
        position: np.ndarray,
        velocity: np.ndarray,
        target_position: np.ndarray,
        target_velocity: np.ndarray,
    ) -> float:
        """Estimate T from **vertical** range and speed."""
        altitude = float(position[2] - target_position[2])
        if altitude <= 0.0:
            return self._config.min_time_to_go
        vertical_speed = abs(float(velocity[2] - target_velocity[2]))
        vertical_speed = max(vertical_speed, self._config.min_closing_speed)
        return max(
            self._config.min_time_to_go,
            self._config.time_to_go_gain * altitude / vertical_speed,
        )


def _unit(vector: np.ndarray) -> Vec3:
    """Return *vector* normalised, or local up if it is zero."""
    norm = float(np.linalg.norm(vector))
    if norm <= ACCEL_EPS:
        return (0.0, 0.0, 1.0)
    return (float(vector[0] / norm), float(vector[1] / norm), float(vector[2] / norm))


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
        self.configure(
            gravity=gravity,
            handoff_alt=handoff_alt,
            decel=decel,
            flare_alt=flare_alt,
            max_vz=max_vz,
            kz=kz,
            kp_xy=kp_xy,
            kd_xy=kd_xy,
            entry_tilt_deg=entry_tilt_deg,
        )

    @classmethod
    def from_tuning(
        cls,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        tuning: LandingTuning,
    ) -> TerminalTouchdownController:
        """Construct a :class:`TerminalTouchdownController` from :class:`LandingTuning`."""
        max_vz = max(tuning.v_gate * 1.25, envelope.touchdown_speed * 2.0)
        return cls(
            propulsion=propulsion,
            envelope=envelope,
            gravity=tuning.capabilities.gravity,
            handoff_alt=tuning.h_gate,
            decel=tuning.a_term,
            flare_alt=tuning.h_flare,
            max_vz=max_vz,
            kz=tuning.terminal_kz,
            kp_xy=tuning.terminal_kp_xy,
            kd_xy=tuning.terminal_kd_xy,
            entry_tilt_deg=tuning.terminal_entry_tilt_deg,
        )

    def apply_tuning(self, tuning: LandingTuning) -> None:
        """Update terminal gate, flare, and gains from :class:`LandingTuning`."""
        max_vz = max(tuning.v_gate * 1.25, self._env.touchdown_speed * 2.0)
        self.configure(
            gravity=tuning.capabilities.gravity,
            handoff_alt=tuning.h_gate,
            decel=tuning.a_term,
            flare_alt=tuning.h_flare,
            max_vz=max_vz,
            kz=tuning.terminal_kz,
            kp_xy=tuning.terminal_kp_xy,
            kd_xy=tuning.terminal_kd_xy,
            entry_tilt_deg=tuning.terminal_entry_tilt_deg,
        )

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
