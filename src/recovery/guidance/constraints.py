"""Aerospace propulsion and flight-envelope constraints plus a stateful guard.

This module is pure (NumPy + stdlib only, zero kRPC imports).  It defines the
single source of truth for real-world VTVL constraints shared across trajectory
planners (:mod:`recovery.guidance.gfold`, :mod:`recovery.guidance.scvx`),
trackers, terminal touchdown laws, and the per-tick command guard:

* :class:`PropulsionConstraints` — throttle floor/ceiling, turbopump slew rate,
  and restart discipline.
* :class:`FlightEnvelope` — body tilt limit from local vertical, planning
  margin, terminal upright limit, glide-slope cone, angular slew rate, and
  ascent/descent/touchdown speed limits.
* :func:`allocate_accel` — vertical-priority thrust-vector allocation inside a
  throttle annulus and tilt cone.
* :class:`CommandGuard` — stateful per-tick filter enforcing tilt cone, SLERP
  body-rate limit, throttle band, and throttle slew rate.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

Vec3 = tuple[float, float, float]

_UP = np.array([0.0, 0.0, 1.0], dtype=float)
_EPS = 1e-9


@dataclass(frozen=True)
class PropulsionConstraints:
    """Engine throttle and restart constraints modeled on real VTVL boosters.

    Defaults reflect modern deep-throttling methalox/kerolox landing engines
    (e.g. Merlin 1D / TQ-12A / BE-4) and G-FOLD conventions:

    * 40% minimum stable throttle (combustion/film-cooling floor)
    * 95% maximum rated throttle (5% structural/turbopump margin)
    * 1.5 throttle-fraction/s slew limit (turbopump transient limit)
    * 1 restart budget (disciplined reignition policy)
    """

    min_throttle: float = 0.40
    """Minimum stable throttle fraction when the engine is lit (0..1)."""

    max_throttle: float = 0.95
    """Maximum rated throttle fraction (0..1)."""

    max_throttle_rate: float = 1.5
    """Maximum throttle slew rate (fraction / s) while continuously lit."""

    max_restarts: int = 1
    """Allowed in-flight engine restarts after initial ignition."""

    def __post_init__(self) -> None:
        if not 0.0 <= self.min_throttle < self.max_throttle <= 1.0:
            raise ValueError(
                "require 0.0 <= min_throttle < max_throttle <= 1.0, got "
                f"min={self.min_throttle}, max={self.max_throttle}"
            )
        if not math.isfinite(self.max_throttle_rate) or self.max_throttle_rate <= 0.0:
            raise ValueError(
                f"max_throttle_rate must be positive and finite, got {self.max_throttle_rate}"
            )
        if self.max_restarts < 0:
            raise ValueError(f"max_restarts must be >= 0, got {self.max_restarts}")

    def planning_bounds(self, margin: float = 0.02) -> tuple[float, float]:
        """Return ``(t_min_plan, t_max_plan)`` inset by *margin* for feedback.

        If ``margin`` would collapse or invert the interval, it is shrunk so
        the planning band retains at least half of the physical band width.
        """
        m = max(float(margin), 0.0)
        span = self.max_throttle - self.min_throttle
        effective = min(m, 0.25 * span)
        return (self.min_throttle + effective, self.max_throttle - effective)


@dataclass(frozen=True)
class FlightEnvelope:
    """Attitude, corridor, and kinematic limits for VTVL flight.

    All angles are in degrees measured from the local vertical (``+z`` in the
    target frame).  The planner uses :attr:`plan_max_tilt_deg` (strictly inside
    :attr:`max_tilt_deg`) so closed-loop tracking and autopilot lag stay inside
    the hard structural/controllability envelope.
    """

    max_tilt_deg: float = 15.0
    """Hard maximum angle between the thrust axis and local vertical (deg)."""

    plan_tilt_margin_deg: float = 2.5
    """Safety margin subtracted from :attr:`max_tilt_deg` for planning (deg)."""

    terminal_max_tilt_deg: float = 2.0
    """Maximum tilt allowed during final touchdown alignment (deg)."""

    glide_slope_deg: float = 45.0
    """Half-angle of the approach cone about local vertical (deg)."""

    max_angular_rate_deg_s: float = 12.0
    """Maximum commanded pitch/yaw slew rate (deg/s)."""

    max_ascent_speed: float = 80.0
    """Maximum upward speed magnitude (m/s)."""

    max_descent_speed: float = 60.0
    """Maximum downward speed magnitude (m/s)."""

    touchdown_speed: float = 0.8
    """Target vertical touchdown speed magnitude (m/s)."""

    def __post_init__(self) -> None:
        if not 0.0 < self.max_tilt_deg < 89.0:
            raise ValueError(f"max_tilt_deg must be in (0, 89), got {self.max_tilt_deg}")
        if not 0.0 <= self.plan_tilt_margin_deg < self.max_tilt_deg:
            raise ValueError(
                "plan_tilt_margin_deg must be in [0, max_tilt_deg), got "
                f"{self.plan_tilt_margin_deg}"
            )
        if not 0.0 < self.terminal_max_tilt_deg <= self.max_tilt_deg:
            raise ValueError(
                "terminal_max_tilt_deg must be in (0, max_tilt_deg], got "
                f"{self.terminal_max_tilt_deg}"
            )
        if not 0.0 < self.glide_slope_deg < 89.0:
            raise ValueError(
                f"glide_slope_deg must be in (0, 89), got {self.glide_slope_deg}"
            )
        if not math.isfinite(self.max_angular_rate_deg_s) or self.max_angular_rate_deg_s <= 0.0:
            raise ValueError(
                "max_angular_rate_deg_s must be positive and finite, got "
                f"{self.max_angular_rate_deg_s}"
            )
        for name in ("max_ascent_speed", "max_descent_speed", "touchdown_speed"):
            val = float(getattr(self, name))
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} must be positive and finite, got {val}")

    @property
    def plan_max_tilt_deg(self) -> float:
        """Tilt ceiling passed to trajectory planners (deg)."""
        return self.max_tilt_deg - self.plan_tilt_margin_deg


@dataclass(frozen=True)
class GuardedCommand:
    """One constraint-enforced command emitted by :class:`CommandGuard`."""

    throttle: float
    """Commanded throttle fraction (0.0 when unlit, else within [min, max])."""

    nose: Vec3
    """Unit nose/thrust direction in the target frame."""

    tilt_deg: float
    """Angle between :attr:`nose` and local vertical ``+z`` (deg)."""

    tilt_clamped: bool
    """``True`` if the raw direction exceeded the active tilt cone."""

    throttle_clamped: bool
    """``True`` if the raw throttle was clamped into ``[min, max]`` or slew-limited."""

    slew_limited: bool
    """``True`` if the nose direction was rate-limited by angular-rate SLERP."""


def _unit_or_up(vector: Sequence[float] | np.ndarray) -> np.ndarray:
    arr = np.asarray(vector, dtype=float)
    if arr.shape != (3,) or not np.all(np.isfinite(arr)):
        return _UP.copy()
    norm = float(np.linalg.norm(arr))
    if norm <= _EPS:
        return _UP.copy()
    return arr / norm


def _clamp_to_cone(direction: np.ndarray, max_tilt_deg: float) -> tuple[np.ndarray, bool]:
    """Project unit *direction* into the upward cone ``tilt <= max_tilt_deg``."""
    unit = _unit_or_up(direction)
    min_z = math.cos(math.radians(max_tilt_deg))
    if float(unit[2]) >= min_z - 1e-12:
        return unit, False
    horiz = unit[:2]
    h_norm = float(np.linalg.norm(horiz))
    if h_norm <= _EPS:
        return _UP.copy(), True
    h_target = math.sqrt(max(1.0 - min_z * min_z, 0.0))
    clamped = np.array(
        [horiz[0] / h_norm * h_target, horiz[1] / h_norm * h_target, min_z],
        dtype=float,
    )
    return _unit_or_up(clamped), True


def _slerp_limited(
    previous: np.ndarray, target: np.ndarray, max_angle_rad: float
) -> tuple[np.ndarray, bool]:
    """Rotate *previous* toward *target* by at most *max_angle_rad*."""
    dot = float(np.clip(np.dot(previous, target), -1.0, 1.0))
    angle = math.acos(dot)
    if angle <= max_angle_rad + 1e-12:
        return target, False
    if angle <= _EPS:
        return target, False
    if angle > math.pi - 1e-6:
        # Opposite vectors: pick an arbitrary perpendicular axis.
        ref = np.array([1.0, 0.0, 0.0]) if abs(previous[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        axis = np.cross(previous, ref)
        axis = axis / max(float(np.linalg.norm(axis)), _EPS)
        out = math.cos(max_angle_rad) * previous + math.sin(max_angle_rad) * axis
        return _unit_or_up(out), True
    t = max_angle_rad / angle
    sin_a = math.sin(angle)
    out = (
        math.sin((1.0 - t) * angle) * previous + math.sin(t * angle) * target
    ) / sin_a
    return _unit_or_up(out), True


def tilt_angle_deg(direction: Sequence[float] | np.ndarray) -> float:
    """Angle in degrees between *direction* and local vertical ``+z``."""
    unit = _unit_or_up(direction)
    return math.degrees(math.acos(float(np.clip(unit[2], -1.0, 1.0))))


def allocate_accel(
    accel_thrust: Sequence[float] | np.ndarray,
    *,
    mass: float,
    available_thrust: float,
    min_throttle: float,
    max_throttle: float,
    max_tilt_deg: float,
) -> tuple[float, np.ndarray, bool, bool]:
    """Allocate a desired thrust-acceleration vector inside engine & tilt limits.

    Vertical acceleration is prioritized over lateral correction so a large
    crossrange error never steals vertical support or tips the rocket past
    *max_tilt_deg*:

    1. Clamp ``az`` to ``[min_a, max_a]`` where ``min_a = min_throttle * T / m``
       and ``max_a = max_throttle * T / m``.
    2. Bound horizontal magnitude by both ``sqrt(max_a^2 - az^2)`` (thrust
       sphere) and ``az * tan(max_tilt_deg)`` (tilt cone).
    3. Compute final throttle magnitude clamped to ``[min_throttle, max_throttle]``.

    Returns ``(throttle, unit_nose, tilt_clamped, throttle_clamped)``.
    """
    if mass <= 0.0 or available_thrust <= 0.0:
        return 0.0, _UP.copy(), False, True

    vec = np.asarray(accel_thrust, dtype=float)
    a_min = float(min_throttle) * float(available_thrust) / float(mass)
    a_max = float(max_throttle) * float(available_thrust) / float(mass)

    throttle_clamped = False
    tilt_clamped = False

    az_raw = float(vec[2])
    az = min(max(az_raw, a_min), a_max)
    if abs(az - az_raw) > 1e-9:
        throttle_clamped = True

    horiz = np.array([float(vec[0]), float(vec[1])], dtype=float)
    h_raw = float(np.linalg.norm(horiz))
    h_thrust_cap = math.sqrt(max(a_max * a_max - az * az, 0.0))
    h_tilt_cap = max(az, 0.0) * math.tan(math.radians(max_tilt_deg))
    h_cap = min(h_thrust_cap, h_tilt_cap)

    if h_raw > h_cap and h_raw > _EPS:
        if h_tilt_cap <= h_thrust_cap + 1e-9:
            tilt_clamped = True
        else:
            throttle_clamped = True
        horiz = horiz * (h_cap / h_raw)

    allocated = np.array([horiz[0], horiz[1], az], dtype=float)
    alloc_mag = float(np.linalg.norm(allocated))
    if alloc_mag <= _EPS:
        return float(min_throttle), _UP.copy(), tilt_clamped, True

    unit_nose = allocated / alloc_mag
    unit_nose, cone_clamped = _clamp_to_cone(unit_nose, max_tilt_deg)
    tilt_clamped = tilt_clamped or cone_clamped

    throttle_raw = alloc_mag * float(mass) / float(available_thrust)
    throttle = min(max(throttle_raw, float(min_throttle)), float(max_throttle))
    if abs(throttle - throttle_raw) > 1e-9:
        throttle_clamped = True

    return float(throttle), unit_nose, tilt_clamped, throttle_clamped


class CommandGuard:
    """Stateful per-vessel filter enforcing propulsion and attitude limits.

    Every command sent to the vessel should pass through :meth:`apply` as the
    final safety layer, guaranteeing:

    * ``nose`` stays inside the upward cone ``tilt <= limit_deg``
    * consecutive ``nose`` vectors respect ``max_angular_rate_deg_s``
    * when ``engine_lit`` is ``False``, throttle is strictly ``0.0``
    * when ``engine_lit`` is ``True``, throttle lies strictly inside
      ``[min_throttle, max_throttle]`` and respects ``max_throttle_rate``
      (snapping cleanly into the valid band on ignition transition)
    """

    def __init__(
        self,
        propulsion: PropulsionConstraints | None = None,
        envelope: FlightEnvelope | None = None,
    ) -> None:
        self._prop = propulsion if propulsion is not None else PropulsionConstraints()
        self._env = envelope if envelope is not None else FlightEnvelope()
        self._prev_nose = _UP.copy()
        self._prev_throttle = 0.0
        self._prev_lit = False

    @property
    def propulsion(self) -> PropulsionConstraints:
        return self._prop

    @property
    def envelope(self) -> FlightEnvelope:
        return self._env

    def reset(
        self,
        *,
        initial_nose: Sequence[float] = (0.0, 0.0, 1.0),
        initial_throttle: float = 0.0,
        engine_lit: bool = False,
    ) -> None:
        """Reset filter memory (call on launch or controller handoff)."""
        clamped_nose, _ = _clamp_to_cone(
            _unit_or_up(initial_nose), self._env.max_tilt_deg
        )
        self._prev_nose = clamped_nose
        if engine_lit:
            self._prev_throttle = min(
                max(float(initial_throttle), self._prop.min_throttle),
                self._prop.max_throttle,
            )
        else:
            self._prev_throttle = 0.0
        self._prev_lit = bool(engine_lit)

    def apply(
        self,
        throttle: float,
        nose: Sequence[float],
        dt: float,
        *,
        engine_lit: bool,
        max_tilt_deg: float | None = None,
    ) -> GuardedCommand:
        """Filter ``(throttle, nose)`` over step *dt* (seconds)."""
        step_dt = max(float(dt), 1e-4)
        limit_deg = self._env.max_tilt_deg
        if max_tilt_deg is not None:
            limit_deg = min(max(float(max_tilt_deg), 0.1), self._env.max_tilt_deg)

        target_nose, tilt_clamped = _clamp_to_cone(_unit_or_up(nose), limit_deg)
        max_angle = math.radians(self._env.max_angular_rate_deg_s) * step_dt
        slewed_nose, slew_limited = _slerp_limited(self._prev_nose, target_nose, max_angle)
        final_nose, post_clamped = _clamp_to_cone(slewed_nose, limit_deg)
        tilt_clamped = tilt_clamped or post_clamped
        self._prev_nose = final_nose

        throttle_clamped = False
        if not engine_lit:
            final_throttle = 0.0
            self._prev_throttle = 0.0
            self._prev_lit = False
        else:
            raw_t = float(throttle)
            if not math.isfinite(raw_t):
                raw_t = self._prop.min_throttle
                throttle_clamped = True
            clamped_t = min(
                max(raw_t, self._prop.min_throttle), self._prop.max_throttle
            )
            if abs(clamped_t - raw_t) > 1e-9:
                throttle_clamped = True
            if self._prev_lit:
                max_delta = self._prop.max_throttle_rate * step_dt
                delta = clamped_t - self._prev_throttle
                if abs(delta) > max_delta:
                    clamped_t = self._prev_throttle + math.copysign(max_delta, delta)
                    clamped_t = min(
                        max(clamped_t, self._prop.min_throttle),
                        self._prop.max_throttle,
                    )
                    throttle_clamped = True
            final_throttle = clamped_t
            self._prev_throttle = final_throttle
            self._prev_lit = True

        return GuardedCommand(
            throttle=float(final_throttle),
            nose=(float(final_nose[0]), float(final_nose[1]), float(final_nose[2])),
            tilt_deg=tilt_angle_deg(final_nose),
            tilt_clamped=tilt_clamped,
            throttle_clamped=throttle_clamped,
            slew_limited=slew_limited,
        )
