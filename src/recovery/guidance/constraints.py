"""Aerospace propulsion and flight-envelope constraints plus a stateful guard.

This module is pure (NumPy + stdlib only, zero kRPC imports).  It defines the
single source of truth for real-world VTVL constraints shared across trajectory
planners (:mod:`recovery.guidance.planning.pdg`),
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

from ..specs import BodySpec
from ..types import FlightState, TorquePair

Vec3 = tuple[float, float, float]

_UP = np.array([0.0, 0.0, 1.0], dtype=float)
_EPS = 1e-9
_G0 = 9.80665


@dataclass(frozen=True, slots=True)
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


@dataclass(frozen=True, slots=True)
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

    max_ascent_speed: float | None = None
    """Optional maximum upward speed magnitude (m/s), or ``None`` for unbounded."""

    max_descent_speed: float | None = None
    """Optional maximum downward speed magnitude (m/s), or ``None`` for unbounded."""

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
        for name in ("max_ascent_speed", "max_descent_speed"):
            opt_val = getattr(self, name)
            if opt_val is not None:
                val = float(opt_val)
                if not math.isfinite(val) or val <= 0.0:
                    raise ValueError(f"{name} must be positive and finite, got {val}")
        td = float(self.touchdown_speed)
        if not math.isfinite(td) or td <= 0.0:
            raise ValueError(f"touchdown_speed must be positive and finite, got {td}")

    @property
    def plan_max_tilt_deg(self) -> float:
        """Tilt ceiling passed to trajectory planners (deg)."""
        return self.max_tilt_deg - self.plan_tilt_margin_deg


def _axis_torque(pair: TorquePair, index: int) -> float:
    neg = (pair.negative.x, pair.negative.y, pair.negative.z)[index]
    pos = (pair.positive.x, pair.positive.y, pair.positive.z)[index]
    return max(abs(float(neg)), abs(float(pos)))


@dataclass(frozen=True, slots=True)
class VehicleCapabilities:
    """Physics-derived acceleration, attitude, and lag scales for any rocket.

    All fields are computed from the live :class:`FlightState`,
    :class:`BodySpec`, :class:`PropulsionConstraints`, and
    :class:`FlightEnvelope` with zero vehicle-specific magic numbers.
    """

    gravity: float
    mass: float
    dry_mass: float
    available_thrust: float
    isp: float
    exhaust_velocity: float
    a_min: float
    a_max: float
    a_min_plan: float
    a_max_plan: float
    twr_min: float
    twr_max: float
    can_hover: bool
    alpha_att_powered: float
    alpha_att_min_powered: float
    alpha_att_coast: float
    cmd_max_angular_rate_deg_s: float
    coast_max_angular_rate_deg_s: float
    t_brake: float
    autopilot_smoothing_s: float
    autopilot_attenuation_deg: float
    tau_att: float
    tau_thr: float
    cmd_tilt_margin_deg: float
    cmd_max_tilt_deg: float
    plan_max_tilt_deg: float
    a_brake_plan: float
    a_brake_max: float
    a_nom: float
    a_lat_plan: float
    a_lat_term: float

    @classmethod
    def from_state(
        cls,
        body: BodySpec,
        state: FlightState,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        *,
        throttle_margin: float = 0.02,
        autopilot_smoothing_s: float | None = None,
        powered_pitch_torque_nm: float | None = None,
    ) -> VehicleCapabilities:
        """Derive vehicle control capabilities from live telemetry and specs."""
        center = np.asarray(body.body_center, dtype=float)
        pos = np.asarray(state.position, dtype=float)
        r = float(np.linalg.norm(pos - center))
        if body.mu > 0.0 and r > 1.0:
            gravity = float(body.mu) / (r * r)
        else:
            gravity = float(body.surface_gravity)
        gravity = max(gravity, 0.05)

        mass = max(float(state.mass), 1.0)
        dry_mass = max(float(state.dry_mass), 1.0)
        avail = float(
            state.available_thrust if state.available_thrust > 0.0 else state.max_thrust
        )
        avail = max(avail, 1e-6)
        isp = max(float(state.specific_impulse), 1.0)
        ve = isp * _G0

        u_min_plan, u_max_plan = propulsion.planning_bounds(throttle_margin)
        a_min = propulsion.min_throttle * avail / mass
        a_max = propulsion.max_throttle * avail / mass
        a_min_plan = u_min_plan * avail / mass
        a_max_plan = u_max_plan * avail / mass
        twr_min = a_min / gravity
        twr_max = a_max / gravity
        can_hover = bool(a_min_plan < gravity < a_max_plan)

        # KSP vessel frame: +X pitch, +Y roll/nose, +Z yaw.
        moi = state.moment_of_inertia
        ix = float(moi.x)
        iz = float(moi.z)
        if ix > 0.0 and iz > 0.0:
            no_eng = (
                state.available_reaction_wheel_torque,
                state.available_rcs_torque,
                state.available_control_surface_torque,
            )
            all_pairs = (*no_eng, state.available_engine_torque)
            tau_cst_x = sum(_axis_torque(p, 0) for p in no_eng)
            tau_cst_z = sum(_axis_torque(p, 2) for p in no_eng)
            tau_pow_x = max(
                sum(_axis_torque(p, 0) for p in all_pairs),
                float(powered_pitch_torque_nm or 0.0),
            )
            tau_pow_z = max(
                sum(_axis_torque(p, 2) for p in all_pairs),
                float(powered_pitch_torque_nm or 0.0),
            )
            tau_eng_x = max(
                _axis_torque(state.available_engine_torque, 0),
                max(float(powered_pitch_torque_nm or 0.0) - tau_cst_x, 0.0),
            )
            tau_eng_z = max(
                _axis_torque(state.available_engine_torque, 2),
                max(float(powered_pitch_torque_nm or 0.0) - tau_cst_z, 0.0),
            )
            tau_pow_min_x = tau_cst_x + propulsion.min_throttle * tau_eng_x
            tau_pow_min_z = tau_cst_z + propulsion.min_throttle * tau_eng_z
            alpha_att_powered = min(tau_pow_x / ix, tau_pow_z / iz)
            alpha_att_min_powered = min(tau_pow_min_x / ix, tau_pow_min_z / iz)
            alpha_att_coast = min(tau_cst_x / ix, tau_cst_z / iz)
        else:
            alpha_att_powered = 0.0
            alpha_att_min_powered = 0.0
            alpha_att_coast = 0.0

        # Bound commanded slew rate so rotational stopping overshoot at min_throttle
        # stays within half of the planning tilt margin.
        overshoot_rad = math.radians(max(0.5 * envelope.plan_tilt_margin_deg, 1.0))
        if alpha_att_min_powered > 0.0:
            omega_safe_deg_s = math.degrees(
                math.sqrt(2.0 * alpha_att_min_powered * overshoot_rad)
            )
            cmd_max_angular_rate_deg_s = min(
                envelope.max_angular_rate_deg_s, max(omega_safe_deg_s, 3.0)
            )
        else:
            cmd_max_angular_rate_deg_s = envelope.max_angular_rate_deg_s

        coast_overshoot_rad = math.radians(max(envelope.plan_tilt_margin_deg, 1.5))
        if alpha_att_coast > 0.0:
            omega_coast_deg_s = math.degrees(
                math.sqrt(2.0 * alpha_att_coast * coast_overshoot_rad)
            )
            coast_max_angular_rate_deg_s = min(
                cmd_max_angular_rate_deg_s, max(omega_coast_deg_s, 3.0)
            )
        else:
            coast_max_angular_rate_deg_s = cmd_max_angular_rate_deg_s

        omega_rad = math.radians(cmd_max_angular_rate_deg_s)
        alpha_ref = (
            0.5 * (alpha_att_powered + alpha_att_min_powered)
            if alpha_att_powered > 0.0
            else 0.0
        )
        if alpha_ref > 0.0:
            t_brake = omega_rad / (2.0 * alpha_ref)
            t_smooth = (
                float(autopilot_smoothing_s)
                if autopilot_smoothing_s is not None
                else min(max(2.0 * t_brake, 0.08), 0.25)
            )
            t_smooth = max(t_smooth, 0.0)
            tau_att = min(max(t_brake + t_smooth, 0.10), 1.50)
        else:
            t_brake = 0.5 * math.radians(envelope.terminal_max_tilt_deg) / max(omega_rad, 1e-3)
            t_smooth = (
                float(autopilot_smoothing_s)
                if autopilot_smoothing_s is not None
                else min(max(t_brake, 0.08), 0.20)
            )
            t_smooth = max(t_smooth, 0.0)
            tau_att = max(t_brake + t_smooth, 0.12)
        tau_thr = (propulsion.max_throttle - propulsion.min_throttle) / (
            2.0 * propulsion.max_throttle_rate
        )
        # kRPC AutoPilot zeroes target angular velocity below half of
        # pitch_yaw_attenuation_angle; bound it to one coast-authority settling
        # excursion so the deadband stays inside the aerodynamic cliff.
        autopilot_attenuation_deg = (
            min(max(2.0 * math.degrees(alpha_att_coast * tau_att * tau_att), 0.10), 1.0)
            if alpha_att_coast > 0.0
            else 0.15
        )

        t_brake_worst = (
            omega_rad / (2.0 * alpha_att_min_powered)
            if alpha_att_min_powered > 0.0
            else t_brake
        )
        raw_margin = cmd_max_angular_rate_deg_s * (t_brake_worst + t_smooth)
        max_margin = 0.25 * max(envelope.max_tilt_deg - envelope.terminal_max_tilt_deg, 0.0)
        cmd_tilt_margin_deg = min(raw_margin, max_margin)
        cmd_max_tilt_deg = max(
            envelope.max_tilt_deg - cmd_tilt_margin_deg,
            envelope.terminal_max_tilt_deg,
        )
        plan_max_tilt_deg = min(
            envelope.plan_max_tilt_deg,
            max(cmd_max_tilt_deg - 0.5, envelope.terminal_max_tilt_deg),
        )

        a_brake_plan = max(a_max_plan * math.cos(math.radians(plan_max_tilt_deg)) - gravity, 0.0)
        a_brake_max = max(a_max - gravity, 0.0)
        a_nom = max(gravity, a_min)
        a_lat_plan = a_nom * math.tan(math.radians(plan_max_tilt_deg))
        a_lat_term = a_nom * math.tan(math.radians(envelope.terminal_max_tilt_deg))

        return cls(
            gravity=gravity,
            mass=mass,
            dry_mass=dry_mass,
            available_thrust=avail,
            isp=isp,
            exhaust_velocity=ve,
            a_min=a_min,
            a_max=a_max,
            a_min_plan=a_min_plan,
            a_max_plan=a_max_plan,
            twr_min=twr_min,
            twr_max=twr_max,
            can_hover=can_hover,
            alpha_att_powered=alpha_att_powered,
            alpha_att_min_powered=alpha_att_min_powered,
            alpha_att_coast=alpha_att_coast,
            cmd_max_angular_rate_deg_s=cmd_max_angular_rate_deg_s,
            coast_max_angular_rate_deg_s=coast_max_angular_rate_deg_s,
            t_brake=t_brake,
            autopilot_smoothing_s=t_smooth,
            autopilot_attenuation_deg=autopilot_attenuation_deg,
            tau_att=tau_att,
            tau_thr=tau_thr,
            cmd_tilt_margin_deg=cmd_tilt_margin_deg,
            cmd_max_tilt_deg=cmd_max_tilt_deg,
            plan_max_tilt_deg=plan_max_tilt_deg,
            a_brake_plan=a_brake_plan,
            a_brake_max=a_brake_max,
            a_nom=a_nom,
            a_lat_plan=a_lat_plan,
            a_lat_term=a_lat_term,
        )


@dataclass(frozen=True, slots=True)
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
    return np.asarray(arr / norm, dtype=float)


def clamp_to_cone(direction: np.ndarray, max_tilt_deg: float) -> tuple[np.ndarray, bool]:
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

    Projects the horizontal component into the tilt cone *first* so vertical
    braking saturation never starves lateral steering, then scales radially
    into the throttle annulus ``[min_throttle, max_throttle]``:

    1. If ``az_raw <= 0``, return minimum throttle straight up.
    2. Bound horizontal magnitude by ``az_raw * tan(max_tilt_deg)``.
    3. Uniformly scale ``(horiz, az_raw)`` into ``[a_min, a_max]`` so the
       thrust direction (and thus lateral control authority) is preserved.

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
    horiz = np.array([float(vec[0]), float(vec[1])], dtype=float)
    h_raw = float(np.linalg.norm(horiz))
    if az_raw <= _EPS:
        return float(min_throttle), _UP.copy(), h_raw > _EPS, True

    h_cone_cap = az_raw * math.tan(math.radians(max_tilt_deg))
    if h_raw > h_cone_cap and h_raw > _EPS:
        horiz = horiz * (h_cone_cap / h_raw)
        tilt_clamped = True

    vec_cone = np.array([horiz[0], horiz[1], az_raw], dtype=float)
    mag_des = float(np.linalg.norm(vec_cone))
    if mag_des <= _EPS:
        return float(min_throttle), _UP.copy(), tilt_clamped, True

    if mag_des > a_max:
        alloc_mag = a_max
        throttle_clamped = True
    elif mag_des < a_min:
        alloc_mag = a_min
        throttle_clamped = True
    else:
        alloc_mag = mag_des

    unit_nose = vec_cone / mag_des
    unit_nose, cone_clamped = clamp_to_cone(unit_nose, max_tilt_deg)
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

    @property
    def prev_throttle(self) -> float:
        """Last emitted throttle fraction (0.0 when previously unlit)."""
        return self._prev_throttle

    @property
    def prev_nose(self) -> np.ndarray:
        """Copy of the last emitted unit nose direction."""
        return self._prev_nose.copy()

    @property
    def prev_lit(self) -> bool:
        """Whether the engine was lit on the previous tick."""
        return self._prev_lit

    def reset(
        self,
        *,
        initial_nose: Sequence[float] = (0.0, 0.0, 1.0),
        initial_throttle: float = 0.0,
        engine_lit: bool = False,
    ) -> None:
        """Reset filter memory (call on launch or controller handoff)."""
        clamped_nose, _ = clamp_to_cone(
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
        max_angular_rate_deg_s: float | None = None,
    ) -> GuardedCommand:
        """Filter ``(throttle, nose)`` over step *dt* (seconds)."""
        step_dt = max(float(dt), 1e-4)
        limit_deg = self._env.max_tilt_deg
        if max_tilt_deg is not None:
            limit_deg = min(max(float(max_tilt_deg), 0.1), self._env.max_tilt_deg)

        rate_deg_s = self._env.max_angular_rate_deg_s
        if max_angular_rate_deg_s is not None:
            rate_deg_s = min(
                max(float(max_angular_rate_deg_s), 0.5),
                self._env.max_angular_rate_deg_s,
            )

        target_nose, tilt_clamped = clamp_to_cone(_unit_or_up(nose), limit_deg)
        max_angle = math.radians(rate_deg_s) * step_dt
        slewed_nose, slew_limited = _slerp_limited(self._prev_nose, target_nose, max_angle)
        final_nose, post_clamped = clamp_to_cone(slewed_nose, limit_deg)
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
