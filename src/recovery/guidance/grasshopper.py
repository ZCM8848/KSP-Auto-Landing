"""Pure VTVL Grasshopper hop mission guidance and state machine.

Coordinates a complete, constraint-compliant vertical takeoff, lateral divert,
stabilized hover, powered descent, and soft vertical touchdown using the
framework's :class:`~recovery.guidance.gfold.GfoldSolver` /
:class:`~recovery.guidance.gfold.GfoldPlanner` and
:class:`~recovery.guidance.constraints.CommandGuard`.

Zero kRPC imports — the exact same mission controller runs inside offline
nonlinear simulations and live KSP flights.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import StrEnum

import numpy as np

from ..specs import BodySpec, DragSpec
from ..types import FlightState
from .constraints import (
    CommandGuard,
    FlightEnvelope,
    GuardedCommand,
    PropulsionConstraints,
    Vec3,
    allocate_accel,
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
    """Mission profile, control gains, and engineering constraints."""

    mode: HopMode = HopMode.CONTINUOUS
    hop_altitude: float = 350.0
    """Apex height above pad CoM (m)."""

    divert_xy: tuple[float, float] = (100.0, 0.0)
    """Lateral divert target in the target frame (m) before returning to pad."""

    hover_duration: float = 3.0
    """Duration to stabilize at the divert apex in ``CONTINUOUS`` mode (s)."""

    pad_clear_height: float = 25.0
    """Vertical clearance above pad before permitting lateral tilt (m)."""

    gear_retract_alt: float = 35.0
    """AGL above which landing legs retract during ascent (m)."""

    gear_deploy_alt: float = 60.0
    """AGL below which landing legs deploy during descent (m)."""

    terminal_handoff_alt: float = 18.0
    """AGL below which :class:`TerminalTouchdownController` takes over (m)."""

    replan_period: float = 0.25
    """MPC background replanning interval (s)."""

    replan_min_tgo: float = 3.5
    """Freeze MPC replans when remaining plan time drops below this value (s)."""

    settle_duration: float = 1.5
    """Hold upright at zero throttle after touchdown before ``COMPLETE`` (s)."""

    propulsion: PropulsionConstraints = field(default_factory=PropulsionConstraints)
    envelope: FlightEnvelope = field(default_factory=FlightEnvelope)

    throttle_margin: float = 0.02
    """Throttle safety margin reserved for closed-loop tracking."""

    cmd_tilt_margin_deg: float = 1.5
    """Headroom subtracted from ``envelope.max_tilt_deg`` on commanded nose
    vectors so physical autopilot overshoot stays strictly inside the hard
    body-tilt limit."""

    pad_clear_throttle: float = 0.88
    """Target vertical liftoff throttle during pad clearance."""

    kp_pos: float = 0.35
    """Trajectory-tracking position gain (1/s²)."""

    kd_vel: float = 1.10
    """Trajectory-tracking velocity gain (1/s)."""

    max_feedback_accel: float = 2.5
    """Limit on closed-loop tracking feedback acceleration (m/s²)."""

    hover_kp_xy: float = 0.28
    hover_kd_xy: float = 0.95
    hover_kp_z: float = 0.55
    hover_kd_z: float = 1.35

    terminal_decel: float = 1.2
    """Nominal deceleration shaping the terminal velocity-vs-altitude curve (m/s²)."""

    terminal_flare_alt: float = 3.0
    """Altitude AGL below which the terminal law holds constant touchdown speed (m)."""

    terminal_max_vz: float = 6.0
    """Maximum downward speed commanded inside the terminal phase (m/s)."""

    terminal_kz: float = 1.8
    """Vertical velocity-tracking gain during terminal touchdown (1/s)."""

    terminal_kp_xy: float = 0.22
    terminal_kd_xy: float = 0.90
    terminal_entry_tilt_deg: float = 5.0
    """Maximum tilt at the top of the terminal phase, tapered down to touchdown."""

    touchdown_debounce_s: float = 0.15
    """Continuous ground-contact duration required before declaring touchdown (s)."""

    n_steps: int = 30
    """Number of G-FOLD discretization intervals per horizon."""

    def __post_init__(self) -> None:
        if self.hop_altitude <= self.pad_clear_height + 20.0:
            raise ValueError(
                f"hop_altitude ({self.hop_altitude}) must exceed "
                f"pad_clear_height + 20 ({self.pad_clear_height + 20.0})"
            )
        if self.hover_duration < 0.0:
            raise ValueError(f"hover_duration must be >= 0, got {self.hover_duration}")
        if self.terminal_handoff_alt <= 1.0:
            raise ValueError(
                f"terminal_handoff_alt must be > 1.0 m, got {self.terminal_handoff_alt}"
            )
        if self.replan_period <= 0.0:
            raise ValueError(f"replan_period must be positive, got {self.replan_period}")


@dataclass(frozen=True)
class MissionCommand:
    """One 50 Hz command returned by :meth:`GrasshopperMission.step`."""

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


def _available_thrust(state: FlightState) -> float:
    return float(
        state.available_thrust if state.available_thrust > 0.0 else state.max_thrust
    )


class HoverController:
    """Damped PD position-hold controller honoring throttle & tilt limits."""

    def __init__(
        self,
        *,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        gravity: float,
        kp_xy: float = 0.28,
        kd_xy: float = 0.95,
        kp_z: float = 0.55,
        kd_z: float = 1.35,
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
    """Final-metres vertical touchdown law with tapered tilt alignment."""

    def __init__(
        self,
        *,
        propulsion: PropulsionConstraints,
        envelope: FlightEnvelope,
        gravity: float,
        handoff_alt: float,
        decel: float = 1.2,
        flare_alt: float = 3.0,
        max_vz: float = 6.0,
        kz: float = 1.8,
        kp_xy: float = 0.22,
        kd_xy: float = 0.90,
        entry_tilt_deg: float = 5.0,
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

    def tilt_limit_deg(self, h_agl: float) -> float:
        """Linearly taper tilt limit from ``entry_tilt_deg`` to ``terminal_max_tilt_deg``."""
        low_h = 3.0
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
        a_ff = self._decel if (h_eff > 0.0 and v_prof < self._max_vz) else 0.0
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
    """State-machine orchestrator for a VTVL Grasshopper hop.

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

        if ascent_planner is None:
            asc_cfg = GfoldConfig(
                n_steps=self._config.n_steps,
                propulsion=self._config.propulsion,
                envelope=self._config.envelope,
                throttle_margin=self._config.throttle_margin,
                enforce_glide_slope=False,
                terminal_upright_nodes=3,
            )
            ascent_planner = GfoldPlanner(
                GfoldSolver(body, drag, config=asc_cfg), name="gfold-ascent"
            )
        if descent_planner is None:
            des_cfg = GfoldConfig(
                n_steps=self._config.n_steps,
                propulsion=self._config.propulsion,
                envelope=self._config.envelope,
                throttle_margin=self._config.throttle_margin,
                enforce_glide_slope=True,
                terminal_upright_nodes=4,
            )
            descent_planner = GfoldPlanner(
                GfoldSolver(body, drag, config=des_cfg), name="gfold-descent"
            )
        self._ascent = ascent_planner
        self._descent = descent_planner

        self._guard = CommandGuard(
            propulsion=self._config.propulsion,
            envelope=self._config.envelope,
        )
        self._hover = HoverController(
            propulsion=self._config.propulsion,
            envelope=self._config.envelope,
            gravity=body.surface_gravity,
            kp_xy=self._config.hover_kp_xy,
            kd_xy=self._config.hover_kd_xy,
            kp_z=self._config.hover_kp_z,
            kd_z=self._config.hover_kd_z,
            max_tilt_deg=min(
                self._config.envelope.plan_max_tilt_deg,
                max(self._config.envelope.max_tilt_deg - self._config.cmd_tilt_margin_deg, 1.0),
            ),
        )
        self._terminal = TerminalTouchdownController(
            propulsion=self._config.propulsion,
            envelope=self._config.envelope,
            gravity=body.surface_gravity,
            handoff_alt=self._config.terminal_handoff_alt,
            decel=self._config.terminal_decel,
            flare_alt=self._config.terminal_flare_alt,
            max_vz=self._config.terminal_max_vz,
            kz=self._config.terminal_kz,
            kp_xy=self._config.terminal_kp_xy,
            kd_xy=self._config.terminal_kd_xy,
            entry_tilt_deg=self._config.terminal_entry_tilt_deg,
        )

        self._phase = HopPhase.PRELAUNCH
        self._pad_pos = np.zeros(3, dtype=float)
        self._apex_target = TerminalTarget((0.0, 0.0, 0.0))
        self._landing_target = TerminalTarget((0.0, 0.0, 0.0))
        self._active_plan: Plan | None = None
        self._prev_ut: float | None = None
        self._last_replan_ut: float = -1e9
        self._hover_start_ut: float | None = None
        self._contact_start_ut: float | None = None
        self._settle_start_ut: float | None = None
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd: bool | None = True
        self._started = False

    @property
    def config(self) -> GrasshopperConfig:
        return self._config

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
    def landing_target(self) -> TerminalTarget:
        return self._landing_target

    @property
    def restarts_used(self) -> int:
        return self._restarts_used

    def start(self, initial_state: FlightState) -> None:
        """Capture launchpad reference, start planners, and arm liftoff."""
        self._pad_pos = np.array(
            [0.0, 0.0, float(initial_state.position.z)], dtype=float
        )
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
        self._guard.reset(initial_nose=(0.0, 0.0, 1.0), initial_throttle=0.0, engine_lit=False)
        self._ascent.reset()
        self._descent.reset()
        self._ascent.start()
        self._descent.start()
        # Seed ascent trajectory immediately (it runs in the background during PAD_CLEAR).
        self._ascent.refresh(initial_state, target=self._apex_target)
        self._phase = HopPhase.PAD_CLEAR
        self._prev_ut = float(initial_state.ut)
        self._last_replan_ut = float(initial_state.ut)
        self._hover_start_ut = None
        self._contact_start_ut = None
        self._settle_start_ut = None
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd = True
        self._started = True

    def close(self) -> None:
        """Stop background planner threads."""
        self._ascent.stop()
        self._descent.stop()

    def _track_plan(
        self, plan: Plan, state: FlightState, *, max_tilt_deg: float | None = None
    ) -> tuple[float, np.ndarray, Vec3, Vec3]:
        elapsed = max(0.0, float(state.ut) - float(plan.t0_ut))
        des_p, des_v, _ = plan.state_at(elapsed)
        ff_thrust = np.asarray(plan.thrust_at(elapsed), dtype=float)
        mass = max(float(state.mass), 1.0)
        a_ff = ff_thrust / mass

        err_p = np.asarray(des_p, dtype=float) - np.asarray(state.position, dtype=float)
        err_v = np.asarray(des_v, dtype=float) - np.asarray(state.velocity, dtype=float)
        a_fb = self._config.kp_pos * err_p + self._config.kd_vel * err_v
        fb_norm = float(np.linalg.norm(a_fb))
        if fb_norm > self._config.max_feedback_accel:
            a_fb = a_fb * (self._config.max_feedback_accel / fb_norm)

        cmd_max_tilt = max(
            self._config.envelope.max_tilt_deg - self._config.cmd_tilt_margin_deg,
            self._config.envelope.terminal_max_tilt_deg,
        )
        limit_deg = cmd_max_tilt if max_tilt_deg is None else min(float(max_tilt_deg), cmd_max_tilt)
        throttle, nose, _, _ = allocate_accel(
            a_ff + a_fb,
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

    def _maybe_replan(
        self,
        planner: GfoldPlanner,
        state: FlightState,
        target: TerminalTarget,
        *,
        now_ut: float,
        h_agl: float,
    ) -> None:
        if now_ut - self._last_replan_ut < self._config.replan_period:
            return
        if self._active_plan is not None:
            rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            # Only freeze replanning near the real end of a valid descent/ascent.
            # Never freeze on an expired/stale plan when still far from the target.
            if (
                0.0 < rem < self._config.replan_min_tgo
                and h_agl <= self._config.terminal_handoff_alt * 3.0
            ):
                return
        planner.refresh(state, target=target)
        self._last_replan_ut = now_ut

    def _update_legs(self, h_agl: float) -> bool | None:
        if self._phase in (HopPhase.PAD_CLEAR, HopPhase.ASCENT_DIVERT):
            if h_agl >= self._config.gear_retract_alt:
                self._legs_cmd = False
        elif self._phase in (
            HopPhase.POWERED_DESCENT,
            HopPhase.TERMINAL_TOUCHDOWN,
            HopPhase.SETTLE,
            HopPhase.COMPLETE,
        ):
            if h_agl <= self._config.gear_deploy_alt:
                self._legs_cmd = True
        return self._legs_cmd

    def _record_lit_transition(self, engine_lit: bool) -> None:
        if engine_lit and not self._was_lit:
            if self._phase in (HopPhase.POWERED_DESCENT, HopPhase.COAST):
                self._restarts_used += 1
        self._was_lit = engine_lit

    def step(self, state: FlightState, *, dt: float | None = None) -> MissionCommand:
        """Advance the mission state machine by one control tick."""
        if not self._started:
            self.start(state)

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
        tilt_override: float | None = max(
            self._config.envelope.max_tilt_deg - self._config.cmd_tilt_margin_deg,
            self._config.envelope.terminal_max_tilt_deg,
        )
        des_p: Vec3 | None = None
        des_v: Vec3 | None = None
        solver_err: str | None = None

        if self._phase == HopPhase.PAD_CLEAR:
            engine_lit = True
            raw_throttle = self._config.pad_clear_throttle
            raw_nose = (0.0, 0.0, 1.0)
            tilt_override = self._config.envelope.terminal_max_tilt_deg
            cand = self._ascent.latest_plan()
            if cand is not None:
                self._active_plan = cand
            if h_agl >= self._config.pad_clear_height:
                # Re-seed ascent from exact handoff state while accepting existing plan.
                self._ascent.refresh(state, target=self._apex_target)
                self._last_replan_ut = now_ut
                self._phase = HopPhase.ASCENT_DIVERT

        elif self._phase == HopPhase.ASCENT_DIVERT:
            engine_lit = True
            solver_err = self._ascent.last_error
            cand = self._ascent.latest_plan()
            if cand is not None and (
                self._active_plan is None or cand.t0_ut > self._active_plan.t0_ut
            ):
                self._active_plan = cand
            self._maybe_replan(
                self._ascent, state, self._apex_target, now_ut=now_ut, h_agl=h_agl
            )

            if self._active_plan is not None:
                raw_throttle, nose_arr, des_p, des_v = self._track_plan(
                    self._active_plan, state
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            else:
                raw_throttle, nose_arr = self._hover.compute(
                    state, np.asarray(self._apex_target.position, dtype=float)
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = 999.0

            apex_err = float(
                np.linalg.norm(pos - np.asarray(self._apex_target.position, dtype=float))
            )
            if (apex_err <= 4.0 and speed <= 2.5) or rem <= 0.15 or (
                h_agl >= self._config.hop_altitude + 15.0 and vel[2] <= 0.0
            ):
                if self._config.mode == HopMode.COAST_RELIGHT:
                    self._active_plan = None
                    self._descent.reset()
                    self._descent.refresh(state, target=self._landing_target)
                    self._last_replan_ut = now_ut
                    engine_lit = False
                    raw_throttle = 0.0
                    raw_nose = (0.0, 0.0, 1.0)
                    self._phase = HopPhase.COAST
                else:
                    self._hover_start_ut = now_ut
                    self._active_plan = None
                    self._descent.reset()
                    self._descent.refresh(state, target=self._landing_target)
                    self._last_replan_ut = now_ut
                    self._phase = HopPhase.APEX_HOVER

        elif self._phase == HopPhase.APEX_HOVER:
            engine_lit = True
            solver_err = self._descent.last_error
            cand = self._descent.latest_plan()
            if cand is not None:
                self._active_plan = cand
            self._maybe_replan(
                self._descent, state, self._landing_target, now_ut=now_ut, h_agl=h_agl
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
            # Count hover duration only once settled near the apex, and require
            # a fresh descent plan before beginning powered descent.
            if apex_err <= 8.0 and speed <= 2.5:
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
                and (self._active_plan.duration - max(plan_age, 0.0)) > self._config.replan_min_tgo
            )
            if hover_elapsed >= self._config.hover_duration and plan_fresh:
                self._descent.refresh(state, target=self._landing_target)
                self._last_replan_ut = now_ut
                self._phase = HopPhase.POWERED_DESCENT

        elif self._phase == HopPhase.COAST:
            engine_lit = False
            raw_throttle = 0.0
            raw_nose = (0.0, 0.0, 1.0)
            solver_err = self._descent.last_error
            cand = self._descent.latest_plan()
            if cand is not None:
                self._active_plan = cand
            self._maybe_replan(
                self._descent, state, self._landing_target, now_ut=now_ut, h_agl=h_agl
            )
            # Relight when descending and a feasible descent plan is ready (or below 65% apex).
            if self._active_plan is not None and (
                vel[2] < -1.0 and h_agl <= 0.85 * self._config.hop_altitude
            ):
                if self._restarts_used >= self._config.propulsion.max_restarts:
                    self._phase = HopPhase.ABORT
                else:
                    self._phase = HopPhase.POWERED_DESCENT
                    engine_lit = True
                    if self._active_plan is not None:
                        raw_throttle, nose_arr, des_p, des_v = self._track_plan(
                            self._active_plan, state
                        )
                        raw_nose = (
                            float(nose_arr[0]),
                            float(nose_arr[1]),
                            float(nose_arr[2]),
                        )

        elif self._phase == HopPhase.POWERED_DESCENT:
            engine_lit = True
            solver_err = self._descent.last_error
            cand = self._descent.latest_plan()
            if cand is not None and (
                self._active_plan is None or cand.t0_ut > self._active_plan.t0_ut
            ):
                self._active_plan = cand
            self._maybe_replan(
                self._descent, state, self._landing_target, now_ut=now_ut, h_agl=h_agl
            )

            if self._active_plan is not None:
                raw_throttle, nose_arr, des_p, des_v = self._track_plan(
                    self._active_plan, state
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            else:
                raw_throttle, nose_arr, tilt_override = self._terminal.compute(
                    state, pad_position=self._pad_pos, h_agl=h_agl
                )
                raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
                rem = 999.0

            if h_agl <= self._config.terminal_handoff_alt or (rem <= 2.5 and h_agl <= 28.0):
                self._phase = HopPhase.TERMINAL_TOUCHDOWN
                self._contact_start_ut = None

        elif self._phase == HopPhase.TERMINAL_TOUCHDOWN:
            engine_lit = True
            raw_throttle, nose_arr, tilt_override = self._terminal.compute(
                state, pad_position=self._pad_pos, h_agl=h_agl
            )
            raw_nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            des_p = self._landing_target.position
            des_v = self._landing_target.velocity

            in_contact = (state.landed and h_agl < 2.5) or (
                h_agl <= 0.08 and abs(float(vel[2])) < 1.2 and speed < 1.8
            )
            if in_contact:
                if self._contact_start_ut is None:
                    self._contact_start_ut = now_ut
                elif now_ut - self._contact_start_ut >= self._config.touchdown_debounce_s:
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
        legs_cmd = self._update_legs(h_agl)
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
        )
