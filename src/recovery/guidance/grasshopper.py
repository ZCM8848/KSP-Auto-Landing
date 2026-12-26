"""Pure adaptive VTVL Grasshopper hop mission guidance and state machine.

Coordinates a complete, constraint-compliant vertical takeoff, lateral divert,
optional stabilized hover or ballistic coast + single relight, powered descent
to a matched terminal alignment gate, and soft vertical touchdown using the
framework's unified OpenSCvx 3-DOF PDG planner
(:class:`~recovery.guidance.pdg.PdgSolver` /
:class:`~recovery.guidance.pdg.PdgPlanner`) and
:class:`~recovery.guidance.constraints.CommandGuard`.

Zero kRPC imports — the exact same mission controller runs inside offline
nonlinear simulations and live KSP flights.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from ..specs import BodySpec, DragSpec
from ..types import FlightState, TorquePair, Vector3
from .ballistics import (
    ballistic_accel,
    density_at,
    predict_ballistic_apogee,
    predict_hoverslam_ignition,
    propagate_ballistic_for,
)
from .constraints import CommandGuard, GuardedCommand, Vec3, allocate_accel, tilt_angle_deg
from .mission_params import (
    DerivedMissionParams,
    GrasshopperConfig,
    HopMode,
    HopPhase,
    derive_mission_params,
)
from .pdg import PdgConfig, PdgPlanner, PdgPlannerProtocol, PdgSolver
from .plan import Plan, TerminalTarget
from .vtvl_controllers import (
    DisturbanceObserver,
    HoverController,
    TerminalTouchdownController,
    available_thrust_of,
    clamp_angle_to_ref,
    coast_aero_nose,
    compute_braking_floor_accel,
)

# Backwards-compatible internal aliases used by tests and diagnostics
_derive_mission_params = derive_mission_params
_coast_aero_nose = coast_aero_nose

_UP = np.array([0.0, 0.0, 1.0], dtype=float)
_G0 = 9.80665

__all__ = [
    "DerivedMissionParams",
    "GrasshopperConfig",
    "GrasshopperMission",
    "HopMode",
    "HopPhase",
    "HoverController",
    "MissionCommand",
    "TerminalTouchdownController",
    "predict_ballistic_apogee",
    "propagate_ballistic_for",
]


@dataclass(frozen=True)
class MissionCommand:
    """One control-tick command returned by :meth:`GrasshopperMission.step`."""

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
    brakes: bool | None = None
    center_engine_only: bool = False


@dataclass
class _TickOutput:
    throttle: float = 0.0
    nose: Vec3 = (0.0, 0.0, 1.0)
    engine_lit: bool = False
    tilt_override: float | None = None
    des_p: Vec3 | None = None
    des_v: Vec3 | None = None
    solver_err: str | None = None
    t_to_apex_coast: float | None = None


class GrasshopperMission:
    """State-machine orchestrator for a vehicle-adaptive VTVL Grasshopper hop.

    Call :meth:`start` once on the launchpad with the initial snapshot, then
    call :meth:`step` on every control tick until ``cmd.done`` is ``True``.
    Always call :meth:`close` (or use as a context manager) to stop background
    solver threads cleanly.
    """

    def __init__(
        self,
        body: BodySpec,
        drag: DragSpec | None,
        *,
        config: GrasshopperConfig | None = None,
        ascent_planner: PdgPlannerProtocol | None = None,
        descent_planner: PdgPlannerProtocol | None = None,
    ) -> None:
        self._body = body
        self._drag = drag
        self._config = config if config is not None else GrasshopperConfig()
        self._injected_ascent = ascent_planner
        self._injected_descent = descent_planner
        self._ascent: PdgPlannerProtocol | None = ascent_planner
        self._descent: PdgPlannerProtocol | None = descent_planner

        self._guard = CommandGuard(
            propulsion=self._config.propulsion,
            envelope=self._config.envelope,
        )
        self._dob = DisturbanceObserver(body, drag)
        self._hover: HoverController | None = None
        self._terminal: TerminalTouchdownController | None = None
        self._derived: DerivedMissionParams | None = None

        self._phase = HopPhase.PRELAUNCH
        self._launch_pos = np.zeros(3, dtype=float)
        self._standing_height = 0.0
        self._pad_pos = np.zeros(3, dtype=float)
        self._apex_target = TerminalTarget((0.0, 0.0, 0.0))
        self._ascent_target = TerminalTarget((0.0, 0.0, 0.0))
        self._gate_target = TerminalTarget((0.0, 0.0, 0.0))
        self._landing_target = TerminalTarget((0.0, 0.0, 0.0))
        self._active_plan: Plan | None = None
        self._prev_ut: float | None = None
        self._last_replan_ut: float = -1e9
        self._last_solve_s: float = 0.15
        self._hover_start_ut: float | None = None
        self._contact_start_ut: float | None = None
        self._settle_start_ut: float | None = None
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd: bool | None = True
        self._brakes_cmd = False
        self._center_engine_only = False
        self._full_available_thrust = 0.0
        self._last_hs_t_ig = float("inf")
        self._started = False

    def __enter__(self) -> GrasshopperMission:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    @property
    def config(self) -> GrasshopperConfig:
        return self._config

    @property
    def derived(self) -> DerivedMissionParams | None:
        return self._derived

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
    def gate_target(self) -> TerminalTarget:
        return self._gate_target

    @property
    def landing_target(self) -> TerminalTarget:
        return self._landing_target

    @property
    def restarts_used(self) -> int:
        return self._restarts_used

    def latest_ascent_plan(self) -> Plan | None:
        """Return the latest ascent trajectory plan, if available."""
        return None if self._ascent is None else self._ascent.latest_plan()

    def latest_descent_plan(self) -> Plan | None:
        """Return the latest descent trajectory plan, if available."""
        return None if self._descent is None else self._descent.latest_plan()

    def wait_planners_idle(self, timeout: float = 5.0) -> None:
        """Wait until both background planners finish any pending/active solve."""
        import time

        deadline = time.monotonic() + float(timeout)
        for planner in (self._ascent, self._descent):
            if planner is None:
                continue
            wait_fn = getattr(planner, "wait_idle", None)
            if callable(wait_fn):
                rem = max(deadline - time.monotonic(), 0.0)
                wait_fn(timeout=rem)
            else:
                while planner.is_busy and time.monotonic() < deadline:
                    time.sleep(0.002)

    def _effective_available_thrust(self, state: FlightState) -> float:
        raw = available_thrust_of(state)
        f_c = self._config.center_thrust_fraction
        if not self._center_engine_only or f_c is None:
            if raw > 0.0:
                self._full_available_thrust = raw
            return raw
        base = self._full_available_thrust if self._full_available_thrust > 0.0 else raw
        target_max = base * float(f_c) * 1.05
        return min(raw, target_max) if raw > 0.0 else base * float(f_c)

    def _effective_powered_torque(self) -> float | None:
        tq = self._config.powered_pitch_torque_nm
        if tq is None:
            return None
        f_c = self._config.center_thrust_fraction
        if self._center_engine_only and f_c is not None:
            return float(tq) * float(f_c)
        return float(tq)

    def _can_hover_terminal(self, state: FlightState) -> bool:
        assert self._derived is not None
        if self._derived.capabilities.can_hover:
            return True
        f_c = self._config.center_thrust_fraction
        if not self._center_engine_only or f_c is None:
            return False
        g = self._derived.capabilities.gravity
        m = max(float(state.mass), 1.0)
        t_c = self._effective_available_thrust(state)
        a_min_c = self._config.propulsion.min_throttle * t_c / m
        a_brake_c_term = (
            self._config.propulsion.max_throttle
            * t_c
            * math.cos(math.radians(self._config.envelope.terminal_max_tilt_deg))
            / m
            - g
        )
        return a_min_c < 0.95 * g and a_brake_c_term >= 0.04 * g

    def _activate_center_engine(
        self,
        state: FlightState,
        *,
        h_agl: float,
        replan_descent: bool,
    ) -> None:
        assert self._derived is not None
        assert self._descent is not None
        assert self._terminal is not None
        self._center_engine_only = True
        self._dob.reset()
        self._refresh_gate_for_mass(state, h_agl=h_agl)
        caps = self._derived.capabilities
        g = caps.gravity
        m = max(float(state.mass), 1.0)
        t_c = self._effective_available_thrust(state)
        a_brake_c_term = (
            self._config.propulsion.max_throttle
            * t_c
            * math.cos(math.radians(self._config.envelope.terminal_max_tilt_deg))
            / m
            - g
        )
        if a_brake_c_term >= 0.05 * g:
            v_td = float(self._config.envelope.touchdown_speed)
            a_term_c = min(0.55 * a_brake_c_term, 0.25 * g)
            h_flare_c = v_td * max(2.0 * caps.tau_att, 2.5 * caps.tau_thr, 2.5)
            self._terminal.configure(
                gravity=g,
                handoff_alt=self._derived.h_gate,
                decel=a_term_c,
                flare_alt=h_flare_c,
                max_vz=max(self._derived.v_gate * 1.25, v_td * 2.0),
                kz=self._derived.terminal_kz,
                kp_xy=self._derived.terminal_kp_xy,
                kd_xy=self._derived.terminal_kd_xy,
                entry_tilt_deg=self._derived.terminal_entry_tilt_deg,
            )
        if replan_descent:
            self._active_plan = None
            self._descent.refresh(
                state,
                target=self._gate_target,
                available_thrust=t_c,
                use_warm_start=False,
            )
            self._last_replan_ut = float(state.ut)

    def _build_planners(
        self,
        plan_max_tilt_deg: float,
        *,
        can_hover: bool = True,
        meco_h_agl: float = 0.0,
        plan_max_angular_rate_deg_s: float | None = None,
        des_terminal_hold_s: float = 0.0,
    ) -> tuple[PdgPlannerProtocol, PdgPlannerProtocol]:
        env_plan = replace(
            self._config.envelope,
            plan_tilt_margin_deg=max(
                self._config.envelope.max_tilt_deg - plan_max_tilt_deg, 0.0
            ),
            max_angular_rate_deg_s=(
                float(plan_max_angular_rate_deg_s)
                if plan_max_angular_rate_deg_s is not None
                else self._config.envelope.max_angular_rate_deg_s
            ),
        )
        if self._injected_ascent is not None:
            ascent: PdgPlannerProtocol = self._injected_ascent
        else:
            asc_upright = (
                3
                if (
                    can_hover
                    or self._config.mode == HopMode.CONTINUOUS
                    or meco_h_agl >= 1500.0
                )
                else 1
            )
            asc_cfg = PdgConfig(
                n_nodes=self._config.n_steps,
                propulsion=self._config.propulsion,
                envelope=env_plan,
                throttle_margin=self._config.throttle_margin,
                enforce_glide_slope=False,
                terminal_upright_nodes=asc_upright,
            )
            ascent = PdgPlanner(
                PdgSolver(self._body, self._drag, config=asc_cfg),
                name="pdg-ascent",
            )

        if self._injected_descent is not None:
            descent: PdgPlannerProtocol = self._injected_descent
        else:
            des_upright = 4 if (can_hover or meco_h_agl >= 1500.0) else 2
            des_cfg = PdgConfig(
                n_nodes=self._config.n_steps,
                propulsion=self._config.propulsion,
                envelope=env_plan,
                throttle_margin=self._config.throttle_margin,
                enforce_glide_slope=True,
                terminal_upright_nodes=des_upright,
                terminal_hold_s=float(des_terminal_hold_s),
            )
            descent = PdgPlanner(
                PdgSolver(self._body, self._drag, config=des_cfg),
                name="pdg-descent",
            )
        return ascent, descent

    def _apply_derived(self, derived: DerivedMissionParams) -> None:
        self._derived = derived
        pad_z = float(self._pad_pos[2])
        self._gate_target = TerminalTarget(
            position=(0.0, 0.0, pad_z + derived.h_gate),
            velocity=(0.0, 0.0, -derived.v_gate),
        )
        if self._hover is None:
            self._hover = HoverController(
                propulsion=self._config.propulsion,
                envelope=self._config.envelope,
                gravity=derived.capabilities.gravity,
                kp_xy=derived.hover_kp_xy,
                kd_xy=derived.hover_kd_xy,
                kp_z=derived.hover_kp_z,
                kd_z=derived.hover_kd_z,
                max_tilt_deg=derived.plan_max_tilt_deg,
            )
        else:
            self._hover.configure(
                gravity=derived.capabilities.gravity,
                kp_xy=derived.hover_kp_xy,
                kd_xy=derived.hover_kd_xy,
                kp_z=derived.hover_kp_z,
                kd_z=derived.hover_kd_z,
                max_tilt_deg=derived.plan_max_tilt_deg,
            )

        max_vz = max(derived.v_gate * 1.25, self._config.envelope.touchdown_speed * 2.0)
        if self._terminal is None:
            self._terminal = TerminalTouchdownController(
                propulsion=self._config.propulsion,
                envelope=self._config.envelope,
                gravity=derived.capabilities.gravity,
                handoff_alt=derived.h_gate,
                decel=derived.a_term,
                flare_alt=derived.h_flare,
                max_vz=max_vz,
                kz=derived.terminal_kz,
                kp_xy=derived.terminal_kp_xy,
                kd_xy=derived.terminal_kd_xy,
                entry_tilt_deg=derived.terminal_entry_tilt_deg,
            )
        else:
            self._terminal.configure(
                gravity=derived.capabilities.gravity,
                handoff_alt=derived.h_gate,
                decel=derived.a_term,
                flare_alt=derived.h_flare,
                max_vz=max_vz,
                kz=derived.terminal_kz,
                kp_xy=derived.terminal_kp_xy,
                kd_xy=derived.terminal_kd_xy,
                entry_tilt_deg=derived.terminal_entry_tilt_deg,
            )

    def _refresh_gate_for_mass(
        self, state: FlightState, *, h_agl: float | None = None
    ) -> None:
        pad_z = float(self._pad_pos[2])
        eff_thr = self._effective_available_thrust(state)
        eng_tq = state.available_engine_torque
        f_c = self._config.center_thrust_fraction
        if self._center_engine_only and f_c is not None:
            raw_thr = available_thrust_of(state)
            if self._full_available_thrust > 0.0 and raw_thr > eff_thr * 1.1:
                scale = float(f_c)
                eng_tq = TorquePair(
                    Vector3(
                        eng_tq.negative.x * scale,
                        eng_tq.negative.y * scale,
                        eng_tq.negative.z * scale,
                    ),
                    Vector3(
                        eng_tq.positive.x * scale,
                        eng_tq.positive.y * scale,
                        eng_tq.positive.z * scale,
                    ),
                )
        state_eff = replace(
            state,
            available_thrust=eff_thr,
            max_thrust=eff_thr,
            available_engine_torque=eng_tq,
        )
        h_ref = (
            min(max(float(h_agl), 0.0), float(self._config.hop_altitude))
            if h_agl is not None
            else None
        )
        derived = derive_mission_params(
            self._body,
            self._drag,
            state_eff,
            self._config,
            pad_z=pad_z,
            include_meco=False,
            center_engine_only=self._center_engine_only,
            h_ref_for_mass=h_ref,
            powered_pitch_torque_nm=self._effective_powered_torque(),
        )
        if self._derived is not None:
            derived = replace(
                derived,
                meco_target=self._derived.meco_target,
                meco_h_agl=self._derived.meco_h_agl,
                meco_t_up=self._derived.meco_t_up,
            )
        self._apply_derived(derived)

    def start(self, initial_state: FlightState) -> None:
        """Capture launchpad reference, derive physics params, start planners."""
        self.close()

        self._launch_pos = np.array(
            [
                float(initial_state.position.x),
                float(initial_state.position.y),
                float(initial_state.position.z),
            ],
            dtype=float,
        )
        self._standing_height = (
            float(initial_state.surface_altitude)
            if float(initial_state.surface_altitude) > 0.5
            else float(initial_state.position.z)
        )
        is_p2p = math.hypot(float(self._launch_pos[0]), float(self._launch_pos[1])) > 1.0
        landing_z = self._standing_height if is_p2p else float(initial_state.position.z)
        self._pad_pos = np.array([0.0, 0.0, landing_z], dtype=float)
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

        self._center_engine_only = False
        self._full_available_thrust = available_thrust_of(initial_state)
        self._last_hs_t_ig = float("inf")

        derived = derive_mission_params(
            self._body,
            self._drag,
            initial_state,
            self._config,
            pad_z=pad_z,
            launch_pos=self._launch_pos,
        )
        self._apply_derived(derived)
        self._ascent_target = (
            derived.meco_target
            if (self._config.mode == HopMode.COAST_RELIGHT and derived.meco_target is not None)
            else self._apex_target
        )

        self._ascent, self._descent = self._build_planners(
            derived.plan_max_tilt_deg,
            can_hover=derived.capabilities.can_hover,
            meco_h_agl=derived.meco_h_agl,
            plan_max_angular_rate_deg_s=(
                0.85 * derived.capabilities.cmd_max_angular_rate_deg_s
            ),
            des_terminal_hold_s=(
                2.0 * derived.capabilities.tau_att
                if (derived.capabilities.can_hover or derived.meco_h_agl >= 1500.0)
                else 0.0
            ),
        )
        self._dob.reset()
        self._guard.reset(initial_nose=(0.0, 0.0, 1.0), initial_throttle=0.0, engine_lit=False)
        self._ascent.reset()
        self._descent.reset()
        self._ascent.start()
        self._descent.start()
        self._ascent.refresh(initial_state, target=self._ascent_target)

        self._phase = HopPhase.PAD_CLEAR
        self._active_plan = None
        self._prev_ut = float(initial_state.ut)
        self._last_replan_ut = float(initial_state.ut)
        self._last_solve_s = 0.15
        self._hover_start_ut = None
        self._contact_start_ut = None
        self._settle_start_ut = None
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd = True
        self._brakes_cmd = False
        self._started = True

    def close(self) -> None:
        """Stop background planner threads."""
        if self._ascent is not None:
            self._ascent.stop()
        if self._descent is not None:
            self._descent.stop()

    def _track_plan(
        self,
        plan: Plan,
        state: FlightState,
        *,
        max_tilt_deg: float | None = None,
        min_accel_z: float | None = None,
        disturbance_accel: np.ndarray | None = None,
    ) -> tuple[float, np.ndarray, Vec3, Vec3]:
        assert self._derived is not None
        elapsed = max(0.0, float(state.ut) - float(plan.t0_ut))
        des_p, des_v, _ = plan.state_at(elapsed)
        ff_thrust = np.asarray(plan.thrust_at(elapsed), dtype=float)
        mass = max(float(state.mass), 1.0)
        a_ff = ff_thrust / mass

        err_p = np.asarray(des_p, dtype=float) - np.asarray(state.position, dtype=float)
        err_v = np.asarray(des_v, dtype=float) - np.asarray(state.velocity, dtype=float)
        a_fb_xy = self._derived.kp_xy * err_p[:2] + self._derived.kd_xy * err_v[:2]
        fb_xy_norm = float(np.linalg.norm(a_fb_xy))
        if fb_xy_norm > self._derived.max_fb_xy and fb_xy_norm > 1e-9:
            a_fb_xy = a_fb_xy * (self._derived.max_fb_xy / fb_xy_norm)
        a_fb_z = float(
            np.clip(
                self._derived.kp_z * float(err_p[2]) + self._derived.kd_z * float(err_v[2]),
                -self._derived.max_fb_z,
                self._derived.max_fb_z,
            )
        )
        total_a = a_ff + np.array([a_fb_xy[0], a_fb_xy[1], a_fb_z], dtype=float)
        if disturbance_accel is not None:
            caps = self._derived.capabilities
            d_xy = 0.55 * np.asarray(disturbance_accel[:2], dtype=float)
            d_xy_norm = float(np.linalg.norm(d_xy))
            d_xy_max = 0.45 * caps.a_lat_plan
            if d_xy_norm > d_xy_max and d_xy_norm > 1e-9:
                d_xy = d_xy * (d_xy_max / d_xy_norm)
            d_z = float(
                np.clip(
                    0.70 * float(disturbance_accel[2]),
                    -0.35 * caps.gravity,
                    0.35 * caps.gravity,
                )
            )
            total_a = total_a - np.array([d_xy[0], d_xy[1], d_z], dtype=float)
        if min_accel_z is not None:
            total_a[2] = max(float(total_a[2]), float(min_accel_z))

        cmd_max_tilt = self._derived.cmd_max_tilt_deg
        limit_deg = cmd_max_tilt if max_tilt_deg is None else min(float(max_tilt_deg), cmd_max_tilt)
        throttle, nose, _, _ = allocate_accel(
            total_a,
            mass=mass,
            available_thrust=self._effective_available_thrust(state),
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

    def _accept_replan(self, cand: Plan | None, now_ut: float) -> None:
        if cand is None:
            return
        if self._active_plan is None:
            self._active_plan = cand
            return
        if cand.t0_ut <= self._active_plan.t0_ut:
            return
        rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
        if rem <= 0.5 or cand.duration <= max(rem * 1.6 + 3.0, 10.0):
            self._active_plan = cand

    def _maybe_replan(
        self,
        planner: PdgPlannerProtocol,
        state: FlightState,
        target: TerminalTarget,
        *,
        now_ut: float,
        use_warm_start: bool = True,
    ) -> None:
        assert self._derived is not None
        if now_ut - self._last_replan_ut < self._config.replan_period:
            return
        if use_warm_start and self._active_plan is not None:
            rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
            pos = np.asarray(state.position, dtype=float)
            speed = float(np.linalg.norm(np.asarray(state.velocity, dtype=float)))
            dist_to_target = float(
                np.linalg.norm(pos - np.asarray(target.position, dtype=float))
            )
            freeze_radius = max(
                4.0 * self._derived.h_gate,
                3.0 * self._derived.vessel_length,
                speed * self._derived.replan_min_tgo * 1.5,
            )
            if 0.0 < rem < self._derived.replan_min_tgo and dist_to_target <= freeze_radius:
                return
        planner.refresh(
            state,
            target=target,
            available_thrust=self._effective_available_thrust(state),
            use_warm_start=use_warm_start,
        )
        self._last_replan_ut = now_ut

    def _update_legs(self, h_agl: float, vz: float) -> bool | None:
        assert self._derived is not None
        if self._phase == HopPhase.ASCENT_DIVERT:
            if h_agl >= self._derived.pad_clear_height + self._derived.vessel_length * 0.5:
                self._legs_cmd = False
        elif self._phase in (
            HopPhase.POWERED_DESCENT,
            HopPhase.TERMINAL_TOUCHDOWN,
            HopPhase.SETTLE,
            HopPhase.COMPLETE,
        ) or (self._phase == HopPhase.COAST and vz < -0.5):
            if self._active_plan is not None and self._prev_ut is not None:
                rem = max(
                    self._active_plan.duration - max(self._prev_ut - self._active_plan.t0_ut, 0.0),
                    0.0,
                )
                t_go_est = rem + self._derived.t_term_est
            else:
                t_go_est = h_agl / max(-vz, 1.0)
            if (
                t_go_est <= self._config.gear_deploy_lead_time
                or h_agl <= 2.5 * self._derived.h_gate
            ):
                self._legs_cmd = True
        return self._legs_cmd

    def _update_brakes(self, *, vz: float, t_to_apex: float | None = None) -> bool:
        if self._phase in (
            HopPhase.PRELAUNCH,
            HopPhase.PAD_CLEAR,
            HopPhase.ASCENT_DIVERT,
        ):
            self._brakes_cmd = False
        elif self._phase == HopPhase.COAST:
            if vz <= 0.0 or (t_to_apex is not None and t_to_apex <= 2.0):
                self._brakes_cmd = True
        else:
            self._brakes_cmd = True
        return self._brakes_cmd

    def _record_lit_transition(self, engine_lit: bool) -> None:
        if engine_lit and not self._was_lit:
            if self._phase in (HopPhase.POWERED_DESCENT, HopPhase.COAST):
                self._restarts_used += 1
        self._was_lit = engine_lit

    def _evaluate_coast_relight(
        self,
        state: FlightState,
        *,
        now_ut: float,
        h_agl: float,
        pos: np.ndarray,
        vel: np.ndarray,
        aero_nose: Vec3 | None = None,
    ) -> tuple[bool, bool, Vec3 | None]:
        """Evaluate predictive relight gates and pre-align attitude during coast."""
        assert self._derived is not None
        assert self._descent is not None
        caps = self._derived.capabilities
        pad_z = float(self._pad_pos[2])

        sol = self._descent.latest_solution()
        if sol is not None:
            self._last_solve_s = min(max(sol.solve_time_ms / 1000.0, 0.10), 0.50)

        sol_fresh = sol is not None and abs(now_ut - sol.plan.t0_ut) <= max(
            2.0 * self._config.replan_period + 0.8, 1.5
        )
        t_prealign = max(
            3.0 * caps.tau_att,
            math.radians(self._derived.plan_max_tilt_deg)
            / math.radians(caps.cmd_max_angular_rate_deg_s)
            + 2.0 * caps.tau_att,
        )
        if float(vel[2]) >= 0.0 or h_agl <= self._derived.h_gate:
            return False, False, None

        t_guard = max(2.0 * caps.tau_att + self._config.replan_period, 0.8)
        r_la, v_la = propagate_ballistic_for(
            self._body, self._drag, pos, vel, float(state.mass), t_guard, dt=0.05
        )
        dh_la = max(float(r_la[2]) - (pad_z + self._derived.h_gate), 0.0)
        v_dn_la = max(-float(v_la[2]), 0.0)
        r_xy_la = float(np.linalg.norm(r_la[:2]))
        v_xy_la = float(np.linalg.norm(v_la[:2]))

        a_brake_safe = max(self._config.braking_safety_factor * caps.a_brake_plan, 0.5)
        h_stop_need = max(v_dn_la * v_dn_la - self._derived.v_gate * self._derived.v_gate, 0.0) / (
            2.0 * a_brake_safe
        )
        gate_braking = dh_la <= h_stop_need

        if not caps.can_hover:
            prealign_nose: Vec3 | None = None
            if sol is not None and sol.plan.t0_ut - now_ut <= t_prealign:
                t0_thrust = np.asarray(sol.plan.thrusts[0], dtype=float)
                t0_norm = float(np.linalg.norm(t0_thrust))
                if t0_norm > 1e-6:
                    u0_dir = t0_thrust / t0_norm
                    prealign_nose = (float(u0_dir[0]), float(u0_dir[1]), float(u0_dir[2]))
            hs_ready = (
                sol is not None
                and sol.slack_violation < 1.0
                and now_ut >= sol.plan.t0_ut - 0.05
                and now_ut - sol.plan.t0_ut <= 1.0
            )
            use_sol = sol is not None and abs(now_ut - sol.plan.t0_ut) <= 1.0
            if gate_braking or hs_ready:
                return True, use_sol, prealign_nose
            return False, False, prealign_nose

        tan_gs = math.tan(math.radians(self._config.envelope.glide_slope_deg))
        r_xy_min = max(0.5 * self._derived.vessel_length, 3.0)
        gate_glideslope = (
            r_xy_la > r_xy_min
            and r_xy_la >= self._config.glide_slope_relight_fraction * dh_la * tan_gs
        )

        a_lat_eff = max(0.70 * caps.a_lat_plan, 0.25)
        t_lat_need = 0.0
        if r_xy_la > r_xy_min:
            outward_speed = (
                float(np.dot(r_la[:2], v_la[:2])) / max(r_xy_la, 1e-6)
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

        u_lo, u_hi = self._config.propulsion.planning_bounds(self._config.throttle_margin)
        u_span = max(u_hi - u_lo, 1e-3)
        u_trig = u_lo + self._config.relight_throttle_fraction * u_span
        a_trig = max(
            u_trig
            * self._effective_available_thrust(state)
            / max(float(state.mass), 1.0)
            - caps.gravity,
            0.5 * caps.a_brake_plan,
            0.5,
        )
        dh = max(h_agl - self._derived.h_gate, 0.0)
        v_dn = max(-float(vel[2]), 0.0)
        margin = max(2.0 * a_trig * dh + self._derived.v_gate**2 - v_dn * v_dn, 0.0)
        t_to_relight = (
            -v_dn
            + math.sqrt(v_dn * v_dn + caps.gravity * margin / (caps.gravity + a_trig))
        ) / caps.gravity
        approaching_lateral = sol_fresh and r_xy_la > r_xy_min and (
            r_xy_la >= 0.70 * dh_la * tan_gs or t_lat_need >= 0.70 * t_burn_est
        )
        prealign_nose = None
        if sol is not None and (t_to_relight <= t_prealign or approaching_lateral):
            t0_thrust = np.asarray(sol.plan.thrusts[0], dtype=float)
            t0_norm = float(np.linalg.norm(t0_thrust))
            if t0_norm > 1e-6:
                u0_dir = t0_thrust / t0_norm
                prealign_nose = (float(u0_dir[0]), float(u0_dir[1]), float(u0_dir[2]))

        gate_optimal = False
        if sol_fresh and sol is not None and sol.slack_violation < 1.0:
            t_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
            u_arr = t_mag / max(self._effective_available_thrust(state), 1e-6)
            gate_optimal = (
                float(u_arr[0]) >= u_lo + self._config.relight_throttle_fraction * u_span
                and float(np.mean(u_arr)) >= u_lo + 0.45 * u_span
            )

        q_now = (
            0.5 * density_at(self._drag, pos) * float(np.dot(vel, vel))
            if self._drag is not None
            else float("inf")
        )
        gate_attitude = False
        if float(vel[2]) < -20.0 and q_now >= 500.0:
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
            div_margin = max(4.0, 2.0 * caps.cmd_tilt_margin_deg)
            gate_attitude = (
                body_tilt >= self._derived.cmd_max_tilt_deg
                and body_tilt > tilt_angle_deg(ref_u)
                and att_err_deg >= div_margin
            )

        if gate_braking or gate_attitude:
            return True, sol_fresh, prealign_nose
        if sol_fresh and (gate_glideslope or gate_lateral or gate_optimal):
            return True, True, prealign_nose
        return False, False, prealign_nose

    def _step_pad_clear(self, state: FlightState, now_ut: float, out: _TickOutput) -> None:
        assert self._derived is not None
        assert self._ascent is not None
        out.engine_lit = True
        out.throttle = self._derived.pad_clear_throttle
        out.nose = (0.0, 0.0, 1.0)
        out.tilt_override = self._config.envelope.terminal_max_tilt_deg
        cand = self._ascent.latest_plan()
        if cand is not None:
            self._active_plan = cand
        h_pad_clear = max(float(state.position.z) - float(self._launch_pos[2]), 0.0)
        if h_pad_clear >= self._derived.pad_clear_height:
            self._ascent.refresh(state, target=self._ascent_target)
            self._last_replan_ut = now_ut
            self._phase = HopPhase.ASCENT_DIVERT

    def _step_ascent_divert(
        self,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        speed: float,
        h_agl: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        assert self._derived is not None
        assert self._ascent is not None
        assert self._descent is not None
        assert self._hover is not None
        out.engine_lit = True
        out.solver_err = self._ascent.last_error
        self._accept_replan(self._ascent.latest_plan(), now_ut)
        self._maybe_replan(self._ascent, state, self._ascent_target, now_ut=now_ut)

        if self._active_plan is not None:
            out.throttle, nose_arr, out.des_p, out.des_v = self._track_plan(
                self._active_plan, state
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0)
        else:
            fb_target = (
                self._apex_target.position
                if self._config.mode == HopMode.COAST_RELIGHT
                else self._ascent_target.position
            )
            out.throttle, nose_arr = self._hover.compute(
                state, np.asarray(fb_target, dtype=float)
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = 999.0

        pad_z = float(self._pad_pos[2])
        if self._config.mode == HopMode.COAST_RELIGHT:
            pred_apogee_agl = h_agl
            if float(vel[2]) > 0.0:
                pred_apogee_agl, _, _ = predict_ballistic_apogee(
                    self._body, self._drag, pos, vel, float(state.mass), pad_z, dt=0.1
                )
            lat_err = float(
                np.linalg.norm(
                    pos[:2] - np.asarray(self._ascent_target.position[:2], dtype=float)
                )
            )
            lat_tol = max(0.5 * self._derived.vessel_length, 8.0)
            lat_spd_err = (
                vel[:2]
                if self._ascent_target.velocity is None
                else vel[:2] - np.asarray(self._ascent_target.velocity[:2], dtype=float)
            )
            t_coast_ref = max(2.0 * self._derived.meco_t_up, 5.0)
            lat_spd_tol = min(
                max(0.35 * self._derived.capabilities.a_lat_plan * 2.0, 1.5),
                max(15.0 / t_coast_ref, 1.5),
            )
            high_alt = self._derived.meco_h_agl >= 1500.0
            caps_a = self._derived.capabilities
            in_high_q_ascent = (
                self._drag is not None
                and density_at(self._drag, pos) > 1e-5
                and float(vel[2]) > 60.0
            )
            if in_high_q_ascent:
                t_lead_asc = min(caps_a.autopilot_smoothing_s + 0.5 * caps_a.tau_att, 0.75)
                vel_meco_lead = (
                    vel
                    + ballistic_accel(self._body, self._drag, pos, vel, float(state.mass))
                    * t_lead_asc
                )
                meco_nose: Vec3 = coast_aero_nose(
                    vel_meco_lead, max_tilt_deg=0.75 * self._derived.plan_max_tilt_deg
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
                    h_agl >= 0.80 * self._derived.meco_h_agl
                    and pred_apogee_agl >= self._config.hop_altitude
                    and lat_err <= lat_tol
                    and lat_spd_ok
                )
                or (
                    pred_apogee_agl >= self._config.hop_altitude * 1.03
                    and h_agl >= self._derived.pad_clear_height
                )
                or (
                    rem <= 0.15
                    and (
                        caps_a.can_hover
                        or (pred_apogee_agl >= self._config.hop_altitude and lat_spd_ok)
                    )
                )
                or (h_agl >= self._config.hop_altitude and float(vel[2]) <= 0.0)
            )
            if meco_due:
                self._refresh_gate_for_mass(state, h_agl=h_agl)
                self._active_plan = None
                self._descent.reset()
                self._last_replan_ut = -1e9
                out.engine_lit = False
                out.throttle = 0.0
                out.nose = meco_nose
                self._phase = HopPhase.COAST
            elif caps_a.can_hover or high_alt or lat_spd_ok:
                aoa_cap_plan = min(
                    0.5 * self._derived.plan_max_tilt_deg,
                    2.0 * self._config.envelope.terminal_max_tilt_deg,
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
                if pred_apogee_agl >= self._config.hop_altitude:
                    t_meco_kin = 0.0
                elif float(vel[2]) > 5.0:
                    a_thr_est = max(
                        out.throttle * caps_a.available_thrust / max(float(state.mass), 1.0),
                        caps_a.a_min,
                    )
                    dh_apo_dt = float(vel[2]) * (a_thr_est / max(caps_a.gravity, 0.1))
                    t_meco_kin = (self._config.hop_altitude - pred_apogee_agl) / max(
                        dh_apo_dt, 1.0
                    )
                else:
                    t_meco_kin = float("inf")
                t_rem_meco = (
                    min(rem, t_meco_kin) if self._ascent.last_error is None else t_meco_kin
                )
                near_meco_xy = lat_err <= lat_tol and (
                    t_rem_meco <= t_settle_meco
                    or pred_apogee_agl >= 0.94 * self._config.hop_altitude
                )
                if (
                    (high_alt and t_rem_meco <= t_settle_meco)
                    or near_meco_xy
                    or pred_apogee_agl >= 0.98 * self._config.hop_altitude
                ):
                    out.nose = meco_nose
                    out.tilt_override = min(
                        self._derived.cmd_max_tilt_deg,
                        max(
                            self._config.envelope.terminal_max_tilt_deg,
                            tilt_angle_deg(meco_nose) + 0.5,
                        ),
                    )
                elif high_alt and in_high_q_ascent:
                    aoa_cap = (
                        self._config.envelope.terminal_max_tilt_deg
                        if self._ascent.last_error is not None
                        else aoa_cap_plan
                    )
                    out.nose = clamp_angle_to_ref(out.nose, meco_nose, aoa_cap)
            return

        apex_err = float(
            np.linalg.norm(pos - np.asarray(self._apex_target.position, dtype=float))
        )
        if (
            (apex_err <= max(0.35 * self._derived.vessel_length, 3.0) and speed <= 2.5)
            or rem <= 0.15
            or (
                h_agl >= self._config.hop_altitude + self._derived.vessel_length
                and vel[2] <= 0.0
            )
        ):
            self._refresh_gate_for_mass(state)
            self._hover_start_ut = now_ut
            self._active_plan = None
            self._descent.reset()
            self._descent.refresh(state, target=self._gate_target)
            self._last_replan_ut = now_ut
            self._phase = HopPhase.APEX_HOVER

    def _step_apex_hover(
        self,
        state: FlightState,
        pos: np.ndarray,
        speed: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        assert self._derived is not None
        assert self._descent is not None
        assert self._hover is not None
        out.engine_lit = True
        out.solver_err = self._descent.last_error
        cand = self._descent.latest_plan()
        if cand is not None:
            self._active_plan = cand
        self._maybe_replan(self._descent, state, self._gate_target, now_ut=now_ut)
        out.throttle, nose_arr = self._hover.compute(
            state, np.asarray(self._apex_target.position, dtype=float)
        )
        out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
        out.des_p = self._apex_target.position
        out.des_v = (0.0, 0.0, 0.0)
        apex_err = float(
            np.linalg.norm(pos - np.asarray(self._apex_target.position, dtype=float))
        )
        if apex_err <= max(0.65 * self._derived.vessel_length, 6.0) and speed <= 2.5:
            if self._hover_start_ut is None:
                self._hover_start_ut = now_ut
        else:
            self._hover_start_ut = None
        hover_elapsed = 0.0 if self._hover_start_ut is None else now_ut - self._hover_start_ut
        plan_age = (
            float("inf") if self._active_plan is None else now_ut - self._active_plan.t0_ut
        )
        plan_fresh = (
            self._active_plan is not None
            and plan_age <= 2.5
            and (self._active_plan.duration - max(plan_age, 0.0)) > self._derived.replan_min_tgo
        )
        if hover_elapsed >= self._config.hover_duration and plan_fresh:
            self._refresh_gate_for_mass(state)
            self._dob.reset()
            self._descent.refresh(state, target=self._gate_target)
            self._last_replan_ut = now_ut
            self._phase = HopPhase.POWERED_DESCENT

    def _step_coast(
        self,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        h_agl: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        assert self._derived is not None
        assert self._descent is not None
        assert self._terminal is not None
        pad_z = float(self._pad_pos[2])
        out.engine_lit = False
        out.throttle = 0.0
        caps_c = self._derived.capabilities
        if self._drag is not None and density_at(self._drag, pos) > 1e-5:
            lead_blend = min(max((float(vel[2]) - 15.0) / 50.0, 0.0), 1.0)
            if lead_blend > 0.0:
                t_lead_c = (
                    min(caps_c.autopilot_smoothing_s + 0.5 * caps_c.tau_att, 0.75) * lead_blend
                )
                vel_aero = (
                    vel
                    + ballistic_accel(self._body, self._drag, pos, vel, float(state.mass))
                    * t_lead_c
                )
            else:
                vel_aero = vel
            aero_nose: Vec3 = coast_aero_nose(
                vel_aero, max_tilt_deg=0.75 * self._derived.plan_max_tilt_deg
            )
        else:
            aero_nose = (0.0, 0.0, 1.0)
        out.nose = aero_nose
        out.solver_err = self._descent.last_error

        _, _, t_to_apex = predict_ballistic_apogee(
            self._body, self._drag, pos, vel, float(state.mass), pad_z, dt=0.1
        )
        out.t_to_apex_coast = t_to_apex

        # Tier 1: switch to center engine in coast if already light enough for hover.
        f_c = self._config.center_thrust_fraction
        if (
            f_c is not None
            and not self._center_engine_only
            and not caps_c.can_hover
            and (float(vel[2]) <= 0.5 or t_to_apex <= 2.0)
        ):
            t_c = self._full_available_thrust * float(f_c)
            m_cur = max(float(state.mass), 1.0)
            u_lo_c, u_hi_c = self._config.propulsion.planning_bounds(self._config.throttle_margin)
            a_min_c = u_lo_c * t_c / m_cur
            a_brake_c_plan = (
                u_hi_c * t_c * math.cos(math.radians(self._derived.plan_max_tilt_deg)) / m_cur
                - caps_c.gravity
            )
            if a_min_c < caps_c.gravity and a_brake_c_plan >= 0.25 * caps_c.gravity:
                self._activate_center_engine(state, h_agl=h_agl, replan_descent=False)
                self._descent.reset()
                self._last_replan_ut = -1e9
                caps_c = self._derived.capabilities

        if caps_c.can_hover:
            if (
                (float(vel[2]) <= 0.5 or t_to_apex <= 1.0)
                and now_ut - self._last_replan_ut >= self._config.replan_period
            ):
                lead_s = min(max(self._last_solve_s, 0.15), 0.40)
                r_pred, v_pred = propagate_ballistic_for(
                    self._body, self._drag, pos, vel, float(state.mass), lead_s, dt=0.05
                )
                pred_state = replace(
                    state,
                    ut=now_ut + lead_s,
                    position=Vector3(float(r_pred[0]), float(r_pred[1]), float(r_pred[2])),
                    velocity=Vector3(float(v_pred[0]), float(v_pred[1]), float(v_pred[2])),
                )
                self._descent.refresh(
                    pred_state,
                    target=self._gate_target,
                    available_thrust=self._effective_available_thrust(state),
                    use_warm_start=False,
                )
                self._last_replan_ut = now_ut
        elif float(vel[2]) <= 0.5 or t_to_apex <= 3.0:
            have_sol = self._descent.latest_solution() is not None
            query_period = (
                self._config.replan_period
                if (not have_sol or self._last_hs_t_ig <= 6.0)
                else max(4.0 * self._config.replan_period, 1.0)
            )
            if now_ut - self._last_replan_ut >= query_period:
                a_min_net = max(caps_c.a_min_plan - caps_c.gravity, 0.1 * caps_c.gravity)
                a_nom_brake = a_min_net + 0.25 * max(
                    caps_c.a_brake_plan - a_min_net, 0.1 * caps_c.gravity
                )
                ig = predict_hoverslam_ignition(
                    self._body,
                    self._drag,
                    pos,
                    vel,
                    float(state.mass),
                    pad_z=pad_z,
                    h_gate=self._derived.h_gate,
                    v_gate=self._derived.v_gate,
                    a_nom_brake=a_nom_brake,
                )
                if ig is not None and ig[0] > 0.15:
                    t_ig, r_ig, v_ig = ig
                    self._last_hs_t_ig = t_ig
                    pred_state = replace(
                        state,
                        ut=now_ut + t_ig,
                        position=Vector3(float(r_ig[0]), float(r_ig[1]), float(r_ig[2])),
                        velocity=Vector3(float(v_ig[0]), float(v_ig[1]), float(v_ig[2])),
                    )
                    self._descent.refresh(
                        pred_state,
                        target=self._gate_target,
                        available_thrust=self._effective_available_thrust(state),
                        use_warm_start=have_sol,
                    )
                self._last_replan_ut = now_ut

        should_relight, use_sol_plan, prealign_nose = self._evaluate_coast_relight(
            state, now_ut=now_ut, h_agl=h_agl, pos=pos, vel=vel, aero_nose=aero_nose
        )
        if prealign_nose is not None:
            out.nose = prealign_nose
        if not should_relight:
            return
        if self._restarts_used >= self._config.propulsion.max_restarts:
            self._phase = HopPhase.ABORT
            return

        sol = self._descent.latest_solution()
        self._active_plan = sol.plan if (use_sol_plan and sol is not None) else None
        self._phase = HopPhase.POWERED_DESCENT
        self._dob.reset()
        out.engine_lit = True
        self._descent.refresh(
            state,
            target=self._gate_target,
            available_thrust=self._effective_available_thrust(state),
            use_warm_start=True,
        )
        self._last_replan_ut = now_ut
        if self._active_plan is not None:
            out.throttle, nose_arr, out.des_p, out.des_v = self._track_plan(
                self._active_plan, state
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
        else:
            out.throttle, nose_arr, out.tilt_override = self._terminal.compute(
                state,
                pad_position=self._pad_pos,
                h_agl=h_agl,
                available_thrust=self._effective_available_thrust(state),
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))

    def _step_powered_descent(
        self,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        h_agl: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        assert self._derived is not None
        assert self._descent is not None
        assert self._terminal is not None
        out.engine_lit = True
        out.solver_err = self._descent.last_error
        caps_d = self._derived.capabilities
        self._dob.update(state, pos, vel, now_ut, caps_d)

        # Tier 2: mid-burn 3->1 switchdown once center engine can safely brake to gate.
        f_c = self._config.center_thrust_fraction
        if (
            f_c is not None
            and not self._center_engine_only
            and not caps_d.can_hover
            and h_agl > self._derived.h_gate + self._derived.vessel_length
            and float(vel[2]) < 0.0
        ):
            t_c = self._full_available_thrust * float(f_c)
            m_cur = max(float(state.mass), 1.0)
            u_lo_c, u_hi_c = self._config.propulsion.planning_bounds(self._config.throttle_margin)
            a_min_c = u_lo_c * t_c / m_cur
            a_brake_c_plan = (
                u_hi_c * t_c * math.cos(math.radians(self._derived.plan_max_tilt_deg)) / m_cur
                - caps_d.gravity
            )
            if a_min_c < caps_d.gravity and a_brake_c_plan >= 0.15 * caps_d.gravity:
                v_dn_d = -float(vel[2])
                a_req_d = max(
                    v_dn_d * v_dn_d - self._derived.v_gate * self._derived.v_gate, 0.0
                ) / (2.0 * max(h_agl - self._derived.h_gate, 1.0))
                if a_req_d <= 0.60 * a_brake_c_plan:
                    self._activate_center_engine(state, h_agl=h_agl, replan_descent=True)

        self._accept_replan(self._descent.latest_plan(), now_ut)
        self._maybe_replan(self._descent, state, self._gate_target, now_ut=now_ut)

        eff_thr_d = self._effective_available_thrust(state)
        if self._active_plan is not None:
            _, u_hi_plan = self._config.propulsion.planning_bounds(
                self._config.throttle_margin
            )
            isp_now = float(state.specific_impulse)
            ve_now = isp_now * _G0 if isp_now > 1.0 else caps_d.exhaust_velocity
            tau_cbf = max(
                4.0 * caps_d.tau_thr,
                2.0 * caps_d.tau_att,
                2.0 * self._config.replan_period,
            )
            dry_m = (
                float(state.dry_mass) if float(state.dry_mass) > 0.0 else caps_d.dry_mass
            )
            min_accel_z = compute_braking_floor_accel(
                h_agl=h_agl,
                vz=float(vel[2]),
                mass=float(state.mass),
                dry_mass=dry_m,
                available_thrust=eff_thr_d,
                exhaust_velocity=ve_now,
                gravity=caps_d.gravity,
                h_gate=self._derived.h_gate,
                v_gate=self._derived.v_gate,
                u_hi_plan=u_hi_plan,
                plan_max_tilt_deg=self._derived.plan_max_tilt_deg,
                tau_cbf=tau_cbf,
            )
            rem_est = max(
                self._active_plan.duration - max(now_ut - self._active_plan.t0_ut, 0.0), 0.0
            )
            if float(vel[2]) < -self._derived.v_gate and h_agl > self._derived.h_gate:
                t_gate_kin = (
                    2.0
                    * (h_agl - self._derived.h_gate)
                    / max(-float(vel[2]) + self._derived.v_gate, 1.0)
                )
                t_rem_funnel = min(rem_est, t_gate_kin)
            elif h_agl <= self._derived.h_gate:
                t_rem_funnel = 0.0
            else:
                t_rem_funnel = rem_est
            term_deg = float(self._config.envelope.terminal_max_tilt_deg)
            om_plan = max(0.85 * caps_d.cmd_max_angular_rate_deg_s, 1.0)
            use_funnel = caps_d.can_hover or self._derived.meco_h_agl >= 1500.0
            t_hold = 2.0 * caps_d.tau_att if use_funnel else 0.0
            t_funnel = (
                max(self._derived.plan_max_tilt_deg - term_deg, 0.0) / om_plan + t_hold
            )
            funnel_tilt_deg: float | None = (
                min(
                    self._derived.cmd_max_tilt_deg,
                    term_deg + om_plan * max(t_rem_funnel - t_hold, 0.0),
                )
                if use_funnel
                else None
            )
            s_lat = min(
                max((t_rem_funnel - 0.5 * t_funnel) / max(0.5 * t_funnel, 0.5), 0.0), 1.0
            )
            d_hat = self._dob.estimate
            dob_for_track = np.array([d_hat[0] * s_lat, d_hat[1] * s_lat, d_hat[2]], dtype=float)
            out.throttle, nose_arr, out.des_p, out.des_v = self._track_plan(
                self._active_plan,
                state,
                max_tilt_deg=funnel_tilt_deg,
                min_accel_z=min_accel_z,
                disturbance_accel=dob_for_track,
            )
            if funnel_tilt_deg is not None:
                out.tilt_override = funnel_tilt_deg
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = rem_est
        else:
            out.throttle, nose_arr, out.tilt_override = self._terminal.compute(
                state,
                pad_position=self._pad_pos,
                h_agl=h_agl,
                available_thrust=eff_thr_d,
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = 999.0

        if (
            not self._derived.capabilities.can_hover
            and float(vel[2]) > 5.0
            and h_agl > 2.0 * self._derived.h_gate
        ):
            self._phase = HopPhase.ABORT
            out.engine_lit = False
            out.throttle = 0.0
            out.nose = (0.0, 0.0, 1.0)
        elif h_agl <= self._derived.h_gate or (
            rem <= 0.25 and h_agl <= 1.15 * self._derived.h_gate
        ):
            self._refresh_gate_for_mass(state, h_agl=h_agl)
            self._phase = HopPhase.TERMINAL_TOUCHDOWN
            self._contact_start_ut = None

    def _step_terminal_touchdown(
        self,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        speed: float,
        h_agl: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        assert self._derived is not None
        assert self._terminal is not None
        out.engine_lit = True
        over_lz = math.hypot(float(pos[0]), float(pos[1])) < 25.0
        h_td = (
            max(float(state.surface_altitude) - self._standing_height, 0.0)
            if (over_lz and float(state.surface_altitude) > 0.0)
            else h_agl
        )
        v_td = self._config.envelope.touchdown_speed

        # Tier 3: terminal 3->1 switchdown accounting for throttle-ramp transient.
        f_c = self._config.center_thrust_fraction
        if (
            f_c is not None
            and not self._center_engine_only
            and not self._derived.capabilities.can_hover
        ):
            g_t = self._derived.capabilities.gravity
            m_t = max(float(state.mass), 1.0)
            t_c = self._full_available_thrust * float(f_c)
            a_min_c_phys = self._config.propulsion.min_throttle * t_c / m_t
            a_brake_c_term = (
                self._config.propulsion.max_throttle
                * t_c
                * math.cos(math.radians(self._config.envelope.terminal_max_tilt_deg))
                / m_t
                - g_t
            )
            if a_min_c_phys < 0.90 * g_t and a_brake_c_term >= 0.05 * g_t:
                u_cur = max(self._guard.prev_throttle, self._config.propulsion.min_throttle)
                u_hover_c = min(g_t * m_t / max(t_c, 1e-6), self._config.propulsion.max_throttle)
                tau_ramp = (
                    max(u_hover_c - u_cur, 0.0) / self._config.propulsion.max_throttle_rate
                )
                dv_ramp = 0.5 * max(g_t - u_cur * t_c / m_t, 0.0) * tau_ramp
                v_dn_t = max(-float(vel[2]), 0.0)
                dh_ramp = (v_dn_t + 0.5 * dv_ramp) * tau_ramp
                v_after = v_dn_t + dv_ramp
                h_after = h_td - dh_ramp
                if (
                    h_after > 1.5
                    and max(v_after * v_after - v_td * v_td, 0.0)
                    / (2.0 * max(h_after - 0.5, 0.5))
                    <= 0.60 * a_brake_c_term
                ):
                    self._activate_center_engine(state, h_agl=h_td, replan_descent=False)

        out.throttle, nose_arr, out.tilt_override = self._terminal.compute(
            state,
            pad_position=self._pad_pos,
            h_agl=h_td,
            available_thrust=self._effective_available_thrust(state),
        )
        out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
        out.des_p = self._landing_target.position
        out.des_v = self._landing_target.velocity

        can_hover_td = self._can_hover_terminal(state)
        if float(vel[2]) > max(2.5 * v_td, 2.5) and (
            not can_hover_td
            or h_td > max(1.5 * self._derived.h_gate, 15.0)
            or h_td <= 1.0
            or float(vel[2]) > 5.0
        ):
            self._phase = HopPhase.ABORT
            out.engine_lit = False
            out.throttle = 0.0
            out.nose = (0.0, 0.0, 1.0)
            out.tilt_override = self._config.envelope.terminal_max_tilt_deg
            return

        debounce = (
            self._config.touchdown_debounce_s
            if can_hover_td
            else min(self._config.touchdown_debounce_s, 0.04)
        )
        in_contact = (
            state.landed and h_td < max(0.25 * self._derived.vessel_length, 2.0)
        ) or (h_td <= 0.08 and abs(float(vel[2])) < 0.15 and speed < 0.30)
        if in_contact:
            if self._contact_start_ut is None:
                self._contact_start_ut = now_ut
            if now_ut - self._contact_start_ut >= debounce:
                out.engine_lit = False
                out.throttle = 0.0
                out.nose = (0.0, 0.0, 1.0)
                out.tilt_override = self._config.envelope.terminal_max_tilt_deg
                self._settle_start_ut = now_ut
                self._phase = HopPhase.SETTLE
        else:
            self._contact_start_ut = None

    def _step_settle(self, now_ut: float, out: _TickOutput) -> None:
        out.engine_lit = False
        out.throttle = 0.0
        out.nose = (0.0, 0.0, 1.0)
        out.tilt_override = self._config.envelope.terminal_max_tilt_deg
        if (
            self._settle_start_ut is not None
            and now_ut - self._settle_start_ut >= self._config.settle_duration
        ):
            self._phase = HopPhase.COMPLETE

    def step(self, state: FlightState, *, dt: float | None = None) -> MissionCommand:
        """Advance the mission state machine by one control tick."""
        if not self._started:
            self.start(state)

        assert self._derived is not None
        now_ut = float(state.ut)
        step_dt = (
            (0.02 if self._prev_ut is None else max(now_ut - self._prev_ut, 1e-4))
            if dt is None
            else max(float(dt), 1e-4)
        )
        self._prev_ut = now_ut

        pad_z = float(self._pad_pos[2])
        h_agl = max(float(state.position.z) - pad_z, 0.0)
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        speed = float(np.linalg.norm(vel))
        out = _TickOutput(tilt_override=self._derived.cmd_max_tilt_deg)

        if self._phase == HopPhase.PAD_CLEAR:
            self._step_pad_clear(state, now_ut, out)
        elif self._phase == HopPhase.ASCENT_DIVERT:
            self._step_ascent_divert(state, pos, vel, speed, h_agl, now_ut, out)
        elif self._phase == HopPhase.APEX_HOVER:
            self._step_apex_hover(state, pos, speed, now_ut, out)
        elif self._phase == HopPhase.COAST:
            self._step_coast(state, pos, vel, h_agl, now_ut, out)
        elif self._phase == HopPhase.POWERED_DESCENT:
            self._step_powered_descent(state, pos, vel, h_agl, now_ut, out)
        elif self._phase == HopPhase.TERMINAL_TOUCHDOWN:
            self._step_terminal_touchdown(state, pos, vel, speed, h_agl, now_ut, out)
        elif self._phase == HopPhase.SETTLE:
            self._step_settle(now_ut, out)
        elif self._phase in (HopPhase.COMPLETE, HopPhase.ABORT):
            out.tilt_override = self._config.envelope.terminal_max_tilt_deg

        self._record_lit_transition(out.engine_lit)
        guarded = self._guard.apply(
            out.throttle,
            out.nose,
            step_dt,
            engine_lit=out.engine_lit,
            max_tilt_deg=out.tilt_override,
            max_angular_rate_deg_s=self._derived.capabilities.cmd_max_angular_rate_deg_s,
        )
        legs_cmd = self._update_legs(h_agl, float(vel[2]))
        brakes_cmd = self._update_brakes(vz=float(vel[2]), t_to_apex=out.t_to_apex_coast)
        return MissionCommand(
            phase=self._phase,
            throttle=guarded.throttle,
            nose=guarded.nose,
            legs=legs_cmd,
            rcs=self._phase not in (HopPhase.COMPLETE, HopPhase.ABORT),
            engine_lit=out.engine_lit,
            active_plan=self._active_plan,
            guarded=guarded,
            done=self._phase in (HopPhase.COMPLETE, HopPhase.ABORT),
            desired_position=out.des_p,
            desired_velocity=out.des_v,
            restarts_used=self._restarts_used,
            solver_error=out.solver_err,
            brakes=brakes_cmd,
            center_engine_only=self._center_engine_only,
        )
