"""Reusable composite vertical-landing flight mode (zero mission/kRPC imports).

Encapsulates the full descent-to-touchdown closed-loop autopilot shared across
VTVL hops, RTLS boostback recoveries, and RTRS recovery-ship landings:

* Coast aerodynamic alignment, airbrake latch, and hover/hoverslam relight
  scheduling (:func:`evaluate_coast_relight` + :meth:`BallisticModel.predict_hoverslam_ignition`)
* Powered descent with DOB update, MPC replanning, Tsiolkovsky CBF braking floor,
  and upright terminal tilt funnel
* Terminal touchdown guidance, multi-engine cluster switchdown (3->1 / 9->1) with
  flare retuning, offset/moving pad targeting, radar blending, upward-bounce
  abort, debounced contact detection, settle hold, and gear deploy lead timing
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import StrEnum

import numpy as np

from ...specs import BodySpec, DragSpec
from ...types import FlightState, Vector3
from ..constraints import Vec3
from ..control.estimation import DisturbanceObserver
from ..control.ignition import (
    RelightConfig,
    compute_braking_floor_accel,
    compute_descent_funnel,
    evaluate_coast_relight,
)
from ..control.propulsion import ClusterPolicyConfig, EngineClusterPolicy
from ..control.terminal import TerminalTouchdownController
from ..control.tracking import PlanTrackingController, coast_aero_nose
from ..control.tuning import (
    LandingTuning,
    LandingTuningConfig,
    compute_center_engine_terminal_flare,
    derive_landing_tuning,
)
from ..dynamics.ballistics import BallisticModel
from ..plan import Plan, TerminalTarget
from ..planning.pdg import PdgConfig, PdgSolution, PdgSolver
from ..planning.replan import ReplanPolicy
from ..planning.service import PdgPlanner, PdgPlannerProtocol, PdgSolveService
from .base import ModeCommand, ModeStatus

_G0 = 9.80665

__all__ = [
    "LandingStage",
    "VerticalLandingConfig",
    "VerticalLandingMode",
]


class LandingStage(StrEnum):
    """Internal stages of :class:`VerticalLandingMode`."""

    IDLE = "idle"
    COAST = "coast"
    POWERED_DESCENT = "powered_descent"
    TERMINAL_TOUCHDOWN = "terminal_touchdown"
    SETTLE = "settle"
    COMPLETE = "complete"
    ABORT = "abort"


@dataclass(frozen=True, slots=True)
class VerticalLandingConfig:
    """Configuration for :class:`VerticalLandingMode`."""

    tuning: LandingTuningConfig = field(default_factory=LandingTuningConfig)
    braking_safety_factor: float = 0.78
    glide_slope_relight_fraction: float = 0.80
    relight_throttle_fraction: float = 0.55
    gear_deploy_lead_time: float = 4.0
    touchdown_debounce_s: float = 0.15
    settle_duration: float = 1.5
    n_steps: int = 21
    use_terminal_funnel: bool | None = None
    max_h_gate: float | None = None
    default_h_ref_for_mass: float | None = None

    def __post_init__(self) -> None:
        if not 0.05 <= self.braking_safety_factor <= 1.0:
            raise ValueError(
                "braking_safety_factor must be in [0.05, 1.0], got "
                f"{self.braking_safety_factor}"
            )
        if self.touchdown_debounce_s < 0.0:
            raise ValueError(
                f"touchdown_debounce_s must be >= 0, got {self.touchdown_debounce_s}"
            )
        if self.settle_duration < 0.0:
            raise ValueError(f"settle_duration must be >= 0, got {self.settle_duration}")

    def cluster_policy_config(self) -> ClusterPolicyConfig:
        """Build the config for :class:`EngineClusterPolicy`."""
        return ClusterPolicyConfig(
            propulsion=self.tuning.propulsion,
            envelope=self.tuning.envelope,
            throttle_margin=self.tuning.throttle_margin,
            center_thrust_fraction=self.tuning.center_thrust_fraction,
            powered_pitch_torque_nm=self.tuning.powered_pitch_torque_nm,
        )

    def relight_config(self) -> RelightConfig:
        """Build the config for :func:`evaluate_coast_relight`."""
        return RelightConfig(
            propulsion=self.tuning.propulsion,
            envelope=self.tuning.envelope,
            throttle_margin=self.tuning.throttle_margin,
            replan_period=self.tuning.replan_period,
            braking_safety_factor=self.braking_safety_factor,
            glide_slope_relight_fraction=self.glide_slope_relight_fraction,
            relight_throttle_fraction=self.relight_throttle_fraction,
        )


def _plan_priority(plan: Plan | None, now_ut: float) -> float:
    """Scheduling urgency (s): ``0.0`` when no active plan, else remaining ``t_go``."""
    if plan is None:
        return 0.0
    return max(plan.duration - max(now_ut - plan.t0_ut, 0.0), 0.0)


@dataclass(slots=True)
class _LandingRuntime:
    tuning: LandingTuning
    planner: PdgPlannerProtocol
    tracker: PlanTrackingController
    terminal: TerminalTouchdownController
    pad_pos: np.ndarray
    pad_vel: np.ndarray
    standing_height: float
    gate_target: TerminalTarget
    landing_target: TerminalTarget
    use_funnel: bool
    active_plan: Plan | None = None
    contact_start_ut: float | None = None
    settle_start_ut: float | None = None
    last_hs_t_ig: float = float("inf")


def _make_gate_target(
    pad_pos: np.ndarray, pad_vel: np.ndarray, tuning: LandingTuning
) -> TerminalTarget:
    return TerminalTarget(
        position=(float(pad_pos[0]), float(pad_pos[1]), float(pad_pos[2]) + tuning.h_gate),
        velocity=(
            float(pad_vel[0]),
            float(pad_vel[1]),
            float(pad_vel[2]) - tuning.v_gate,
        ),
    )


def _make_landing_target(
    pad_pos: np.ndarray, pad_vel: np.ndarray, touchdown_speed: float
) -> TerminalTarget:
    return TerminalTarget(
        position=(float(pad_pos[0]), float(pad_pos[1]), float(pad_pos[2])),
        velocity=(
            float(pad_vel[0]),
            float(pad_vel[1]),
            float(pad_vel[2]) - float(touchdown_speed),
        ),
    )


class VerticalLandingMode:
    """Reusable coast -> powered-descent -> terminal-touchdown -> settle mode."""

    def __init__(
        self,
        body: BodySpec,
        drag: DragSpec | None,
        *,
        config: VerticalLandingConfig | None = None,
        ballistics: BallisticModel | None = None,
        engine_policy: EngineClusterPolicy | None = None,
        descent_planner: PdgPlannerProtocol | None = None,
        solve_service: PdgSolveService | None = None,
        booster_id: str = "default",
    ) -> None:
        self._body = body
        self._drag = drag
        self._has_drag = drag is not None
        self._config = config if config is not None else VerticalLandingConfig()
        self._ballistics = (
            ballistics if ballistics is not None else BallisticModel.from_specs(body, drag)
        )
        self._engine_policy = (
            engine_policy
            if engine_policy is not None
            else EngineClusterPolicy(self._config.cluster_policy_config())
        )
        self._injected_planner = descent_planner
        self._solve_service = solve_service
        self._booster_id = booster_id
        self._dob = DisturbanceObserver(body, drag)
        self._replan_policy = ReplanPolicy(self._config.tuning.replan_period)
        self._replan_enabled = True
        self._stage = LandingStage.IDLE
        self._brakes_cmd = False
        self._abort_reason: str | None = None
        self._runtime: _LandingRuntime | None = None

    def __enter__(self) -> VerticalLandingMode:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    @property
    def config(self) -> VerticalLandingConfig:
        return self._config

    @property
    def stage(self) -> LandingStage:
        return self._stage

    @property
    def tuning(self) -> LandingTuning | None:
        return None if self._runtime is None else self._runtime.tuning

    @property
    def pad_position(self) -> np.ndarray:
        if self._runtime is None:
            return np.zeros(3, dtype=float)
        return self._runtime.pad_pos.copy()

    @property
    def pad_velocity(self) -> np.ndarray:
        if self._runtime is None:
            return np.zeros(3, dtype=float)
        return self._runtime.pad_vel.copy()

    @property
    def gate_target(self) -> TerminalTarget:
        return (
            TerminalTarget((0.0, 0.0, 0.0))
            if self._runtime is None
            else self._runtime.gate_target
        )

    @property
    def landing_target(self) -> TerminalTarget:
        return (
            TerminalTarget((0.0, 0.0, 0.0))
            if self._runtime is None
            else self._runtime.landing_target
        )

    @property
    def active_plan(self) -> Plan | None:
        return None if self._runtime is None else self._runtime.active_plan

    @property
    def engine_policy(self) -> EngineClusterPolicy:
        return self._engine_policy

    @property
    def replan_policy(self) -> ReplanPolicy:
        return self._replan_policy

    @property
    def planner(self) -> PdgPlannerProtocol | None:
        return None if self._runtime is None else self._runtime.planner

    @property
    def replan_enabled(self) -> bool:
        return self._replan_enabled

    @replan_enabled.setter
    def replan_enabled(self, value: bool) -> None:
        self._replan_enabled = bool(value)

    def _require_runtime(self) -> _LandingRuntime:
        if self._runtime is None:
            raise RuntimeError("VerticalLandingMode.initialize() must be called before use")
        return self._runtime

    def _build_planner(self, tuning: LandingTuning, *, use_funnel: bool) -> PdgPlannerProtocol:
        if self._injected_planner is not None:
            return self._injected_planner
        caps = tuning.capabilities
        env = self._config.tuning.envelope
        env_plan = replace(
            env,
            plan_tilt_margin_deg=max(env.max_tilt_deg - tuning.plan_max_tilt_deg, 0.0),
            max_angular_rate_deg_s=0.85 * caps.cmd_max_angular_rate_deg_s,
        )
        des_cfg = PdgConfig(
            n_nodes=self._config.n_steps,
            propulsion=self._config.tuning.propulsion,
            envelope=env_plan,
            throttle_margin=self._config.tuning.throttle_margin,
            enforce_glide_slope=True,
            terminal_upright_nodes=4 if use_funnel else 2,
            terminal_hold_s=2.0 * caps.tau_att if use_funnel else 0.0,
        )
        solver = PdgSolver(self._body, self._drag, config=des_cfg)
        if self._solve_service is not None:
            slot_id = f"{self._booster_id}:descent"
            self._solve_service.register(slot_id, solver, replace=True)
            return self._solve_service.planner(slot_id)
        return PdgPlanner(solver, name="pdg-descent")

    def initialize(
        self,
        initial_state: FlightState,
        *,
        pad_position: Vec3 | np.ndarray,
        standing_height: float,
        pad_velocity: Vec3 = (0.0, 0.0, 0.0),
        use_terminal_funnel: bool | None = None,
        initial_tuning: LandingTuning | None = None,
        reset_engine_policy: bool = True,
    ) -> LandingTuning:
        """Bind pad target, derive or accept initial tuning, and start the planner."""
        self.close()
        pad_pos = np.asarray(pad_position, dtype=float).copy()
        pad_vel = np.asarray(pad_velocity, dtype=float).copy()
        if reset_engine_policy:
            self._engine_policy.reset(initial_state)

        if initial_tuning is not None:
            tuning = initial_tuning
        else:
            h_ref = self._config.default_h_ref_for_mass
            tuning = derive_landing_tuning(
                self._body,
                self._engine_policy.state_for_derivation(initial_state),
                self._config.tuning,
                pad_z=float(pad_pos[2]),
                center_engine_only=self._engine_policy.center_engine_only,
                h_ref_for_mass=h_ref,
                max_h_gate=self._config.max_h_gate,
                powered_pitch_torque_nm=self._engine_policy.effective_powered_torque(),
            )

        if use_terminal_funnel is not None:
            use_funnel = bool(use_terminal_funnel)
        elif self._config.use_terminal_funnel is not None:
            use_funnel = bool(self._config.use_terminal_funnel)
        else:
            use_funnel = tuning.capabilities.can_hover

        planner = self._build_planner(tuning, use_funnel=use_funnel)
        tracker = PlanTrackingController.from_tuning(self._config.tuning.propulsion, tuning)
        terminal = TerminalTouchdownController.from_tuning(
            self._config.tuning.propulsion,
            self._config.tuning.envelope,
            tuning,
        )
        gate_target = _make_gate_target(pad_pos, pad_vel, tuning)
        landing_target = _make_landing_target(
            pad_pos, pad_vel, self._config.tuning.envelope.touchdown_speed
        )

        self._dob.reset()
        self._replan_policy.reset_full(float(initial_state.ut))
        planner.reset()
        planner.start()

        self._runtime = _LandingRuntime(
            tuning=tuning,
            planner=planner,
            tracker=tracker,
            terminal=terminal,
            pad_pos=pad_pos,
            pad_vel=pad_vel,
            standing_height=float(standing_height),
            gate_target=gate_target,
            landing_target=landing_target,
            use_funnel=use_funnel,
        )
        self._stage = LandingStage.IDLE
        self._brakes_cmd = False
        self._abort_reason = None
        return tuning

    def close(self) -> None:
        """Stop the background descent planner thread."""
        if self._runtime is not None:
            self._runtime.planner.stop()

    def warmup(self) -> None:
        """Warm up the descent planner if it exposes a ``warmup()`` hook."""
        rt = self._require_runtime()
        warmup_fn = getattr(rt.planner, "warmup", None)
        if callable(warmup_fn):
            warmup_fn()

    def wait_idle(self, timeout: float = 5.0) -> bool:
        """Wait for any pending/active descent solve to complete."""
        if self._runtime is None:
            return True
        return self._runtime.planner.wait_idle(timeout=timeout)

    def latest_plan(self) -> Plan | None:
        """Return the latest background descent plan, if available."""
        return None if self._runtime is None else self._runtime.planner.latest_plan()

    def latest_solution(self) -> PdgSolution | None:
        """Return the latest background descent solution, if available."""
        return None if self._runtime is None else self._runtime.planner.latest_solution()

    def set_active_plan(self, plan: Plan | None) -> None:
        """Explicitly replace the active descent plan."""
        self._require_runtime().active_plan = plan

    def update_pad_target(
        self,
        pad_position: Vec3 | np.ndarray,
        *,
        pad_velocity: Vec3 | None = None,
        standing_height: float | None = None,
    ) -> None:
        """Update the landing pad pose/velocity (e.g. moving RTRS recovery ship)."""
        rt = self._require_runtime()
        rt.pad_pos = np.asarray(pad_position, dtype=float).copy()
        if pad_velocity is not None:
            rt.pad_vel = np.asarray(pad_velocity, dtype=float).copy()
        if standing_height is not None:
            rt.standing_height = float(standing_height)
        rt.gate_target = _make_gate_target(rt.pad_pos, rt.pad_vel, rt.tuning)
        rt.landing_target = _make_landing_target(
            rt.pad_pos, rt.pad_vel, self._config.tuning.envelope.touchdown_speed
        )

    def refresh_for_mass(
        self, state: FlightState, *, h_agl: float | None = None
    ) -> LandingTuning:
        """Re-derive landing gate and controller gains for current mass/thrust."""
        rt = self._require_runtime()
        state_eff = self._engine_policy.state_for_derivation(state)
        if self._config.default_h_ref_for_mass is not None:
            cap_h = float(self._config.default_h_ref_for_mass)
            raw_h = (
                float(h_agl)
                if h_agl is not None
                else float(state.position.z) - float(rt.pad_pos[2])
            )
            h_ref: float | None = min(max(raw_h, 0.0), cap_h)
        else:
            h_ref = (
                max(float(h_agl), 0.0)
                if h_agl is not None
                else max(float(state.position.z) - float(rt.pad_pos[2]), 0.0)
            )
        tuning = derive_landing_tuning(
            self._body,
            state_eff,
            self._config.tuning,
            pad_z=float(rt.pad_pos[2]),
            center_engine_only=self._engine_policy.center_engine_only,
            h_ref_for_mass=h_ref,
            max_h_gate=self._config.max_h_gate,
            powered_pitch_torque_nm=self._engine_policy.effective_powered_torque(),
        )
        rt.tuning = tuning
        rt.gate_target = _make_gate_target(rt.pad_pos, rt.pad_vel, tuning)
        rt.tracker.apply_tuning(tuning)
        rt.terminal.apply_tuning(tuning)
        return tuning

    def activate_center_engine(
        self,
        state: FlightState,
        *,
        h_agl: float,
        replan_descent: bool,
    ) -> LandingTuning:
        """Switch to center-engine-only mode, retune flare, and optionally replan."""
        rt = self._require_runtime()
        self._engine_policy.activate_center_engine()
        self._dob.reset()
        tuning = self.refresh_for_mass(state, h_agl=h_agl)
        caps = tuning.capabilities
        t_c = self._engine_policy.effective_available_thrust(state)
        flare = compute_center_engine_terminal_flare(
            caps,
            self._config.tuning.propulsion,
            self._config.tuning.envelope,
            mass=float(state.mass),
            center_thrust=t_c,
        )
        if flare is not None:
            a_term_c, h_flare_c = flare
            v_td = float(self._config.tuning.envelope.touchdown_speed)
            rt.terminal.configure(
                gravity=caps.gravity,
                handoff_alt=tuning.h_gate,
                decel=a_term_c,
                flare_alt=h_flare_c,
                max_vz=max(tuning.v_gate * 1.25, v_td * 2.0),
                kz=tuning.terminal_kz,
                kp_xy=tuning.terminal_kp_xy,
                kd_xy=tuning.terminal_kd_xy,
                entry_tilt_deg=tuning.terminal_entry_tilt_deg,
            )
        if replan_descent:
            rt.active_plan = None
            rt.planner.refresh(
                state,
                target=rt.gate_target,
                available_thrust=t_c,
                use_warm_start=False,
                priority=0.0,
            )
            self._replan_policy.mark_replanned(float(state.ut))
        return tuning

    def preplan_descent(
        self,
        state: FlightState,
        *,
        reset_planner: bool = False,
        force: bool = False,
    ) -> Plan | None:
        """Keep the descent trajectory warm prior to entering powered descent."""
        rt = self._require_runtime()
        now_ut = float(state.ut)
        if reset_planner:
            rt.active_plan = None
            rt.planner.reset()
        cand = rt.planner.latest_plan()
        if cand is not None:
            rt.active_plan = cand
        if force:
            rt.planner.refresh(
                state,
                target=rt.gate_target,
                available_thrust=self._engine_policy.effective_available_thrust(state),
                priority=_plan_priority(rt.active_plan, now_ut),
            )
            self._replan_policy.mark_replanned(now_ut)
        elif self._replan_enabled:
            self._maybe_replan(rt, state, now_ut=now_ut)
        return rt.active_plan

    def enter(
        self,
        stage: LandingStage,
        state: FlightState,
        *,
        refresh_mass: bool = False,
        h_agl: float | None = None,
        clear_plan: bool = False,
        reset_planner: bool = False,
        trigger_replan: bool = False,
        active_plan: Plan | None = None,
    ) -> None:
        """Transition explicitly to *stage* and synchronize internal timers/planners."""
        rt = self._require_runtime()
        now_ut = float(state.ut)
        if refresh_mass:
            self.refresh_for_mass(state, h_agl=h_agl)
        if clear_plan:
            rt.active_plan = None
        if active_plan is not None:
            rt.active_plan = active_plan
        if reset_planner:
            rt.planner.reset()
            self._replan_policy.reset()
            rt.last_hs_t_ig = float("inf")

        self._stage = stage
        self._abort_reason = None
        if stage == LandingStage.COAST:
            self._brakes_cmd = False
        elif stage == LandingStage.POWERED_DESCENT:
            self._brakes_cmd = True
            self._dob.reset()
        elif stage == LandingStage.TERMINAL_TOUCHDOWN:
            self._brakes_cmd = True
            rt.contact_start_ut = None
        elif stage == LandingStage.SETTLE:
            self._brakes_cmd = True
            rt.settle_start_ut = now_ut

        if trigger_replan:
            rt.planner.refresh(
                state,
                target=rt.gate_target,
                available_thrust=self._engine_policy.effective_available_thrust(state),
                priority=_plan_priority(rt.active_plan, now_ut),
            )
            self._replan_policy.mark_replanned(now_ut)

    def _maybe_replan(
        self,
        rt: _LandingRuntime,
        state: FlightState,
        *,
        now_ut: float,
        use_warm_start: bool = True,
    ) -> None:
        if not self._replan_policy.should_replan(
            rt.active_plan,
            state,
            rt.gate_target,
            now_ut,
            replan_min_tgo=rt.tuning.replan_min_tgo,
            min_freeze_radius=max(4.0 * rt.tuning.h_gate, 3.0 * rt.tuning.vessel_length),
            use_warm_start=use_warm_start,
        ):
            return
        rt.planner.refresh(
            state,
            target=rt.gate_target,
            available_thrust=self._engine_policy.effective_available_thrust(state),
            use_warm_start=use_warm_start,
            priority=_plan_priority(rt.active_plan, now_ut),
        )
        self._replan_policy.mark_replanned(now_ut)

    def _update_legs(
        self, rt: _LandingRuntime, h_agl: float, vz: float, now_ut: float
    ) -> bool | None:
        should_check = self._stage in (
            LandingStage.POWERED_DESCENT,
            LandingStage.TERMINAL_TOUCHDOWN,
            LandingStage.SETTLE,
            LandingStage.COMPLETE,
        ) or (self._stage == LandingStage.COAST and vz < -0.5)
        if not should_check:
            return None
        if rt.active_plan is not None:
            rem = max(
                rt.active_plan.duration - max(now_ut - rt.active_plan.t0_ut, 0.0),
                0.0,
            )
            t_go_est = rem + rt.tuning.t_term_est
        else:
            t_go_est = h_agl / max(-vz, 1.0)
        if (
            t_go_est <= self._config.gear_deploy_lead_time
            or h_agl <= 2.5 * rt.tuning.h_gate
        ):
            return True
        return None

    def _step_coast(
        self,
        rt: _LandingRuntime,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        h_agl: float,
        now_ut: float,
        *,
        allow_relight: bool,
    ) -> ModeCommand:
        pad_z = float(rt.pad_pos[2])
        caps_c = rt.tuning.capabilities
        if self._has_drag and self._ballistics.density_at(pos) > 1e-5:
            lead_blend = min(max((float(vel[2]) - 15.0) / 50.0, 0.0), 1.0)
            if lead_blend > 0.0:
                t_lead_c = (
                    min(caps_c.autopilot_smoothing_s + 0.5 * caps_c.tau_att, 0.75) * lead_blend
                )
                vel_aero = vel + self._ballistics.accel(pos, vel, float(state.mass)) * t_lead_c
            else:
                vel_aero = vel
            aero_nose: Vec3 = coast_aero_nose(
                vel_aero, max_tilt_deg=0.75 * rt.tuning.plan_max_tilt_deg
            )
        else:
            aero_nose = (0.0, 0.0, 1.0)
        nose: Vec3 = aero_nose
        solver_err = rt.planner.last_error

        _, _, t_to_apex = self._ballistics.predict_apogee(
            pos, vel, float(state.mass), pad_z, dt=0.1
        )
        if float(vel[2]) <= 0.0 or t_to_apex <= 2.0:
            self._brakes_cmd = True

        if self._engine_policy.should_switch_in_coast(
            state,
            capabilities=caps_c,
            plan_max_tilt_deg=rt.tuning.plan_max_tilt_deg,
            vz=float(vel[2]),
            t_to_apex=t_to_apex,
        ):
            self.activate_center_engine(state, h_agl=h_agl, replan_descent=False)
            rt.planner.reset()
            self._replan_policy.reset()
            caps_c = rt.tuning.capabilities

        replan_period = self._config.tuning.replan_period
        if self._replan_enabled:
            if caps_c.can_hover:
                if (
                    (float(vel[2]) <= 0.5 or t_to_apex <= 1.0)
                    and now_ut - self._replan_policy.last_replan_ut >= replan_period
                ):
                    lead_s = min(max(self._replan_policy.last_solve_s, 0.15), 0.40)
                    r_pred, v_pred = self._ballistics.propagate_for(
                        pos, vel, float(state.mass), lead_s, dt=0.05
                    )
                    pred_state = replace(
                        state,
                        ut=now_ut + lead_s,
                        position=Vector3(float(r_pred[0]), float(r_pred[1]), float(r_pred[2])),
                        velocity=Vector3(float(v_pred[0]), float(v_pred[1]), float(v_pred[2])),
                    )
                    rt.planner.refresh(
                        pred_state,
                        target=rt.gate_target,
                        available_thrust=self._engine_policy.effective_available_thrust(state),
                        use_warm_start=False,
                        priority=max(h_agl / max(-float(vel[2]), 1.0), 0.0),
                    )
                    self._replan_policy.mark_replanned(now_ut)
            elif float(vel[2]) <= 0.5 or t_to_apex <= 3.0:
                have_sol = rt.planner.latest_solution() is not None
                query_period = (
                    replan_period
                    if (not have_sol or rt.last_hs_t_ig <= 6.0)
                    else max(4.0 * replan_period, 1.0)
                )
                if now_ut - self._replan_policy.last_replan_ut >= query_period:
                    a_min_net = max(caps_c.a_min_plan - caps_c.gravity, 0.1 * caps_c.gravity)
                    a_nom_brake = a_min_net + 0.25 * max(
                        caps_c.a_brake_plan - a_min_net, 0.1 * caps_c.gravity
                    )
                    ig = self._ballistics.predict_hoverslam_ignition(
                        pos,
                        vel,
                        float(state.mass),
                        pad_z=pad_z,
                        h_gate=rt.tuning.h_gate,
                        v_gate=rt.tuning.v_gate,
                        a_nom_brake=a_nom_brake,
                    )
                    if ig is not None and ig[0] > 0.15:
                        t_ig, r_ig, v_ig = ig
                        rt.last_hs_t_ig = t_ig
                        pred_state = replace(
                            state,
                            ut=now_ut + t_ig,
                            position=Vector3(float(r_ig[0]), float(r_ig[1]), float(r_ig[2])),
                            velocity=Vector3(float(v_ig[0]), float(v_ig[1]), float(v_ig[2])),
                        )
                        rt.planner.refresh(
                            pred_state,
                            target=rt.gate_target,
                            available_thrust=self._engine_policy.effective_available_thrust(
                                state
                            ),
                            use_warm_start=have_sol,
                            priority=(
                                max(t_ig, 0.0)
                                + max(
                                    max(float(r_ig[2]) - pad_z, 0.0)
                                    / max(-float(v_ig[2]), 1.0),
                                    0.0,
                                )
                            ),
                        )
                    self._replan_policy.mark_replanned(now_ut)

        sol = rt.planner.latest_solution()
        if sol is not None:
            self._replan_policy.record_solve_time_ms(sol.solve_time_ms)
        eff_thr = self._engine_policy.effective_available_thrust(state)
        decision = evaluate_coast_relight(
            config=self._config.relight_config(),
            capabilities=rt.tuning.capabilities,
            plan_max_tilt_deg=rt.tuning.plan_max_tilt_deg,
            cmd_max_tilt_deg=rt.tuning.cmd_max_tilt_deg,
            h_gate=rt.tuning.h_gate,
            v_gate=rt.tuning.v_gate,
            vessel_length=rt.tuning.vessel_length,
            ballistics=self._ballistics,
            has_drag=self._has_drag,
            state=state,
            sol=sol,
            available_thrust=eff_thr,
            pad_z=pad_z,
            now_ut=now_ut,
            h_agl=h_agl,
            pos=pos,
            vel=vel,
            aero_nose=aero_nose,
            pad_xy=(float(rt.pad_pos[0]), float(rt.pad_pos[1])),
        )
        if decision.prealign_nose is not None:
            nose = decision.prealign_nose
        if not decision.should_relight:
            return ModeCommand(
                status=ModeStatus.RUNNING,
                throttle=0.0,
                nose=nose,
                engine_lit=False,
                tilt_limit_deg=rt.tuning.cmd_max_tilt_deg,
                active_plan=rt.active_plan,
                legs=self._update_legs(rt, h_agl, float(vel[2]), now_ut),
                brakes=self._brakes_cmd,
                center_engine_only=self._engine_policy.center_engine_only,
                solver_error=solver_err,
                stage=self._stage.value,
            )
        if not allow_relight:
            self._stage = LandingStage.ABORT
            self._abort_reason = "max_restarts_exceeded"
            return ModeCommand(
                status=ModeStatus.ABORT,
                throttle=0.0,
                nose=nose,
                engine_lit=False,
                tilt_limit_deg=self._config.tuning.envelope.terminal_max_tilt_deg,
                active_plan=rt.active_plan,
                legs=self._update_legs(rt, h_agl, float(vel[2]), now_ut),
                brakes=self._brakes_cmd,
                center_engine_only=self._engine_policy.center_engine_only,
                solver_error=solver_err,
                stage=self._stage.value,
                reason=self._abort_reason,
            )

        rt.active_plan = sol.plan if (decision.use_solution_plan and sol is not None) else None
        self._stage = LandingStage.POWERED_DESCENT
        self._brakes_cmd = True
        self._dob.reset()
        rt.planner.refresh(
            state,
            target=rt.gate_target,
            available_thrust=eff_thr,
            use_warm_start=True,
            priority=_plan_priority(rt.active_plan, now_ut),
        )
        self._replan_policy.mark_replanned(now_ut)
        tilt_limit = rt.tuning.cmd_max_tilt_deg
        des_p: Vec3 | None = None
        des_v: Vec3 | None = None
        if rt.active_plan is not None:
            throttle, nose_arr, des_p, des_v = rt.tracker.compute(
                rt.active_plan, state, available_thrust=eff_thr
            )
        else:
            throttle, nose_arr, tilt_limit = rt.terminal.compute(
                state,
                pad_position=rt.pad_pos,
                h_agl=h_agl,
                available_thrust=eff_thr,
            )
        nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
        return ModeCommand(
            status=ModeStatus.RUNNING,
            throttle=throttle,
            nose=nose,
            engine_lit=True,
            tilt_limit_deg=tilt_limit,
            active_plan=rt.active_plan,
            desired_position=des_p,
            desired_velocity=des_v,
            legs=self._update_legs(rt, h_agl, float(vel[2]), now_ut),
            brakes=self._brakes_cmd,
            center_engine_only=self._engine_policy.center_engine_only,
            solver_error=solver_err,
            stage=self._stage.value,
        )

    def _step_powered_descent(
        self,
        rt: _LandingRuntime,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        h_agl: float,
        now_ut: float,
    ) -> ModeCommand:
        self._brakes_cmd = True
        solver_err = rt.planner.last_error
        caps_d = rt.tuning.capabilities
        self._dob.update(state, pos, vel, now_ut, caps_d)

        if self._engine_policy.should_switch_in_powered_descent(
            state,
            capabilities=caps_d,
            plan_max_tilt_deg=rt.tuning.plan_max_tilt_deg,
            h_gate=rt.tuning.h_gate,
            v_gate=rt.tuning.v_gate,
            vessel_length=rt.tuning.vessel_length,
            h_agl=h_agl,
            vz=float(vel[2]),
        ):
            self.activate_center_engine(state, h_agl=h_agl, replan_descent=True)

        rt.active_plan = self._replan_policy.accept_plan(
            rt.active_plan, rt.planner.latest_plan(), now_ut
        )
        if self._replan_enabled:
            self._maybe_replan(rt, state, now_ut=now_ut)

        eff_thr_d = self._engine_policy.effective_available_thrust(state)
        tilt_limit: float | None = rt.tuning.cmd_max_tilt_deg
        des_p: Vec3 | None = None
        des_v: Vec3 | None = None
        engine_lit = True
        if rt.active_plan is not None:
            _, u_hi_plan = self._config.tuning.propulsion.planning_bounds(
                self._config.tuning.throttle_margin
            )
            isp_now = float(state.specific_impulse)
            ve_now = isp_now * _G0 if isp_now > 1.0 else caps_d.exhaust_velocity
            tau_cbf = max(
                4.0 * caps_d.tau_thr,
                2.0 * caps_d.tau_att,
                2.0 * self._config.tuning.replan_period,
            )
            dry_m = float(state.dry_mass) if float(state.dry_mass) > 0.0 else caps_d.dry_mass
            min_accel_z = compute_braking_floor_accel(
                h_agl=h_agl,
                vz=float(vel[2]),
                mass=float(state.mass),
                dry_mass=dry_m,
                available_thrust=eff_thr_d,
                exhaust_velocity=ve_now,
                gravity=caps_d.gravity,
                h_gate=rt.tuning.h_gate,
                v_gate=rt.tuning.v_gate,
                u_hi_plan=u_hi_plan,
                plan_max_tilt_deg=rt.tuning.plan_max_tilt_deg,
                tau_cbf=tau_cbf,
            )
            rem_est = max(rt.active_plan.duration - max(now_ut - rt.active_plan.t0_ut, 0.0), 0.0)
            funnel_tilt_deg, dob_for_track = compute_descent_funnel(
                capabilities=caps_d,
                plan_max_tilt_deg=rt.tuning.plan_max_tilt_deg,
                cmd_max_tilt_deg=rt.tuning.cmd_max_tilt_deg,
                terminal_max_tilt_deg=float(self._config.tuning.envelope.terminal_max_tilt_deg),
                h_gate=rt.tuning.h_gate,
                v_gate=rt.tuning.v_gate,
                use_funnel=rt.use_funnel,
                h_agl=h_agl,
                vz=float(vel[2]),
                rem_est=rem_est,
                d_hat=self._dob.estimate,
            )
            throttle, nose_arr, des_p, des_v = rt.tracker.compute(
                rt.active_plan,
                state,
                available_thrust=eff_thr_d,
                max_tilt_deg=funnel_tilt_deg,
                min_accel_z=min_accel_z,
                disturbance_accel=dob_for_track,
            )
            if funnel_tilt_deg is not None:
                tilt_limit = funnel_tilt_deg
            nose: Vec3 = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = rem_est
        else:
            throttle, nose_arr, tilt_limit = rt.terminal.compute(
                state,
                pad_position=rt.pad_pos,
                h_agl=h_agl,
                available_thrust=eff_thr_d,
            )
            nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = 999.0

        status = ModeStatus.RUNNING
        reason: str | None = None
        if (
            not rt.tuning.capabilities.can_hover
            and float(vel[2]) > 5.0
            and h_agl > 2.0 * rt.tuning.h_gate
        ):
            self._stage = LandingStage.ABORT
            self._abort_reason = "upward_escape"
            status = ModeStatus.ABORT
            reason = self._abort_reason
            engine_lit = False
            throttle = 0.0
            nose = (0.0, 0.0, 1.0)
        elif h_agl <= rt.tuning.h_gate or (rem <= 0.25 and h_agl <= 1.15 * rt.tuning.h_gate):
            self.refresh_for_mass(state, h_agl=h_agl)
            self._stage = LandingStage.TERMINAL_TOUCHDOWN
            rt.contact_start_ut = None

        return ModeCommand(
            status=status,
            throttle=throttle,
            nose=nose,
            engine_lit=engine_lit,
            tilt_limit_deg=tilt_limit,
            active_plan=rt.active_plan,
            desired_position=des_p,
            desired_velocity=des_v,
            legs=self._update_legs(rt, h_agl, float(vel[2]), now_ut),
            brakes=self._brakes_cmd,
            center_engine_only=self._engine_policy.center_engine_only,
            solver_error=solver_err,
            stage=self._stage.value,
            reason=reason,
        )

    def _step_terminal_touchdown(
        self,
        rt: _LandingRuntime,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        speed: float,
        h_agl: float,
        now_ut: float,
        *,
        prev_throttle: float,
    ) -> ModeCommand:
        self._brakes_cmd = True
        over_lz = (
            math.hypot(float(pos[0]) - float(rt.pad_pos[0]), float(pos[1]) - float(rt.pad_pos[1]))
            < 25.0
        )
        h_td = (
            max(float(state.surface_altitude) - rt.standing_height, 0.0)
            if (over_lz and float(state.surface_altitude) > 0.0)
            else h_agl
        )
        v_td = self._config.tuning.envelope.touchdown_speed

        if self._engine_policy.should_switch_in_terminal(
            state,
            capabilities=rt.tuning.capabilities,
            h_td=h_td,
            vz=float(vel[2]),
            prev_throttle=prev_throttle,
        ):
            self.activate_center_engine(state, h_agl=h_td, replan_descent=False)

        throttle, nose_arr, tilt_limit = rt.terminal.compute(
            state,
            pad_position=rt.pad_pos,
            h_agl=h_td,
            available_thrust=self._engine_policy.effective_available_thrust(state),
        )
        nose: Vec3 = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
        des_p: Vec3 | None = rt.landing_target.position
        des_v: Vec3 | None = rt.landing_target.velocity
        engine_lit = True
        status = ModeStatus.RUNNING
        reason: str | None = None

        can_hover_td = self._engine_policy.can_hover_terminal(
            state, capabilities=rt.tuning.capabilities
        )
        if float(vel[2]) > max(2.5 * v_td, 2.5) and (
            not can_hover_td
            or h_td > max(1.5 * rt.tuning.h_gate, 15.0)
            or h_td <= 1.0
            or float(vel[2]) > 5.0
        ):
            self._stage = LandingStage.ABORT
            self._abort_reason = "upward_bounce"
            status = ModeStatus.ABORT
            reason = self._abort_reason
            engine_lit = False
            throttle = 0.0
            nose = (0.0, 0.0, 1.0)
            tilt_limit = self._config.tuning.envelope.terminal_max_tilt_deg
        else:
            debounce = (
                self._config.touchdown_debounce_s
                if can_hover_td
                else min(self._config.touchdown_debounce_s, 0.04)
            )
            in_contact = (
                state.landed and h_td < max(0.25 * rt.tuning.vessel_length, 2.0)
            ) or (h_td <= 0.08 and abs(float(vel[2])) < 0.15 and speed < 0.30)
            if in_contact:
                if rt.contact_start_ut is None:
                    rt.contact_start_ut = now_ut
                if now_ut - rt.contact_start_ut >= debounce:
                    engine_lit = False
                    throttle = 0.0
                    nose = (0.0, 0.0, 1.0)
                    tilt_limit = self._config.tuning.envelope.terminal_max_tilt_deg
                    rt.settle_start_ut = now_ut
                    self._stage = LandingStage.SETTLE
            else:
                rt.contact_start_ut = None

        return ModeCommand(
            status=status,
            throttle=throttle,
            nose=nose,
            engine_lit=engine_lit,
            tilt_limit_deg=tilt_limit,
            active_plan=None,
            desired_position=des_p,
            desired_velocity=des_v,
            legs=self._update_legs(rt, h_agl, float(vel[2]), now_ut),
            brakes=self._brakes_cmd,
            center_engine_only=self._engine_policy.center_engine_only,
            stage=self._stage.value,
            reason=reason,
        )

    def _step_settle(
        self, rt: _LandingRuntime, h_agl: float, vz: float, now_ut: float
    ) -> ModeCommand:
        self._brakes_cmd = True
        status = ModeStatus.RUNNING
        if (
            rt.settle_start_ut is not None
            and now_ut - rt.settle_start_ut >= self._config.settle_duration
        ):
            self._stage = LandingStage.COMPLETE
            status = ModeStatus.COMPLETE
        return ModeCommand(
            status=status,
            throttle=0.0,
            nose=(0.0, 0.0, 1.0),
            engine_lit=False,
            tilt_limit_deg=self._config.tuning.envelope.terminal_max_tilt_deg,
            active_plan=None,
            legs=self._update_legs(rt, h_agl, vz, now_ut),
            brakes=self._brakes_cmd,
            center_engine_only=self._engine_policy.center_engine_only,
            stage=self._stage.value,
        )

    def step(
        self,
        state: FlightState,
        *,
        allow_relight: bool = True,
        prev_throttle: float = 0.0,
    ) -> ModeCommand:
        """Advance the active vertical-landing stage by one control tick."""
        rt = self._require_runtime()
        now_ut = float(state.ut)
        h_agl = max(float(state.position.z) - float(rt.pad_pos[2]), 0.0)
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        speed = float(np.linalg.norm(vel))

        if self._stage == LandingStage.COAST:
            return self._step_coast(
                rt, state, pos, vel, h_agl, now_ut, allow_relight=allow_relight
            )
        if self._stage == LandingStage.POWERED_DESCENT:
            return self._step_powered_descent(rt, state, pos, vel, h_agl, now_ut)
        if self._stage == LandingStage.TERMINAL_TOUCHDOWN:
            return self._step_terminal_touchdown(
                rt, state, pos, vel, speed, h_agl, now_ut, prev_throttle=prev_throttle
            )
        if self._stage == LandingStage.SETTLE:
            return self._step_settle(rt, h_agl, float(vel[2]), now_ut)
        if self._stage in (LandingStage.COMPLETE, LandingStage.ABORT):
            return ModeCommand(
                status=(
                    ModeStatus.COMPLETE
                    if self._stage == LandingStage.COMPLETE
                    else ModeStatus.ABORT
                ),
                throttle=0.0,
                nose=(0.0, 0.0, 1.0),
                engine_lit=False,
                tilt_limit_deg=self._config.tuning.envelope.terminal_max_tilt_deg,
                active_plan=None,
                legs=self._update_legs(rt, h_agl, float(vel[2]), now_ut),
                brakes=self._brakes_cmd,
                center_engine_only=self._engine_policy.center_engine_only,
                stage=self._stage.value,
                reason=self._abort_reason,
            )
        raise RuntimeError(
            f"VerticalLandingMode.step() called while in stage {self._stage.value!r}; "
            "call enter() first"
        )
