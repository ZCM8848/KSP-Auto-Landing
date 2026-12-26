"""Thin state-machine orchestrator for VTVL Grasshopper hops (zero kRPC imports).

Handles only mission-specific phases (``PAD_CLEAR``, ``ASCENT_DIVERT`` with
MECO logic, and ``APEX_HOVER``) and delegates the entire coast -> powered
descent -> terminal touchdown -> settle sequence to the reusable
:class:`~recovery.guidance.modes.VerticalLandingMode`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, replace

import numpy as np

from ..guidance.constraints import CommandGuard, GuardedCommand, Vec3
from ..guidance.control.propulsion import EngineClusterPolicy
from ..guidance.control.tracking import HoverController, PlanTrackingController
from ..guidance.control.tuning import LandingTuning
from ..guidance.dynamics.ballistics import BallisticModel
from ..guidance.modes.base import ModeCommand
from ..guidance.modes.landing import LandingStage, VerticalLandingMode
from ..guidance.plan import Plan, TerminalTarget
from ..guidance.planning.pdg import PdgConfig, PdgSolver
from ..guidance.planning.replan import ReplanPolicy
from ..guidance.planning.service import PdgPlanner, PdgPlannerProtocol, PdgSolveService
from ..specs import BodySpec, DragSpec
from ..types import FlightState
from .hop_sizing import (
    DerivedMissionParams,
    GrasshopperConfig,
    HopMode,
    HopPhase,
    derive_mission_params,
    evaluate_ascent_meco,
)

__all__ = [
    "GrasshopperMission",
    "MissionCommand",
]

_STAGE_TO_PHASE: dict[LandingStage, HopPhase] = {
    LandingStage.COAST: HopPhase.COAST,
    LandingStage.POWERED_DESCENT: HopPhase.POWERED_DESCENT,
    LandingStage.TERMINAL_TOUCHDOWN: HopPhase.TERMINAL_TOUCHDOWN,
    LandingStage.SETTLE: HopPhase.SETTLE,
    LandingStage.COMPLETE: HopPhase.COMPLETE,
    LandingStage.ABORT: HopPhase.ABORT,
}


@dataclass(frozen=True, slots=True)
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


@dataclass(slots=True)
class _TickOutput:
    throttle: float = 0.0
    nose: Vec3 = (0.0, 0.0, 1.0)
    engine_lit: bool = False
    tilt_override: float | None = None
    active_plan: Plan | None = None
    des_p: Vec3 | None = None
    des_v: Vec3 | None = None
    solver_err: str | None = None


def _plan_priority(plan: Plan | None, now_ut: float) -> float:
    """Scheduling urgency (s): ``0.0`` when no active plan, else remaining ``t_go``."""
    if plan is None:
        return 0.0
    return max(plan.duration - max(now_ut - plan.t0_ut, 0.0), 0.0)


@dataclass(slots=True)
class _MissionRuntime:
    """Post-``start()`` runtime context (eliminates optional-field asserts)."""

    derived: DerivedMissionParams
    ascent: PdgPlannerProtocol
    landing: VerticalLandingMode
    hover: HoverController
    tracker: PlanTrackingController
    launch_pos: np.ndarray
    apex_target: TerminalTarget
    ascent_target: TerminalTarget
    active_ascent_plan: Plan | None = None
    prev_ut: float | None = None
    hover_start_ut: float | None = None


class GrasshopperMission:
    """Thin state machine composing ascent guidance with :class:`VerticalLandingMode`."""

    def __init__(
        self,
        body: BodySpec,
        drag: DragSpec | None,
        *,
        config: GrasshopperConfig | None = None,
        ascent_planner: PdgPlannerProtocol | None = None,
        descent_planner: PdgPlannerProtocol | None = None,
        solve_service: PdgSolveService | None = None,
        booster_id: str = "default",
    ) -> None:
        self._body = body
        self._drag = drag
        self._has_drag = drag is not None
        self._ballistics = BallisticModel.from_specs(body, drag)
        self._config = config if config is not None else GrasshopperConfig()
        self._injected_ascent = ascent_planner
        self._injected_descent = descent_planner
        self._solve_service = solve_service
        self._booster_id = booster_id

        self._guard = CommandGuard(
            propulsion=self._config.propulsion,
            envelope=self._config.envelope,
        )
        self._engine_policy = EngineClusterPolicy(self._config.cluster_policy_config())
        self._replan_policy = ReplanPolicy(self._config.replan_period)

        self._runtime: _MissionRuntime | None = None
        self._phase = HopPhase.PRELAUNCH
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd: bool | None = True
        self._brakes_cmd = False

    def __enter__(self) -> GrasshopperMission:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    @property
    def config(self) -> GrasshopperConfig:
        return self._config

    @property
    def derived(self) -> DerivedMissionParams | None:
        if self._runtime is None:
            return None
        live_tuning = self._runtime.landing.tuning
        if live_tuning is None or live_tuning is self._runtime.derived.tuning:
            return self._runtime.derived
        return replace(self._runtime.derived, tuning=live_tuning)

    @property
    def tuning(self) -> LandingTuning | None:
        return None if self._runtime is None else self._runtime.landing.tuning

    @property
    def landing(self) -> VerticalLandingMode | None:
        return None if self._runtime is None else self._runtime.landing

    @property
    def phase(self) -> HopPhase:
        return self._phase

    @property
    def pad_position(self) -> np.ndarray:
        if self._runtime is None:
            return np.zeros(3, dtype=float)
        return self._runtime.landing.pad_position

    @property
    def apex_target(self) -> TerminalTarget:
        return (
            TerminalTarget((0.0, 0.0, 0.0))
            if self._runtime is None
            else self._runtime.apex_target
        )

    @property
    def gate_target(self) -> TerminalTarget:
        return (
            TerminalTarget((0.0, 0.0, 0.0))
            if self._runtime is None
            else self._runtime.landing.gate_target
        )

    @property
    def landing_target(self) -> TerminalTarget:
        return (
            TerminalTarget((0.0, 0.0, 0.0))
            if self._runtime is None
            else self._runtime.landing.landing_target
        )

    @property
    def restarts_used(self) -> int:
        return self._restarts_used

    def latest_ascent_plan(self) -> Plan | None:
        """Return the latest ascent trajectory plan, if available."""
        return None if self._runtime is None else self._runtime.ascent.latest_plan()

    def latest_descent_plan(self) -> Plan | None:
        """Return the latest descent trajectory plan, if available."""
        return None if self._runtime is None else self._runtime.landing.latest_plan()

    def warmup(self) -> None:
        """Warm up both ascent and descent planners if supported."""
        rt = self._require_runtime()
        warmup_fn = getattr(rt.ascent, "warmup", None)
        if callable(warmup_fn):
            warmup_fn()
        rt.landing.warmup()

    def refresh_ascent(self, state: FlightState) -> None:
        """Queue a fresh ascent solve from *state* and sync the replan clock."""
        rt = self._require_runtime()
        now_ut = float(state.ut)
        rt.ascent.refresh(
            state,
            target=rt.ascent_target,
            available_thrust=self._engine_policy.effective_available_thrust(state),
            priority=_plan_priority(rt.active_ascent_plan, now_ut),
        )
        self._replan_policy.mark_replanned(now_ut)
        rt.prev_ut = now_ut

    def wait_planners_idle(self, timeout: float = 5.0) -> None:
        """Wait until both background planners finish any pending/active solve."""
        rt = self._runtime
        if rt is None:
            return
        deadline = time.monotonic() + float(timeout)
        rt.ascent.wait_idle(timeout=max(deadline - time.monotonic(), 0.0))
        rt.landing.wait_idle(timeout=max(deadline - time.monotonic(), 0.0))

    def _require_runtime(self) -> _MissionRuntime:
        if self._runtime is None:
            raise RuntimeError("GrasshopperMission.start() must be called before stepping")
        return self._runtime

    def _build_ascent_planner(self, derived: DerivedMissionParams) -> PdgPlannerProtocol:
        if self._injected_ascent is not None:
            return self._injected_ascent
        tuning = derived.tuning
        caps = tuning.capabilities
        env_plan = replace(
            self._config.envelope,
            plan_tilt_margin_deg=max(
                self._config.envelope.max_tilt_deg - tuning.plan_max_tilt_deg, 0.0
            ),
            max_angular_rate_deg_s=0.85 * caps.cmd_max_angular_rate_deg_s,
        )
        asc_upright = (
            3
            if (
                caps.can_hover
                or self._config.mode == HopMode.CONTINUOUS
                or derived.meco_h_agl >= 1500.0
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
        solver = PdgSolver(self._body, self._drag, config=asc_cfg)
        if self._solve_service is not None:
            slot_id = f"{self._booster_id}:ascent"
            self._solve_service.register(slot_id, solver, replace=True)
            return self._solve_service.planner(slot_id)
        return PdgPlanner(solver, name="pdg-ascent")

    def start(self, initial_state: FlightState, *, plan_ascent: bool = True) -> None:
        """Capture launchpad reference, derive physics params, start planners."""
        self.close()

        launch_pos = np.array(
            [
                float(initial_state.position.x),
                float(initial_state.position.y),
                float(initial_state.position.z),
            ],
            dtype=float,
        )
        standing_height = (
            float(initial_state.surface_altitude)
            if float(initial_state.surface_altitude) > 0.5
            else float(initial_state.position.z)
        )
        is_p2p = math.hypot(float(launch_pos[0]), float(launch_pos[1])) > 1.0
        landing_z = standing_height if is_p2p else float(initial_state.position.z)
        pad_pos = np.array([0.0, 0.0, landing_z], dtype=float)
        dx, dy = self._config.divert_xy
        apex_target = TerminalTarget(
            position=(float(dx), float(dy), landing_z + float(self._config.hop_altitude)),
            velocity=(0.0, 0.0, 0.0),
        )

        self._engine_policy.reset(initial_state)
        derived = derive_mission_params(
            self._body,
            self._drag,
            initial_state,
            self._config,
            pad_z=landing_z,
            launch_pos=launch_pos,
        )
        ascent_target = (
            derived.meco_target
            if (self._config.mode == HopMode.COAST_RELIGHT and derived.meco_target is not None)
            else apex_target
        )
        ascent = self._build_ascent_planner(derived)
        landing = VerticalLandingMode(
            self._body,
            self._drag,
            config=self._config.landing_config(),
            ballistics=self._ballistics,
            engine_policy=self._engine_policy,
            descent_planner=self._injected_descent,
            solve_service=self._solve_service,
            booster_id=self._booster_id,
        )
        use_funnel = derived.tuning.capabilities.can_hover or derived.meco_h_agl >= 1500.0
        landing.initialize(
            initial_state,
            pad_position=pad_pos,
            standing_height=standing_height,
            use_terminal_funnel=use_funnel,
            initial_tuning=derived.tuning,
            reset_engine_policy=False,
        )
        hover = HoverController.from_tuning(
            self._config.propulsion, self._config.envelope, derived.tuning
        )
        tracker = PlanTrackingController.from_tuning(self._config.propulsion, derived.tuning)

        self._guard.reset(initial_nose=(0.0, 0.0, 1.0), initial_throttle=0.0, engine_lit=False)
        ascent.reset()
        ascent.start()
        if plan_ascent:
            ascent.refresh(initial_state, target=ascent_target, priority=0.0)

        self._runtime = _MissionRuntime(
            derived=derived,
            ascent=ascent,
            landing=landing,
            hover=hover,
            tracker=tracker,
            launch_pos=launch_pos,
            apex_target=apex_target,
            ascent_target=ascent_target,
            prev_ut=float(initial_state.ut),
        )
        self._replan_policy.reset_full(float(initial_state.ut))
        self._phase = HopPhase.PAD_CLEAR
        self._restarts_used = 0
        self._was_lit = False
        self._legs_cmd = True
        self._brakes_cmd = False

    def close(self) -> None:
        """Stop background planner threads."""
        if self._runtime is not None:
            self._runtime.ascent.stop()
            self._runtime.landing.close()

    def _sync_ascent_controllers(self, rt: _MissionRuntime, tuning: LandingTuning) -> None:
        rt.hover.apply_tuning(tuning)
        rt.tracker.apply_tuning(tuning)

    def _maybe_replan_ascent(
        self,
        rt: _MissionRuntime,
        state: FlightState,
        *,
        now_ut: float,
    ) -> None:
        tuning = rt.landing.tuning or rt.derived.tuning
        if not self._replan_policy.should_replan(
            rt.active_ascent_plan,
            state,
            rt.ascent_target,
            now_ut,
            replan_min_tgo=tuning.replan_min_tgo,
            min_freeze_radius=max(4.0 * tuning.h_gate, 3.0 * tuning.vessel_length),
        ):
            return
        rt.ascent.refresh(
            state,
            target=rt.ascent_target,
            available_thrust=self._engine_policy.effective_available_thrust(state),
            priority=_plan_priority(rt.active_ascent_plan, now_ut),
        )
        self._replan_policy.mark_replanned(now_ut)

    def _record_lit_transition(self, engine_lit: bool) -> None:
        if engine_lit and not self._was_lit:
            if self._phase in (HopPhase.POWERED_DESCENT, HopPhase.COAST):
                self._restarts_used += 1
        self._was_lit = engine_lit

    def _step_pad_clear(
        self, rt: _MissionRuntime, state: FlightState, now_ut: float, out: _TickOutput
    ) -> None:
        out.engine_lit = True
        out.throttle = rt.derived.pad_clear_throttle
        out.nose = (0.0, 0.0, 1.0)
        out.tilt_override = self._config.envelope.terminal_max_tilt_deg
        cand = rt.ascent.latest_plan()
        if cand is not None:
            rt.active_ascent_plan = cand
        out.active_plan = rt.active_ascent_plan
        h_pad_clear = max(float(state.position.z) - float(rt.launch_pos[2]), 0.0)
        if h_pad_clear >= rt.derived.pad_clear_height:
            rt.ascent.refresh(
                state,
                target=rt.ascent_target,
                priority=_plan_priority(rt.active_ascent_plan, now_ut),
            )
            self._replan_policy.mark_replanned(now_ut)
            self._phase = HopPhase.ASCENT_DIVERT

    def _step_ascent_divert(
        self,
        rt: _MissionRuntime,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        speed: float,
        h_agl: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        tuning = rt.landing.tuning or rt.derived.tuning
        if h_agl >= rt.derived.pad_clear_height + tuning.vessel_length * 0.5:
            self._legs_cmd = False
        self._brakes_cmd = False

        out.engine_lit = True
        out.solver_err = rt.ascent.last_error
        rt.active_ascent_plan = self._replan_policy.accept_plan(
            rt.active_ascent_plan, rt.ascent.latest_plan(), now_ut
        )
        out.active_plan = rt.active_ascent_plan
        self._maybe_replan_ascent(rt, state, now_ut=now_ut)

        eff_thr = self._engine_policy.effective_available_thrust(state)
        if rt.active_ascent_plan is not None:
            out.throttle, nose_arr, out.des_p, out.des_v = rt.tracker.compute(
                rt.active_ascent_plan, state, available_thrust=eff_thr
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = rt.active_ascent_plan.duration - max(now_ut - rt.active_ascent_plan.t0_ut, 0.0)
        else:
            fb_target = (
                rt.apex_target.position
                if self._config.mode == HopMode.COAST_RELIGHT
                else rt.ascent_target.position
            )
            out.throttle, nose_arr = rt.hover.compute(
                state, np.asarray(fb_target, dtype=float)
            )
            out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
            rem = 999.0

        if self._config.mode == HopMode.COAST_RELIGHT:
            live_derived = replace(rt.derived, tuning=tuning)
            meco = evaluate_ascent_meco(
                config=self._config,
                derived=live_derived,
                ballistics=self._ballistics,
                has_drag=self._has_drag,
                ascent_target=rt.ascent_target,
                ascent_has_error=rt.ascent.last_error is not None,
                state=state,
                pos=pos,
                vel=vel,
                h_agl=h_agl,
                pad_z=float(rt.landing.pad_position[2]),
                rem=rem,
                cmd_throttle=out.throttle,
                cmd_nose=out.nose,
            )
            if meco.meco_due:
                rt.landing.enter(
                    LandingStage.COAST,
                    state,
                    refresh_mass=True,
                    h_agl=h_agl,
                    clear_plan=True,
                    reset_planner=True,
                )
                if rt.landing.tuning is not None:
                    self._sync_ascent_controllers(rt, rt.landing.tuning)
                out.engine_lit = False
                out.throttle = 0.0
                out.nose = meco.meco_nose
                out.active_plan = None
                self._phase = HopPhase.COAST
            else:
                if meco.override_nose is not None:
                    out.nose = meco.override_nose
                if meco.tilt_override is not None:
                    out.tilt_override = meco.tilt_override
            return

        apex_err = float(
            np.linalg.norm(pos - np.asarray(rt.apex_target.position, dtype=float))
        )
        if (
            (apex_err <= max(0.35 * tuning.vessel_length, 3.0) and speed <= 2.5)
            or rem <= 0.15
            or (
                h_agl >= self._config.hop_altitude + tuning.vessel_length
                and vel[2] <= 0.0
            )
        ):
            new_tuning = rt.landing.refresh_for_mass(state)
            self._sync_ascent_controllers(rt, new_tuning)
            rt.hover_start_ut = now_ut
            out.active_plan = rt.landing.preplan_descent(
                state, reset_planner=True, force=True
            )
            self._phase = HopPhase.APEX_HOVER

    def _step_apex_hover(
        self,
        rt: _MissionRuntime,
        state: FlightState,
        pos: np.ndarray,
        speed: float,
        now_ut: float,
        out: _TickOutput,
    ) -> None:
        self._brakes_cmd = True
        out.engine_lit = True
        out.solver_err = None if rt.landing.planner is None else rt.landing.planner.last_error
        out.active_plan = rt.landing.preplan_descent(state)
        out.throttle, nose_arr = rt.hover.compute(
            state, np.asarray(rt.apex_target.position, dtype=float)
        )
        out.nose = (float(nose_arr[0]), float(nose_arr[1]), float(nose_arr[2]))
        out.des_p = rt.apex_target.position
        out.des_v = (0.0, 0.0, 0.0)
        tuning = rt.landing.tuning or rt.derived.tuning
        apex_err = float(
            np.linalg.norm(pos - np.asarray(rt.apex_target.position, dtype=float))
        )
        if apex_err <= max(0.65 * tuning.vessel_length, 6.0) and speed <= 2.5:
            if rt.hover_start_ut is None:
                rt.hover_start_ut = now_ut
        else:
            rt.hover_start_ut = None
        hover_elapsed = 0.0 if rt.hover_start_ut is None else now_ut - rt.hover_start_ut
        plan_age = (
            float("inf") if out.active_plan is None else now_ut - out.active_plan.t0_ut
        )
        plan_fresh = (
            out.active_plan is not None
            and plan_age <= 2.5
            and (out.active_plan.duration - max(plan_age, 0.0)) > tuning.replan_min_tgo
        )
        if hover_elapsed >= self._config.hover_duration and plan_fresh:
            rt.landing.enter(
                LandingStage.POWERED_DESCENT,
                state,
                refresh_mass=True,
                trigger_replan=True,
            )
            if rt.landing.tuning is not None:
                self._sync_ascent_controllers(rt, rt.landing.tuning)
            self._phase = HopPhase.POWERED_DESCENT

    def _apply_landing_command(self, rt: _MissionRuntime, mcmd: ModeCommand) -> _TickOutput:
        self._phase = _STAGE_TO_PHASE.get(rt.landing.stage, self._phase)
        if mcmd.legs is not None:
            self._legs_cmd = mcmd.legs
        if mcmd.brakes is not None:
            self._brakes_cmd = mcmd.brakes
        return _TickOutput(
            throttle=mcmd.throttle,
            nose=mcmd.nose,
            engine_lit=mcmd.engine_lit,
            tilt_override=mcmd.tilt_limit_deg,
            active_plan=mcmd.active_plan,
            des_p=mcmd.desired_position,
            des_v=mcmd.desired_velocity,
            solver_err=mcmd.solver_error,
        )

    def step(self, state: FlightState, *, dt: float | None = None) -> MissionCommand:
        """Advance the mission state machine by one control tick."""
        if self._runtime is None:
            self.start(state)
        rt = self._require_runtime()
        now_ut = float(state.ut)
        step_dt = (
            (0.02 if rt.prev_ut is None else max(now_ut - rt.prev_ut, 1e-4))
            if dt is None
            else max(float(dt), 1e-4)
        )
        rt.prev_ut = now_ut

        tuning = rt.landing.tuning or rt.derived.tuning
        pad_z = float(rt.landing.pad_position[2])
        h_agl = max(float(state.position.z) - pad_z, 0.0)
        pos = np.asarray(state.position, dtype=float)
        vel = np.asarray(state.velocity, dtype=float)
        speed = float(np.linalg.norm(vel))
        out = _TickOutput(tilt_override=tuning.cmd_max_tilt_deg)

        if self._phase == HopPhase.PAD_CLEAR:
            self._step_pad_clear(rt, state, now_ut, out)
        elif self._phase == HopPhase.ASCENT_DIVERT:
            self._step_ascent_divert(rt, state, pos, vel, speed, h_agl, now_ut, out)
        elif self._phase == HopPhase.APEX_HOVER:
            self._step_apex_hover(rt, state, pos, speed, now_ut, out)
        elif self._phase in (
            HopPhase.COAST,
            HopPhase.POWERED_DESCENT,
            HopPhase.TERMINAL_TOUCHDOWN,
            HopPhase.SETTLE,
        ):
            target_stage = LandingStage(self._phase.value)
            if rt.landing.stage != target_stage:
                rt.landing.enter(target_stage, state)
            mcmd = rt.landing.step(
                state,
                allow_relight=self._restarts_used < self._config.propulsion.max_restarts,
                prev_throttle=self._guard.prev_throttle,
            )
            out = self._apply_landing_command(rt, mcmd)
            tuning = rt.landing.tuning or tuning
        elif self._phase in (HopPhase.COMPLETE, HopPhase.ABORT):
            self._brakes_cmd = True
            out.tilt_override = self._config.envelope.terminal_max_tilt_deg
            out.active_plan = None

        self._record_lit_transition(out.engine_lit)
        rate_lim = (
            tuning.capabilities.cmd_max_angular_rate_deg_s
            if out.engine_lit
            else tuning.capabilities.coast_max_angular_rate_deg_s
        )
        guarded = self._guard.apply(
            out.throttle,
            out.nose,
            step_dt,
            engine_lit=out.engine_lit,
            max_tilt_deg=out.tilt_override,
            max_angular_rate_deg_s=rate_lim,
        )
        return MissionCommand(
            phase=self._phase,
            throttle=guarded.throttle,
            nose=guarded.nose,
            legs=self._legs_cmd,
            rcs=self._phase not in (HopPhase.COMPLETE, HopPhase.ABORT),
            engine_lit=out.engine_lit,
            active_plan=out.active_plan,
            guarded=guarded,
            done=self._phase in (HopPhase.COMPLETE, HopPhase.ABORT),
            desired_position=out.des_p,
            desired_velocity=out.des_v,
            restarts_used=self._restarts_used,
            solver_error=out.solver_err,
            brakes=self._brakes_cmd,
            center_engine_only=self._engine_policy.center_engine_only,
        )
