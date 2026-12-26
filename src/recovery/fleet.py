"""Framework-level multi-booster fleet orchestrator.

Coordinates heterogeneous missions sharing a :class:`ConnectionManager` and
:class:`~recovery.guidance.planning.service.PdgSolveService`:

* :class:`PhysicsBubbleGuard` — expands and safely restores ``physics_range``
  across the entire fleet (kept active until all sibling tasks finish).
* :class:`FleetState` — thread-safe read-only snapshot bus so missions or
  callbacks can observe sibling positions (e.g. moving recovery ship, staging,
  collision avoidance).
* :class:`FleetRunner` — launches synchronized batches via :meth:`run_all` and
  supports mid-flight dynamic additions via :meth:`spawn`, with per-booster
  game-time timeouts, pause-frame skipping, controllability checks, scoped
  profiling, cooperative cancellation, and fault isolation.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from .clock import FramePacer
from .ksp import AsyncDebugDrawer
from .missions.base import MissionCommandProtocol, MissionProtocol
from .perf import PROFILER
from .types import FlightState

logger = logging.getLogger(__name__)

__all__ = [
    "BoosterResult",
    "BoosterTask",
    "BoosterTickEvent",
    "FleetRunner",
    "FleetState",
    "PhysicsBubbleGuard",
]

_DRAW_PERIOD_S = 0.5
_BARRIER_TIMEOUT_S = 30.0
_EXIT_JOIN_TIMEOUT_S = 5.0


class PhysicsBubbleGuard:
    """Thread-safe lifecycle guard for vessel ``physics_range`` bubbles."""

    def __init__(self, *, min_radius_m: float = 25_000.0) -> None:
        self._min_radius_m = float(min_radius_m)
        self._lock = threading.Lock()
        self._tracked: dict[str, tuple[Any, float]] = {}

    def __enter__(self) -> PhysicsBubbleGuard:
        return self

    def __exit__(self, *_: object) -> None:
        self.release_all()

    def register(self, booster_id: str, handle: Any, required_radius_m: float) -> float:
        """Ensure *handle* has at least ``max(min_radius_m, required_radius_m)``."""
        target = max(self._min_radius_m, float(required_radius_m))
        with self._lock:
            current = self._tracked.get(booster_id)
            if current is not None and current[1] >= target:
                return current[1]
            handle.physics_range = target
            self._tracked[booster_id] = (handle, target)
            return target

    def release(self, booster_id: str) -> None:
        """Restore ``physics_range = 0.0`` for *booster_id* (best-effort)."""
        with self._lock:
            entry = self._tracked.pop(booster_id, None)
        if entry is None:
            return
        handle, _ = entry
        try:
            handle.physics_range = 0.0
        except Exception:  # noqa: BLE001 - best-effort cleanup
            logger.warning(
                "PhysicsBubbleGuard: failed to restore physics_range for %r",
                booster_id,
                exc_info=True,
            )

    def release_all(self) -> None:
        """Restore ``physics_range = 0.0`` on every tracked handle."""
        with self._lock:
            entries = list(self._tracked.items())
            self._tracked.clear()
        for booster_id, (handle, _) in entries:
            try:
                handle.physics_range = 0.0
            except Exception:  # noqa: BLE001 - isolate cleanup failures
                logger.warning(
                    "PhysicsBubbleGuard: failed to restore physics_range for %r",
                    booster_id,
                    exc_info=True,
                )


class FleetState:
    """Thread-safe shared snapshot bus across all running boosters."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._snapshots: dict[str, FlightState] = {}

    def update(self, booster_id: str, state: FlightState) -> None:
        with self._lock:
            self._snapshots[booster_id] = state

    def remove(self, booster_id: str) -> None:
        with self._lock:
            self._snapshots.pop(booster_id, None)

    def get(self, booster_id: str) -> FlightState | None:
        with self._lock:
            return self._snapshots.get(booster_id)

    def snapshot_all(self) -> dict[str, FlightState]:
        with self._lock:
            return dict(self._snapshots)


@dataclass(frozen=True, slots=True)
class BoosterTickEvent:
    """Read-only telemetry and command snapshot emitted after each control tick."""

    booster_id: str
    label: str
    t_game: float
    state: FlightState
    command: MissionCommandProtocol
    fleet_state: FleetState


@dataclass(frozen=True, slots=True)
class BoosterResult:
    """Terminal outcome recorded when a booster control loop exits."""

    booster_id: str
    label: str
    final_phase: str
    done: bool
    duration_s: float
    final_state: FlightState | None
    error: BaseException | None = None

    @property
    def ok(self) -> bool:
        """``True`` when the mission finished with ``done=True`` and zero errors."""
        return self.error is None and self.done


@dataclass(frozen=True, slots=True)
class BoosterTask:
    """Declarative execution descriptor for one booster in a :class:`FleetRunner`."""

    booster_id: str
    handle: Any
    mission: MissionProtocol
    reference_frame: Any
    up_ref: tuple[float, float, float]
    control_hz: float = 50.0
    max_flight_s: float | None = None
    label: str | None = None
    drawer: AsyncDebugDrawer | None = None
    on_tick: Callable[[BoosterTickEvent], None] | None = None
    on_complete: Callable[[BoosterResult], None] | None = None
    check_controllable: bool = True
    physics_range_m: float | None = None
    snapshot_timeout_s: float = 10.0

    @property
    def display_label(self) -> str:
        return self.label if self.label is not None else self.booster_id


class FleetRunner:
    """Runs heterogeneous booster tasks concurrently with fault isolation."""

    def __init__(
        self,
        *,
        fleet_state: FleetState | None = None,
        physics_guard: PhysicsBubbleGuard | None = None,
    ) -> None:
        self._fleet_state = fleet_state if fleet_state is not None else FleetState()
        self._physics_guard = physics_guard if physics_guard is not None else PhysicsBubbleGuard()
        self._lock = threading.Lock()
        self._pending: dict[str, BoosterTask] = {}
        self._threads: dict[str, threading.Thread] = {}
        self._cancels: dict[str, threading.Event] = {}
        self._results: dict[str, BoosterResult] = {}

    def __enter__(self) -> FleetRunner:
        return self

    def __exit__(self, *_: object) -> None:
        self.cancel_all()
        self.wait(timeout=_EXIT_JOIN_TIMEOUT_S)
        self._physics_guard.release_all()

    @property
    def fleet_state(self) -> FleetState:
        return self._fleet_state

    @property
    def physics_guard(self) -> PhysicsBubbleGuard:
        return self._physics_guard

    def _check_unique_locked(self, booster_id: str) -> None:
        if (
            booster_id in self._pending
            or booster_id in self._threads
            or booster_id in self._results
        ):
            raise ValueError(f"duplicate booster task id {booster_id!r}")

    def add(self, task: BoosterTask) -> None:
        """Queue *task* for synchronized launch by :meth:`run_all`."""
        with self._lock:
            self._check_unique_locked(task.booster_id)
            self._pending[task.booster_id] = task

    def spawn(self, task: BoosterTask) -> None:
        """Start *task* immediately on a dedicated thread (safe mid-flight)."""
        cancel_event = threading.Event()
        with self._lock:
            self._check_unique_locked(task.booster_id)
            self._cancels[task.booster_id] = cancel_event
            thread = threading.Thread(
                target=self._run_task,
                args=(task, cancel_event, None),
                name=f"ctl-{task.display_label}",
            )
            self._threads[task.booster_id] = thread
        if task.physics_range_m is not None:
            self._physics_guard.register(task.booster_id, task.handle, task.physics_range_m)
        thread.start()

    def run_all(self) -> dict[str, BoosterResult]:
        """Launch all queued tasks simultaneously and wait for completion."""
        with self._lock:
            tasks = list(self._pending.values())
            self._pending.clear()
            if not tasks:
                return dict(self._results)
            barrier = threading.Barrier(len(tasks)) if len(tasks) >= 2 else None
            launch_plan: list[tuple[BoosterTask, threading.Thread]] = []
            for task in tasks:
                cancel_event = threading.Event()
                self._cancels[task.booster_id] = cancel_event
                thread = threading.Thread(
                    target=self._run_task,
                    args=(task, cancel_event, barrier),
                    name=f"ctl-{task.display_label}",
                )
                self._threads[task.booster_id] = thread
                launch_plan.append((task, thread))

        for task, _ in launch_plan:
            if task.physics_range_m is not None:
                self._physics_guard.register(
                    task.booster_id, task.handle, task.physics_range_m
                )
        for _, thread in launch_plan:
            thread.start()
        return self.wait()

    def cancel(self, booster_id: str) -> None:
        """Cooperatively request *booster_id* to cut thrust and exit."""
        with self._lock:
            ev = self._cancels.get(booster_id)
        if ev is not None:
            ev.set()

    def cancel_all(self) -> None:
        """Cooperatively request all running boosters to cut thrust and exit."""
        with self._lock:
            events = list(self._cancels.values())
        for ev in events:
            ev.set()

    def wait(self, timeout: float | None = None) -> dict[str, BoosterResult]:
        """Join all active threads, including any spawned dynamically while waiting."""
        deadline = None if timeout is None else time.monotonic() + float(timeout)
        joined: set[str] = set()
        while True:
            with self._lock:
                pending_threads = [
                    (bid, th) for bid, th in self._threads.items() if bid not in joined
                ]
            if not pending_threads:
                break
            current = threading.current_thread()
            progressed = False
            for bid, th in pending_threads:
                if th is current:
                    joined.add(bid)
                    continue
                rem = None if deadline is None else max(deadline - time.monotonic(), 0.0)
                th.join(timeout=rem)
                if not th.is_alive():
                    joined.add(bid)
                    progressed = True
                elif deadline is not None and time.monotonic() >= deadline:
                    return self.results()
            if not progressed and deadline is not None and time.monotonic() >= deadline:
                break
        return self.results()

    def results(self) -> dict[str, BoosterResult]:
        """Return a thread-safe shallow copy of completed booster results."""
        with self._lock:
            return dict(self._results)

    def _record_result(self, task: BoosterTask, result: BoosterResult) -> None:
        with self._lock:
            self._results[task.booster_id] = result
        if task.on_complete is not None:
            try:
                task.on_complete(result)
            except Exception:  # noqa: BLE001 - isolate callback errors
                logger.warning(
                    "on_complete callback failed for booster %r",
                    task.display_label,
                    exc_info=True,
                )

    def _wait_initial_snapshot(
        self, task: BoosterTask, cancel_event: threading.Event
    ) -> FlightState | None:
        deadline = time.monotonic() + float(task.snapshot_timeout_s)
        while time.monotonic() < deadline:
            if cancel_event.is_set():
                return None
            err = task.handle.telemetry_error
            if err is not None:
                raise RuntimeError(f"telemetry failed while waiting for snapshot: {err}")
            snap: FlightState | None = task.handle.snapshot()
            if snap is not None:
                return snap
            time.sleep(0.02)
        raise RuntimeError(
            f"no telemetry snapshot received within {task.snapshot_timeout_s:.1f} s"
        )

    def _safe_cut_thrust(self, task: BoosterTask) -> None:
        try:
            task.handle.controls.cut_thrust()
        except Exception:  # noqa: BLE001 - best-effort shutdown
            logger.warning(
                "cut_thrust failed for booster %r",
                task.display_label,
                exc_info=True,
            )

    def _run_task(
        self,
        task: BoosterTask,
        cancel_event: threading.Event,
        barrier: threading.Barrier | None,
    ) -> None:
        label = task.display_label
        handle = task.handle
        mission = task.mission
        drawer = task.drawer
        passed_barrier = barrier is None
        t_game = 0.0
        last_state: FlightState | None = None

        with PROFILER.scope(task.booster_id):
            try:
                s_init = self._wait_initial_snapshot(task, cancel_event)
                if s_init is None:
                    if barrier is not None and not passed_barrier:
                        barrier.abort()
                    self._safe_cut_thrust(task)
                    self._record_result(
                        task,
                        BoosterResult(
                            booster_id=task.booster_id,
                            label=label,
                            final_phase=str(mission.phase),
                            done=False,
                            duration_s=0.0,
                            final_state=None,
                        ),
                    )
                    return

                last_state = s_init
                self._fleet_state.update(task.booster_id, s_init)

                if barrier is not None:
                    barrier.wait(timeout=_BARRIER_TIMEOUT_S)
                    passed_barrier = True

                t0_ut = float(s_init.ut)
                last_step_ut: float | None = None
                last_plan_draw_wall = -1.0
                last_trail_wall = -1.0
                pacer = FramePacer(hz=task.control_hz)

                while True:
                    if cancel_event.is_set():
                        self._safe_cut_thrust(task)
                        self._record_result(
                            task,
                            BoosterResult(
                                booster_id=task.booster_id,
                                label=label,
                                final_phase=str(mission.phase),
                                done=False,
                                duration_s=t_game,
                                final_state=last_state,
                            ),
                        )
                        return

                    pacer.tick()
                    now_wall = time.monotonic()
                    tel_err = handle.telemetry_error
                    if tel_err is not None:
                        raise RuntimeError(f"telemetry error: {tel_err}")
                    s: FlightState | None = handle.snapshot()
                    if s is None:
                        continue
                    if task.check_controllable and not handle.is_controllable():
                        raise RuntimeError(
                            f"booster lost controllability (loaded={s.loaded}, packed={s.packed})"
                        )
                    now_ut = float(s.ut)
                    if last_step_ut is not None and now_ut <= last_step_ut:
                        continue
                    last_step_ut = now_ut
                    last_state = s
                    self._fleet_state.update(task.booster_id, s)
                    t_game = max(now_ut - t0_ut, 0.0)
                    if task.max_flight_s is not None and t_game > task.max_flight_s:
                        raise RuntimeError(
                            f"safety timeout exceeded ({task.max_flight_s:.0f} s game time) "
                            f"in phase {mission.phase}"
                        )

                    cmd = mission.step(s)
                    handle.controls.apply(
                        throttle=cmd.throttle,
                        target_direction=cmd.nose,
                        up=task.up_ref,
                        roll_angle=0.0,
                        reference_frame=task.reference_frame,
                        rcs=cmd.rcs,
                        legs=cmd.legs,
                        brakes=cmd.brakes,
                    )

                    if task.on_tick is not None:
                        task.on_tick(
                            BoosterTickEvent(
                                booster_id=task.booster_id,
                                label=label,
                                t_game=t_game,
                                state=s,
                                command=cmd,
                                fleet_state=self._fleet_state,
                            )
                        )

                    if drawer is not None and now_wall - last_plan_draw_wall >= _DRAW_PERIOD_S:
                        if cmd.active_plan is not None:
                            drawer.submit_plan(cmd.active_plan.positions)
                        last_plan_draw_wall = now_wall
                    if drawer is not None and now_wall - last_trail_wall >= _DRAW_PERIOD_S:
                        drawer.submit_trail(
                            (float(s.position.x), float(s.position.y), float(s.position.z))
                        )
                        last_trail_wall = now_wall

                    if cmd.done:
                        self._record_result(
                            task,
                            BoosterResult(
                                booster_id=task.booster_id,
                                label=label,
                                final_phase=str(mission.phase),
                                done=True,
                                duration_s=t_game,
                                final_state=s,
                            ),
                        )
                        return
            except Exception as exc:  # noqa: BLE001 - isolate per-booster failures
                if barrier is not None and not passed_barrier:
                    barrier.abort()
                self._safe_cut_thrust(task)
                self._record_result(
                    task,
                    BoosterResult(
                        booster_id=task.booster_id,
                        label=label,
                        final_phase=str(mission.phase),
                        done=False,
                        duration_s=t_game,
                        final_state=last_state,
                        error=exc,
                    ),
                )
