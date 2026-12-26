"""Asynchronous OpenSCvx PDG solve service (multi-booster and single-booster).

Provides a single threading/scheduling implementation backed by one
``threading.Condition``:

* :class:`PdgSolveService` — multi-booster asynchronous worker pool with fair
  FIFO scheduling, per-booster latest-wins request coalescing, generation-
  guarded ``reset()``, and warm-start -> cold-start retry.
* :class:`PdgPlanner` — thin single-booster facade over :class:`PdgSolveService`
  satisfying :class:`PdgPlannerProtocol`.

Neither class imports ``openscvx`` or ``jax``; callers inject any object
matching :class:`PdgSolverProtocol` (typically :class:`~recovery.guidance.pdg.PdgSolver`).
"""

from __future__ import annotations

import logging
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol

import numpy as np

from ...types import FlightState
from ..plan import Plan, TerminalTarget

if TYPE_CHECKING:
    from .pdg import PdgSolution

logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class PdgSolveStats:
    """Diagnostics snapshot for one registered booster's PDG worker slot."""

    solve_count: int
    fail_count: int
    busy: bool
    last_error: str | None
    plan_age: float | None
    last_solve_ms: float | None
    converged: bool


class PdgSolverProtocol(Protocol):
    """Minimal solver interface executed by :class:`PdgSolveService`."""

    def solve(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        previous: Plan | None = None,
        max_iters: int | None = None,
    ) -> PdgSolution: ...


class PdgPlannerProtocol(Protocol):
    """Solver-agnostic asynchronous single-booster planner interface."""

    def start(self) -> None: ...

    def stop(self) -> None: ...

    def reset(self) -> None: ...

    def refresh(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        use_warm_start: bool = True,
    ) -> None: ...

    def wait_idle(self, timeout: float = 5.0) -> bool: ...

    def latest_plan(self) -> Plan | None: ...

    def latest_solution(self) -> PdgSolution | None: ...

    @property
    def last_error(self) -> str | None: ...

    @property
    def is_busy(self) -> bool: ...

    @property
    def solve_count(self) -> int: ...


@dataclass(slots=True)
class _RefreshRequest:
    state: FlightState
    target: TerminalTarget
    available_thrust: float | None
    isp: float | None
    dry_mass: float | None
    tf_hint: float | None
    accel_bias: np.ndarray | None
    use_warm_start: bool
    generation: int


@dataclass(slots=True)
class _BoosterSlot:
    booster_id: str
    solver: PdgSolverProtocol
    pending: _RefreshRequest | None = None
    in_queue: bool = False
    solving: bool = False
    generation: int = 0
    latest: PdgSolution | None = None
    last_plan_wall: float = 0.0
    last_error: str | None = None
    solve_count: int = 0
    fail_count: int = 0


class PdgSolveService:
    """Multi-booster asynchronous OpenSCvx PDG solve service.

    Each booster gets its own solver instance and an isolated slot.  Refresh
    requests are latest-wins per booster, and ``reset(booster_id)`` increments
    the slot generation so any in-flight solve for an older generation is
    discarded instead of overwriting post-reset state.
    """

    def __init__(self, *, workers: int = 1, name: str = "pdg-worker") -> None:
        if workers < 1:
            raise ValueError(f"workers must be >= 1, got {workers}")
        self._worker_count = int(workers)
        self._name = name
        self._cond = threading.Condition(threading.Lock())
        self._slots: dict[str, _BoosterSlot] = {}
        self._ready: deque[str] = deque()
        self._stopping = False
        self._threads: list[threading.Thread] = []

    def __enter__(self) -> PdgSolveService:
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()

    def register(self, booster_id: str, solver: PdgSolverProtocol) -> None:
        """Register *solver* under *booster_id*."""
        with self._cond:
            if booster_id in self._slots:
                raise ValueError(f"booster {booster_id!r} is already registered")
            self._slots[booster_id] = _BoosterSlot(booster_id=booster_id, solver=solver)

    def unregister(self, booster_id: str) -> None:
        """Remove *booster_id* from the service."""
        with self._cond:
            slot = self._slots.pop(booster_id, None)
            if slot is None:
                raise KeyError(f"unknown booster id {booster_id!r}")
            slot.pending = None
            slot.in_queue = False
            slot.generation += 1
            self._cond.notify_all()

    def start(self) -> None:
        """Start the background worker thread(s) (idempotent)."""
        with self._cond:
            alive = [t for t in self._threads if t.is_alive()]
            if alive:
                self._threads = alive
                return
            self._stopping = False
            self._threads = []
            for idx in range(self._worker_count):
                t_name = self._name if self._worker_count == 1 else f"{self._name}-{idx}"
                thread = threading.Thread(target=self._run, name=t_name, daemon=True)
                self._threads.append(thread)
                thread.start()

    def stop(self) -> None:
        """Stop all worker threads cleanly."""
        with self._cond:
            self._stopping = True
            threads = list(self._threads)
            self._threads.clear()
            self._cond.notify_all()
        for thread in threads:
            thread.join(timeout=2.0)

    def warmup(self, booster_id: str | None = None) -> None:
        """Warm up registered solver(s) outside the service lock."""
        with self._cond:
            if booster_id is not None:
                solvers = [self._require_slot(booster_id).solver]
            else:
                solvers = [slot.solver for slot in self._slots.values()]
        for solver in solvers:
            warmup_fn = getattr(solver, "warmup", None)
            if callable(warmup_fn):
                warmup_fn()

    def reset(self, booster_id: str | None = None) -> None:
        """Discard pending requests, cached solutions, and errors.

        Increments the slot generation so any in-flight solve cannot publish
        stale results after ``reset()``.
        """
        with self._cond:
            if booster_id is None:
                targets = list(self._slots.values())
            else:
                targets = [self._require_slot(booster_id)]
            for slot in targets:
                slot.generation += 1
                slot.pending = None
                slot.latest = None
                slot.last_plan_wall = 0.0
                slot.last_error = None
            self._cond.notify_all()

    def refresh(
        self,
        booster_id: str,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        use_warm_start: bool = True,
    ) -> None:
        """Queue a latest-wins replanning request for *booster_id* (non-blocking)."""
        bias_copy = None if accel_bias is None else np.asarray(accel_bias, dtype=np.float64).copy()
        with self._cond:
            slot = self._require_slot(booster_id)
            slot.pending = _RefreshRequest(
                state=state,
                target=target,
                available_thrust=available_thrust,
                isp=isp,
                dry_mass=dry_mass,
                tf_hint=tf_hint,
                accel_bias=bias_copy,
                use_warm_start=use_warm_start,
                generation=slot.generation,
            )
            if not slot.in_queue and not slot.solving:
                slot.in_queue = True
                self._ready.append(booster_id)
            self._cond.notify()

    def is_busy(self, booster_id: str | None = None) -> bool:
        """Whether *booster_id* (or any registered booster) has queued or active work."""
        with self._cond:
            if booster_id is not None:
                slot = self._require_slot(booster_id)
                return slot.pending is not None or slot.solving
            return any(s.pending is not None or s.solving for s in self._slots.values())

    def wait_idle(self, booster_id: str | None = None, *, timeout: float = 5.0) -> bool:
        """Block on a condition variable until the target slot(s) are idle."""
        deadline = time.monotonic() + float(timeout)
        with self._cond:
            while True:
                if booster_id is not None:
                    slot = self._require_slot(booster_id)
                    busy = slot.pending is not None or slot.solving
                else:
                    busy = any(s.pending is not None or s.solving for s in self._slots.values())
                if not busy:
                    return True
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return False
                self._cond.wait(timeout=rem)

    def latest_solution(self, booster_id: str) -> PdgSolution | None:
        with self._cond:
            return self._require_slot(booster_id).latest

    def latest_plan(self, booster_id: str) -> Plan | None:
        with self._cond:
            sol = self._require_slot(booster_id).latest
            return None if sol is None else sol.plan

    def last_error(self, booster_id: str) -> str | None:
        with self._cond:
            return self._require_slot(booster_id).last_error

    def stats(self, booster_id: str) -> PdgSolveStats:
        """Return a diagnostics snapshot for *booster_id*."""
        now = time.monotonic()
        with self._cond:
            slot = self._require_slot(booster_id)
            latest = slot.latest
            age = (
                None
                if latest is None or slot.last_plan_wall <= 0.0
                else max(0.0, now - slot.last_plan_wall)
            )
            return PdgSolveStats(
                solve_count=slot.solve_count,
                fail_count=slot.fail_count,
                busy=slot.pending is not None or slot.solving,
                last_error=slot.last_error,
                plan_age=age,
                last_solve_ms=None if latest is None else latest.solve_time_ms,
                converged=False if latest is None else latest.converged,
            )

    def _require_slot(self, booster_id: str) -> _BoosterSlot:
        slot = self._slots.get(booster_id)
        if slot is None:
            raise KeyError(f"unknown booster id {booster_id!r}")
        return slot

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._stopping and not self._ready:
                    self._cond.wait()
                if self._stopping:
                    return
                booster_id = self._ready.popleft()
                slot = self._slots.get(booster_id)
                if slot is None:
                    continue
                slot.in_queue = False
                req = slot.pending
                slot.pending = None
                if req is None:
                    self._cond.notify_all()
                    continue
                slot.solving = True
                solver = slot.solver
                prev = None if slot.latest is None else slot.latest.plan
                req_gen = req.generation

            use_prev = prev if req.use_warm_start else None
            sol: PdgSolution | None = None
            err_msg: str | None = None
            for attempt in range(2):
                try:
                    sol = solver.solve(
                        req.state,
                        target=req.target,
                        available_thrust=req.available_thrust,
                        isp=req.isp,
                        dry_mass=req.dry_mass,
                        tf_hint=req.tf_hint,
                        accel_bias=req.accel_bias,
                        previous=use_prev if attempt == 0 else None,
                    )
                    err_msg = None
                    break
                except Exception as exc:  # noqa: BLE001 - keep flying on last valid plan
                    err_msg = f"{type(exc).__name__}: {exc}"
                    sol = None
                    if use_prev is None or attempt == 1:
                        logger.warning(
                            "PDG solve failed for booster %r: %s",
                            booster_id,
                            err_msg,
                        )
                        break

            now = time.monotonic()
            with self._cond:
                slot_after = self._slots.get(booster_id)
                if slot_after is not None:
                    slot_after.solving = False
                    if slot_after.generation == req_gen:
                        if sol is not None:
                            slot_after.latest = sol
                            slot_after.last_plan_wall = now
                            slot_after.last_error = None if sol.converged else "SCvx not converged"
                            slot_after.solve_count += 1
                        else:
                            slot_after.last_error = err_msg or "PDG solve failed"
                            slot_after.fail_count += 1
                    if (
                        slot_after.pending is not None
                        and not slot_after.in_queue
                        and not self._stopping
                    ):
                        slot_after.in_queue = True
                        self._ready.append(booster_id)
                self._cond.notify_all()


class PdgPlanner:
    """Single-booster convenience facade over :class:`PdgSolveService`."""

    _BOOSTER_ID = "default"

    def __init__(self, solver: PdgSolverProtocol, *, name: str = "pdg-worker") -> None:
        self._solver = solver
        self._service = PdgSolveService(workers=1, name=name)
        self._service.register(self._BOOSTER_ID, solver)

    def __enter__(self) -> PdgPlanner:
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()

    @property
    def solver(self) -> PdgSolverProtocol:
        return self._solver

    @property
    def last_error(self) -> str | None:
        return self._service.last_error(self._BOOSTER_ID)

    @property
    def solve_count(self) -> int:
        return self._service.stats(self._BOOSTER_ID).solve_count

    @property
    def fail_count(self) -> int:
        return self._service.stats(self._BOOSTER_ID).fail_count

    @property
    def is_busy(self) -> bool:
        return self._service.is_busy(self._BOOSTER_ID)

    def start(self) -> None:
        """Start the background solver thread (idempotent)."""
        self._service.start()

    def stop(self) -> None:
        """Stop the background solver thread cleanly."""
        self._service.stop()

    def warmup(self) -> None:
        """Warm up the underlying solver if it exposes a ``warmup()`` hook."""
        self._service.warmup(self._BOOSTER_ID)

    def reset(self) -> None:
        """Discard any pending request, cached solution, and error status."""
        self._service.reset(self._BOOSTER_ID)

    def refresh(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        use_warm_start: bool = True,
    ) -> None:
        """Queue a latest-wins replanning request (non-blocking)."""
        self._service.refresh(
            self._BOOSTER_ID,
            state,
            target=target,
            available_thrust=available_thrust,
            isp=isp,
            dry_mass=dry_mass,
            tf_hint=tf_hint,
            accel_bias=accel_bias,
            use_warm_start=use_warm_start,
        )

    def wait_idle(self, timeout: float = 5.0) -> bool:
        """Block until the worker has no pending or active solve."""
        return self._service.wait_idle(self._BOOSTER_ID, timeout=timeout)

    def latest_solution(self) -> PdgSolution | None:
        return self._service.latest_solution(self._BOOSTER_ID)

    def latest_plan(self) -> Plan | None:
        return self._service.latest_plan(self._BOOSTER_ID)
