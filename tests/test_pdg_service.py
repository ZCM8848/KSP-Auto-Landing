"""Unit tests for the unified OpenSCvx PDG async solve service (no JAX needed)."""

from __future__ import annotations

import threading
import time
from typing import Any

import numpy as np
import pytest

from recovery.guidance import (
    PdgPlanner,
    PdgSolution,
    PdgSolveService,
    Plan,
    TerminalTarget,
)
from recovery.types import FlightState, Quaternion, Situation, Vector3


def _state(*, ut: float, z: float = 100.0) -> FlightState:
    return FlightState(
        ut=ut,
        met=ut,
        position=Vector3(0.0, 0.0, z),
        velocity=Vector3(0.0, 0.0, -10.0),
        velocity_surface=Vector3(0.0, 0.0, -10.0),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=z,
        surface_altitude=z,
        mass=20000.0,
        dry_mass=5000.0,
        thrust=0.0,
        available_thrust=400000.0,
        max_thrust=400000.0,
        max_vacuum_thrust=420000.0,
        specific_impulse=300.0,
        max_acceleration=20.0,
        throttle=0.0,
        situation=Situation.FLYING,
        loaded=True,
        packed=False,
        landed=False,
        atmosphere_density=0.5,
        atmosphere_depth=70000.0,
        frame=None,
    )


def _solution(t0_ut: float, *, z0: float = 100.0, converged: bool = True) -> PdgSolution:
    plan = Plan(
        t0_ut=t0_ut,
        times=np.array([0.0, 5.0]),
        positions=np.array([[0.0, 0.0, z0], [0.0, 0.0, 0.0]]),
        velocities=np.array([[0.0, 0.0, -10.0], [0.0, 0.0, -1.0]]),
        masses=np.array([20000.0, 19500.0]),
        thrusts=np.array([[0.0, 0.0, 200000.0], [0.0, 0.0, 200000.0]]),
        converged=converged,
    )
    return PdgSolution(
        plan=plan,
        tf=5.0,
        fuel_used=500.0,
        solve_time_ms=12.5,
        solver_name="FAKE",
        converged=converged,
    )


class _FakeSolver:
    def __init__(self) -> None:
        self.calls: list[tuple[float, Plan | None]] = []
        self.fail_on_warm = False
        self.fail_always = False
        self.entered = threading.Event()
        self.release: threading.Event | None = None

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
    ) -> PdgSolution:
        del target, available_thrust, isp, dry_mass, tf_hint, accel_bias, max_iters
        self.calls.append((state.ut, previous))
        self.entered.set()
        if self.release is not None:
            self.release.wait(timeout=3.0)
        if self.fail_always:
            raise RuntimeError("always infeasible")
        if self.fail_on_warm and previous is not None:
            raise RuntimeError("warm start failed")
        return _solution(state.ut, z0=state.position.z)


def test_service_multi_booster_isolation_and_stats() -> None:
    solver_a = _FakeSolver()
    solver_b = _FakeSolver()
    target = TerminalTarget((0.0, 0.0, 0.0))

    with PdgSolveService(workers=1) as svc:
        svc.register("a", solver_a)
        svc.register("b", solver_b)
        with pytest.raises(ValueError, match="already registered"):
            svc.register("a", solver_a)

        svc.refresh("a", _state(ut=10.0, z=500.0), target=target)
        svc.refresh("b", _state(ut=20.0, z=800.0), target=target)
        assert svc.wait_idle(timeout=3.0)

        pa = svc.latest_plan("a")
        pb = svc.latest_plan("b")
        assert pa is not None and pb is not None
        assert pa.t0_ut == pytest.approx(10.0)
        assert pb.t0_ut == pytest.approx(20.0)
        assert pa.positions[0, 2] == pytest.approx(500.0)
        assert pb.positions[0, 2] == pytest.approx(800.0)

        st_a = svc.stats("a")
        assert st_a.solve_count == 1
        assert st_a.fail_count == 0
        assert st_a.converged is True
        assert st_a.last_solve_ms == pytest.approx(12.5)
        assert st_a.plan_age is not None

        with pytest.raises(KeyError):
            svc.latest_plan("missing")
        with pytest.raises(KeyError):
            svc.stats("missing")


def test_service_latest_wins_coalescing_and_warm_retry() -> None:
    solver = _FakeSolver()
    solver.release = threading.Event()
    solver.fail_on_warm = True
    target = TerminalTarget((0.0, 0.0, 0.0))

    with PdgSolveService(workers=1) as svc:
        svc.register("b", solver)
        svc.refresh("b", _state(ut=1.0), target=target)
        assert solver.entered.wait(timeout=2.0)

        # Queue multiple updates while the worker is blocked; only the latest runs.
        svc.refresh("b", _state(ut=2.0), target=target)
        svc.refresh("b", _state(ut=3.0), target=target)
        svc.refresh("b", _state(ut=4.0), target=target)
        solver.release.set()

        assert svc.wait_idle(timeout=3.0)
        # Call 0: ut=1.0 (cold). Call 1: ut=4.0 (warm -> fails). Call 2: ut=4.0 (cold retry).
        uts = [ut for ut, _ in solver.calls]
        assert uts == [1.0, 4.0, 4.0]
        assert solver.calls[1][1] is not None
        assert solver.calls[2][1] is None
        plan = svc.latest_plan("b")
        assert plan is not None and plan.t0_ut == pytest.approx(4.0)


def test_service_reset_invalidates_inflight_solve() -> None:
    solver = _FakeSolver()
    solver.release = threading.Event()
    target = TerminalTarget((0.0, 0.0, 0.0))

    with PdgSolveService(workers=1) as svc:
        svc.register("b", solver)
        svc.refresh("b", _state(ut=10.0), target=target)
        assert solver.entered.wait(timeout=2.0)

        # Reset while solve is in flight; stale result must be discarded.
        svc.reset("b")
        solver.release.set()
        assert svc.wait_idle(timeout=3.0)
        assert svc.latest_plan("b") is None
        assert svc.stats("b").solve_count == 0


def test_pdg_planner_facade_and_error_reporting() -> None:
    solver = _FakeSolver()
    target = TerminalTarget((0.0, 0.0, 0.0))
    with PdgPlanner(solver, name="test-pdg") as planner:
        planner.refresh(_state(ut=5.0), target=target)
        assert planner.wait_idle(timeout=3.0)
        assert planner.solve_count == 1
        assert planner.fail_count == 0
        assert planner.last_error is None
        assert planner.latest_solution() is not None
        assert not planner.is_busy

        solver.fail_always = True
        planner.refresh(_state(ut=6.0), target=target)
        assert planner.wait_idle(timeout=3.0)
        assert planner.fail_count == 1
        assert planner.last_error is not None
        assert "RuntimeError" in planner.last_error
        # Previous valid plan is preserved on failure.
        plan = planner.latest_plan()
        assert plan is not None and plan.t0_ut == pytest.approx(5.0)
        planner.reset()
        assert planner.latest_plan() is None
        assert planner.last_error is None


def test_service_unregister_stops_future_access() -> None:
    solver: Any = _FakeSolver()
    svc = PdgSolveService()
    svc.register("x", solver)
    svc.unregister("x")
    with pytest.raises(KeyError):
        svc.latest_plan("x")
    with pytest.raises(KeyError):
        svc.unregister("x")
    time.sleep(0.0)


def test_service_and_planner_warmup() -> None:
    class _WarmSolver(_FakeSolver):
        def __init__(self) -> None:
            super().__init__()
            self.warm_calls = 0

        def warmup(self) -> None:
            self.warm_calls += 1

    warm = _WarmSolver()
    plain = _FakeSolver()
    with PdgSolveService(workers=1) as svc:
        svc.register("warm", warm)
        svc.register("plain", plain)
        svc.warmup("warm")
        assert warm.warm_calls == 1
        svc.warmup()
        assert warm.warm_calls == 2

    warm_p = _WarmSolver()
    with PdgPlanner(warm_p) as planner:
        planner.warmup()
    assert warm_p.warm_calls == 1

    plain_p = _FakeSolver()
    with PdgPlanner(plain_p) as planner_plain:
        planner_plain.warmup()


def test_service_slot_planner_isolates_stop_across_boosters() -> None:
    solver_a = _FakeSolver()
    solver_b = _FakeSolver()
    target = TerminalTarget((0.0, 0.0, 0.0))

    with PdgSolveService(workers=1) as svc:
        svc.register("a", solver_a)
        svc.register("b", solver_b)
        pa = svc.planner("a")
        pb = svc.planner("b")

        pa.refresh(_state(ut=10.0), target=target)
        pb.refresh(_state(ut=20.0), target=target)
        assert svc.wait_idle(timeout=3.0)
        assert pa.latest_plan() is not None
        assert pb.latest_plan() is not None

        # Stopping slot planner 'a' resets only 'a'; 'b' and shared service keep running.
        pa.stop()
        assert pa.latest_plan() is None
        pb_plan = pb.latest_plan()
        assert pb_plan is not None and pb_plan.t0_ut == pytest.approx(20.0)

        pb.refresh(_state(ut=30.0), target=target)
        assert pb.wait_idle(timeout=3.0)
        pb_plan2 = pb.latest_plan()
        assert pb_plan2 is not None and pb_plan2.t0_ut == pytest.approx(30.0)


def test_service_register_replace_invalidates_inflight_solve() -> None:
    solver1 = _FakeSolver()
    solver1.release = threading.Event()
    solver2 = _FakeSolver()
    target = TerminalTarget((0.0, 0.0, 0.0))

    with PdgSolveService(workers=1) as svc:
        svc.register("b", solver1)
        svc.refresh("b", _state(ut=10.0), target=target)
        assert solver1.entered.wait(timeout=2.0)

        # Replace slot while solver1 is in flight; stale result must be discarded.
        svc.register("b", solver2, replace=True)
        solver1.release.set()
        assert svc.wait_idle(timeout=3.0)
        assert svc.latest_plan("b") is None
        assert svc.stats("b").solve_count == 0

        # Subsequent refresh executes on the replacement solver.
        svc.refresh("b", _state(ut=42.0), target=target)
        assert svc.wait_idle(timeout=3.0)
        plan = svc.latest_plan("b")
        assert plan is not None and plan.t0_ut == pytest.approx(42.0)
        assert len(solver2.calls) == 1


def test_service_priority_scheduling_serves_urgent_first() -> None:
    order: list[str] = []
    order_lock = threading.Lock()
    gate = threading.Event()
    entered_blocker = threading.Event()

    class _OrderedSolver(_FakeSolver):
        def __init__(self, tag: str, *, block: bool = False) -> None:
            super().__init__()
            self._tag = tag
            self._block = block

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
        ) -> PdgSolution:
            if self._block:
                entered_blocker.set()
                gate.wait(timeout=3.0)
            with order_lock:
                order.append(self._tag)
            return super().solve(
                state,
                target=target,
                available_thrust=available_thrust,
                isp=isp,
                dry_mass=dry_mass,
                tf_hint=tf_hint,
                accel_bias=accel_bias,
                previous=previous,
                max_iters=max_iters,
            )

    target = TerminalTarget((0.0, 0.0, 0.0))
    with PdgSolveService(workers=1) as svc:
        svc.register("blocker", _OrderedSolver("blocker", block=True))
        svc.register("low", _OrderedSolver("low"))
        svc.register("mid", _OrderedSolver("mid"))
        svc.register("urgent", _OrderedSolver("urgent"))

        svc.refresh("blocker", _state(ut=1.0), target=target, priority=0.0)
        assert entered_blocker.wait(timeout=2.0)

        svc.refresh("low", _state(ut=2.0), target=target, priority=50.0)
        svc.refresh("mid", _state(ut=3.0), target=target, priority=15.0)
        svc.refresh("urgent", _state(ut=4.0), target=target, priority=2.0)
        gate.set()
        assert svc.wait_idle(timeout=3.0)

    assert order == ["blocker", "urgent", "mid", "low"]


def test_service_priority_update_preempts_earlier_lower_priority() -> None:
    order: list[str] = []
    gate = threading.Event()
    entered_blocker = threading.Event()

    class _OrderedSolver(_FakeSolver):
        def __init__(self, tag: str, *, block: bool = False) -> None:
            super().__init__()
            self._tag = tag
            self._block = block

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
        ) -> PdgSolution:
            if self._block:
                entered_blocker.set()
                gate.wait(timeout=3.0)
            order.append(f"{self._tag}:{state.ut:.0f}")
            return super().solve(
                state,
                target=target,
                available_thrust=available_thrust,
                isp=isp,
                dry_mass=dry_mass,
                tf_hint=tf_hint,
                accel_bias=accel_bias,
                previous=previous,
                max_iters=max_iters,
            )

    target = TerminalTarget((0.0, 0.0, 0.0))
    with PdgSolveService(workers=1) as svc:
        svc.register("blocker", _OrderedSolver("blocker", block=True))
        svc.register("a", _OrderedSolver("a"))
        svc.register("b", _OrderedSolver("b"))

        svc.refresh("blocker", _state(ut=1.0), target=target, priority=0.0)
        assert entered_blocker.wait(timeout=2.0)

        # 'a' initially queued with low urgency, 'b' with medium urgency.
        svc.refresh("a", _state(ut=10.0), target=target, priority=40.0)
        svc.refresh("b", _state(ut=20.0), target=target, priority=10.0)
        # Updating 'a' with higher urgency preempts 'b' and coalesces 'a'.
        svc.refresh("a", _state(ut=30.0), target=target, priority=1.0)
        gate.set()
        assert svc.wait_idle(timeout=3.0)

    assert order == ["blocker:1", "a:30", "b:20"]


