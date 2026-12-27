"""Unit & concurrency tests for MissionProtocol, PhysicsBubbleGuard, and FleetRunner."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any

import pytest

from recovery.fleet import (
    BoosterTask,
    BoosterTickEvent,
    FleetRunner,
    PhysicsBubbleGuard,
)
from recovery.types import FlightState, Quaternion, Situation, Vector3


def _state(ut: float, *, loaded: bool = True, packed: bool = False) -> FlightState:
    return FlightState(
        ut=ut,
        met=ut,
        position=Vector3(0.0, 0.0, ut),
        velocity=Vector3(0.0, 0.0, 1.0),
        velocity_surface=Vector3(0.0, 0.0, 1.0),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=ut,
        surface_altitude=ut,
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
        loaded=loaded,
        packed=packed,
        landed=False,
        atmosphere_density=0.5,
        atmosphere_depth=70000.0,
        frame=None,
    )


class _FakeControls:
    def __init__(self) -> None:
        self.apply_count = 0
        self.cut_count = 0

    def apply(self, **kwargs: Any) -> None:
        del kwargs
        self.apply_count += 1

    def cut_thrust(self) -> None:
        self.cut_count += 1


class _FakeHandle:
    def __init__(self, *, start_ut: float = 0.0, step_ut: float = 0.1) -> None:
        self._ut = start_ut
        self._step_ut = step_ut
        self._loaded = True
        self._packed = False
        self.physics_range = 0.0
        self.telemetry_error: BaseException | None = None
        self.controls = _FakeControls()
        self.fail_on_snapshot = False

    def snapshot(self) -> FlightState | None:
        if self.fail_on_snapshot:
            self.telemetry_error = RuntimeError("telemetry died")
            return None
        self._ut += self._step_ut
        return _state(self._ut, loaded=self._loaded, packed=self._packed)

    def is_controllable(self) -> bool:
        return self._loaded and not self._packed


@dataclass(frozen=True, slots=True)
class _FakeCmd:
    phase: str
    throttle: float
    nose: tuple[float, float, float]
    legs: bool | None
    rcs: bool
    brakes: bool | None
    active_plan: Any
    done: bool
    solver_error: str | None
    center_engine_only: bool


class _CountingMission:
    def __init__(self, name: str, ticks_to_done: int, *, fail_at: int | None = None) -> None:
        self._name = name
        self._ticks_to_done = ticks_to_done
        self._fail_at = fail_at
        self.ticks = 0
        self.phase = "init"

    def start(self, initial_state: FlightState) -> None:
        del initial_state
        self.phase = "running"

    def step(self, state: FlightState, *, dt: float | None = None) -> _FakeCmd:
        del state, dt
        self.ticks += 1
        if self._fail_at is not None and self.ticks == self._fail_at:
            self.phase = "failed"
            raise RuntimeError(f"{self._name} boom")
        done = self.ticks >= self._ticks_to_done
        self.phase = "complete" if done else f"{self._name}_run"
        return _FakeCmd(
            phase=self.phase,
            throttle=0.0 if done else 0.5,
            nose=(0.0, 0.0, 1.0),
            legs=True,
            rcs=not done,
            brakes=False,
            active_plan=None,
            done=done,
            solver_error=None,
            center_engine_only=False,
        )

    def close(self) -> None:
        pass


def test_fleet_runner_heterogeneous_missions_and_shared_state() -> None:
    ha = _FakeHandle()
    hb = _FakeHandle()
    ma = _CountingMission("ascent", ticks_to_done=3)
    mb = _CountingMission("ship", ticks_to_done=5)
    seen_sibling = threading.Event()

    def observe_b(ev: BoosterTickEvent) -> None:
        if ev.fleet_state.get("a") is not None:
            seen_sibling.set()

    with FleetRunner(physics_guard=PhysicsBubbleGuard(min_radius_m=25_000.0)) as runner:
        runner.add(
            BoosterTask(
                booster_id="a",
                handle=ha,
                mission=ma,
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
                physics_range_m=30_000.0,
            )
        )
        runner.add(
            BoosterTask(
                booster_id="b",
                handle=hb,
                mission=mb,
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
                physics_range_m=10_000.0,
                on_tick=observe_b,
            )
        )
        results = runner.run_all()
        assert results["a"].ok and results["a"].final_phase == "complete"
        assert results["b"].ok and results["b"].final_phase == "complete"
        assert seen_sibling.is_set()
        assert ha.physics_range == pytest.approx(30_000.0)
        assert hb.physics_range == pytest.approx(25_000.0)

    # Exiting FleetRunner restores physics_range on all tracked handles.
    assert ha.physics_range == 0.0
    assert hb.physics_range == 0.0


def test_fleet_runner_fault_isolation_keeps_sibling_alive() -> None:
    ha = _FakeHandle()
    hb = _FakeHandle()
    ma = _CountingMission("bad", ticks_to_done=10, fail_at=2)
    mb = _CountingMission("good", ticks_to_done=6)

    with FleetRunner() as runner:
        runner.add(
            BoosterTask(
                booster_id="bad",
                handle=ha,
                mission=ma,
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
            )
        )
        runner.add(
            BoosterTask(
                booster_id="good",
                handle=hb,
                mission=mb,
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
            )
        )
        results = runner.run_all()

    assert not results["bad"].ok
    assert isinstance(results["bad"].error, RuntimeError)
    assert ha.controls.cut_count == 1
    assert results["good"].ok
    assert results["good"].final_phase == "complete"
    assert hb.controls.cut_count == 0


def test_fleet_runner_dynamic_spawn_mid_flight() -> None:
    core_handle = _FakeHandle()
    side_handle = _FakeHandle()
    core_mission = _CountingMission("core", ticks_to_done=5)
    side_mission = _CountingMission("side", ticks_to_done=3)
    spawned = False

    with FleetRunner() as runner:

        def on_core_tick(ev: BoosterTickEvent) -> None:
            nonlocal spawned
            if not spawned and core_mission.ticks == 2:
                spawned = True
                runner.spawn(
                    BoosterTask(
                        booster_id="side",
                        handle=side_handle,
                        mission=side_mission,
                        reference_frame=object(),
                        up_ref=(1.0, 0.0, 0.0),
                        control_hz=200.0,
                    )
                )

        runner.add(
            BoosterTask(
                booster_id="core",
                handle=core_handle,
                mission=core_mission,
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
                on_tick=on_core_tick,
            )
        )
        results = runner.run_all()

    assert spawned is True
    assert set(results) == {"core", "side"}
    assert results["core"].ok
    assert results["side"].ok


def test_fleet_runner_barrier_aborts_cleanly_on_startup_failure() -> None:
    bad_handle = _FakeHandle()
    bad_handle.fail_on_snapshot = True
    good_handle = _FakeHandle()
    t0 = time.monotonic()

    with FleetRunner() as runner:
        runner.add(
            BoosterTask(
                booster_id="bad",
                handle=bad_handle,
                mission=_CountingMission("bad", 3),
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
            )
        )
        runner.add(
            BoosterTask(
                booster_id="good",
                handle=good_handle,
                mission=_CountingMission("good", 3),
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
            )
        )
        results = runner.run_all()

    elapsed = time.monotonic() - t0
    assert elapsed < 5.0, f"barrier did not abort promptly ({elapsed:.2f}s)"
    assert not results["bad"].ok
    assert not results["good"].ok
    assert isinstance(results["good"].error, threading.BrokenBarrierError)


def test_fleet_runner_uses_event_driven_wait_for_snapshot() -> None:
    class _EventHandle(_FakeHandle):
        def __init__(self) -> None:
            super().__init__(start_ut=10.0, step_ut=0.05)
            self.wait_calls = 0

        def wait_for_snapshot(
            self,
            *,
            after_ut: float | None = None,
            timeout: float | None = None,
        ) -> FlightState | None:
            del after_ut, timeout
            self.wait_calls += 1
            return self.snapshot()

    handle = _EventHandle()
    mission = _CountingMission("ev", ticks_to_done=4)
    with FleetRunner() as runner:
        runner.add(
            BoosterTask(
                booster_id="ev",
                handle=handle,
                mission=mission,
                reference_frame=object(),
                up_ref=(1.0, 0.0, 0.0),
                control_hz=200.0,
            )
        )
        results = runner.run_all()
    assert results["ev"].ok
    assert handle.wait_calls >= 4
