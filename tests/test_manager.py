import time
from collections.abc import Callable
from typing import Any

import pytest

from recovery.ksp import ConnectionManager
from recovery.types import Situation, Vector3
from tests.fakes import FakeClient, FakeVessel


def _pump(client: FakeClient, predicate: Callable[[], Any], timeout: float = 3.0) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if result is not None:
            return result
        time.sleep(0.005)
    return None


def test_snapshot_pipeline_and_controls(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel], ut=1234.0)
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    with ConnectionManager(address="127.0.0.1") as km:
        handle = km.add_booster("b1", "Booster 1", telemetry_hz=50.0)
        km.start()
        state = _pump(client, lambda: km.snapshot("b1"))
        assert state is not None
        assert state.ut == 1234.0
        assert state.met == 100.0
        assert state.position == Vector3(10.0, 20.0, 30.0)
        assert state.situation == Situation.FLYING
        assert state.landed is False
        assert state.specific_impulse == pytest.approx(300.0)
        assert state.max_acceleration == pytest.approx(400000.0 / 30000.0)
        handle.controls.apply(throttle=0.5)
        assert vessel.control.throttle == 0.5
    assert client.closed is True


def test_abort_all(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel_a = FakeVessel(name="Booster 1")
    vessel_b = FakeVessel(name="Booster 2")
    client = FakeClient([vessel_a, vessel_b])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "Booster 1")
    km.add_booster("b2", "Booster 2")
    km.start()
    vessel_a.control.throttle = 0.8
    vessel_a.auto_pilot.engaged = True
    vessel_b.control.throttle = 0.9
    vessel_b.auto_pilot.engaged = True
    km.abort_all()
    assert vessel_a.control.throttle == 0.0
    assert vessel_a.auto_pilot.engaged is False
    assert vessel_b.control.throttle == 0.0
    assert vessel_b.auto_pilot.engaged is False
    km.close()


def test_telemetry_first_frame_without_waiting_interval(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Work-first telemetry: the first snapshot appears well before one interval.

    With ``telemetry_hz=1.0`` (1 s interval) the old sleep-first loop could not
    publish anything before a full second; the work-first loop publishes
    immediately after the thread starts.
    """
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    with ConnectionManager(telemetry_hz=1.0) as km:
        km.add_booster("b1", "Booster 1")
        km.start()
        # 300 ms << 1 s interval; thread startup + one snapshot build is ms-scale.
        state = _pump(client, lambda: km.snapshot("b1"), timeout=0.3)
        assert state is not None
    assert client.closed is True


def test_telemetry_paces_via_sleep(monkeypatch: pytest.MonkeyPatch) -> None:
    """The telemetry loop paces with ``time.sleep(interval)``."""
    from recovery.ksp.telemetry import Telemetry

    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    real_sleep = time.sleep
    slept: list[float] = []

    def fake_sleep(seconds: float) -> None:
        slept.append(seconds)
        real_sleep(seconds)

    monkeypatch.setattr("recovery.ksp.telemetry.time.sleep", fake_sleep)
    tel = Telemetry(
        client=client,
        vessel=vessel,
        frame=vessel.surface_reference_frame,
        telemetry_hz=50.0,
    )
    tel.start()
    time.sleep(0.05)  # let the loop run a few iterations
    tel.stop()
    # The test thread's own 0.05s sleep is also recorded; filter to the
    # telemetry interval the loop must pace with.
    paced = [s for s in slept if s == pytest.approx(1.0 / 50.0)]
    assert paced, "telemetry loop never paced via time.sleep"
    assert all(s == pytest.approx(1.0 / 50.0) for s in paced)


def test_unknown_vessel_raises_and_closes(monkeypatch: pytest.MonkeyPatch) -> None:
    client = FakeClient([FakeVessel(name="Booster 1")])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    with pytest.raises(ValueError):
        km.add_booster("b1", "Does Not Exist")
    assert client.closed is True
    km.close()


def test_duplicate_booster_id(monkeypatch: pytest.MonkeyPatch) -> None:
    client = FakeClient([FakeVessel(name="A"), FakeVessel(name="B")])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "A")
    with pytest.raises(ValueError):
        km.add_booster("b1", "B")
    km.close()


def test_unknown_booster_id(monkeypatch: pytest.MonkeyPatch) -> None:
    client = FakeClient([FakeVessel(name="A")])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "A")
    with pytest.raises(KeyError):
        km.snapshot("nope")
    km.close()


def test_target_frame_registration(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    with ConnectionManager() as km:
        km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.4730633292066, lat=-0.185355657540052)
        km.start()
        assert km.frame("b1", "target") is not None
        assert km.frame("b1", "surface") is not None
        with pytest.raises(KeyError):
            km.frame("b1", "bogus")


def test_abort_all_after_close_is_noop(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "Booster 1")
    km.start()
    km.close()
    km.abort_all()


def test_close_cuts_thrust(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    handle = km.add_booster("b1", "Booster 1")
    km.start()
    handle.controls.apply(throttle=0.85)
    handle.controls.engage_auto_pilot()
    assert vessel.control.throttle == 0.85
    assert vessel.auto_pilot.engaged is True
    km.close()
    assert vessel.control.throttle == 0.0
    assert vessel.auto_pilot.engaged is False


def test_target_registration_after_start_rejected(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "Booster 1")
    km.start()
    with pytest.raises(RuntimeError):
        km.register_target("b1", lon=0.0, lat=0.0)
    km.close()


def test_abort_all_returns_failed_ids(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel_a = FakeVessel(name="Booster 1")
    vessel_b = FakeVessel(name="Booster 2")
    client = FakeClient([vessel_a, vessel_b])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "Booster 1")
    handle_b = km.add_booster("b2", "Booster 2")
    km.start()

    assert km.abort_all() == []

    def boom() -> None:
        raise OSError("WinError 10038: socket operation on non-socket")

    handle_b.controls.cut_thrust = boom  # type: ignore[method-assign]
    assert km.abort_all() == ["b2"]
    km.close()


def test_connection_manager_uses_single_port(monkeypatch: pytest.MonkeyPatch) -> None:
    """ConnectionManager connects with kRPC >= 0.8 single ``port`` signature."""
    seen: list[dict[str, object]] = []
    client = FakeClient([FakeVessel(name="Booster 1")])

    def fake_connect(*, name: str, address: str, port: int) -> FakeClient:
        seen.append({"name": name, "address": address, "port": port})
        return client

    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", fake_connect)
    monkeypatch.setattr("recovery.ksp.debug.krpc.connect", fake_connect)
    with ConnectionManager(address="127.0.0.1", port=50123) as km:
        km.add_booster("b1", "Booster 1")
        km.enable_debug()
    assert seen == [
        {"name": "recovery-b1", "address": "127.0.0.1", "port": 50123},
        {"name": "recovery-debug", "address": "127.0.0.1", "port": 50123},
    ]


def test_connection_start_precompiles_controls(monkeypatch: pytest.MonkeyPatch) -> None:
    """KspConnection.start() eagerly warms up compiled control expressions."""
    from recovery.ksp.control import VesselControls

    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    warmed: list[int] = []
    orig_warmup = VesselControls.warmup

    def spy_warmup(self: VesselControls) -> bool:
        warmed.append(1)
        return orig_warmup(self)

    monkeypatch.setattr(VesselControls, "warmup", spy_warmup)
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    with ConnectionManager(address="127.0.0.1") as km:
        km.add_booster("b1", "Booster 1")
        km.start()
    assert len(warmed) == 1


def test_register_target_aliases_autopilot_to_body_frame(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    with ConnectionManager() as km:
        handle = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.47, lat=-0.18)
        target_frame = km.frame("b1", "target")
        handle.controls.apply(
            target_direction=(0.0, 0.0, 1.0),
            up=(1.0, 0.0, 0.0),
            roll_angle=0.0,
            reference_frame=target_frame,
        )
        # AutoPilot must bind to persistent body.reference_frame, not target_frame.
        assert vessel.auto_pilot.reference_frame is vessel.orbit.body.reference_frame
        assert vessel.auto_pilot.reference_frame is not target_frame


def test_close_resets_autopilot_and_handles_stream_remove_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import atexit

    vessel = FakeVessel(name="Booster 1")
    reset_calls = 0

    def _reset() -> None:
        nonlocal reset_calls
        reset_calls += 1
        vessel.auto_pilot.engaged = False
        vessel.auto_pilot.reference_frame = None

    vessel.auto_pilot.reset = _reset  # type: ignore[method-assign]
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)

    unregistered: list[object] = []
    real_unregister = atexit.unregister

    def _spy_unregister(fn: object) -> None:
        unregistered.append(fn)
        real_unregister(fn)  # type: ignore[arg-type]

    monkeypatch.setattr(atexit, "unregister", _spy_unregister)

    km = ConnectionManager()
    handle = km.add_booster("b1", "Booster 1")
    km.register_target("b1", lon=-74.47, lat=-0.18)
    km.start()
    handle.controls.apply(
        target_direction=(0.0, 0.0, 1.0),
        reference_frame=km.frame("b1", "target"),
    )

    def _bad_remove() -> None:
        raise RuntimeError("stream already removed")

    client.streams[0].remove = _bad_remove  # type: ignore[method-assign]
    km.close()

    assert reset_calls == 1
    assert client.closed is True
    assert km.close in unregistered


def test_attach_and_detach_booster_after_start(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel_a = FakeVessel(name="Core")
    vessel_b = FakeVessel(name="Side-A")
    client = FakeClient([vessel_a, vessel_b])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)

    with ConnectionManager(telemetry_hz=50.0) as km:
        km.add_booster("core", "Core")
        km.start()
        # add_booster still rejects after start()
        with pytest.raises(RuntimeError):
            km.add_booster("late", "Side-A")
        # attach_booster works after start() with optional inline target
        side = km.attach_booster(
            "side_a",
            "Side-A",
            target_lon=-74.47,
            target_lat=-0.18,
            telemetry_hz=50.0,
        )
        assert km.booster_ids() == ("core", "side_a")
        assert _pump(client, side.snapshot) is not None
        assert side.frame("target") is not None

        km.detach_booster("side_a")
        assert km.booster_ids() == ("core",)
        assert side.is_open is False
        with pytest.raises(KeyError):
            km.detach_booster("side_a")
        assert km.vessel("core").is_open is True


def test_retarget_at_runtime_rebuilds_frame_and_telemetry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)

    with ConnectionManager(telemetry_hz=50.0) as km:
        handle = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.47, lat=-0.18)
        km.start()
        assert _pump(client, handle.snapshot) is not None

        old_frame = handle.frame("target")
        old_spec = handle.body_spec
        km.enable_debug()
        _ = handle.debug

        new_frame = km.retarget("b1", lon=-74.50, lat=-0.20)
        assert new_frame is not old_frame
        assert handle.frame("target") is new_frame
        assert _pump(client, handle.snapshot) is not None
        assert handle.body_spec is not old_spec
        # AutoPilot stays aliased to persistent body frame after retarget.
        handle.controls.apply(
            target_direction=(0.0, 0.0, 1.0),
            reference_frame=new_frame,
        )
        assert vessel.auto_pilot.reference_frame is vessel.orbit.body.reference_frame


def test_compiled_nested_tuple_telemetry_and_wait_for_snapshot() -> None:
    from recovery.ksp.telemetry import Telemetry

    class _FakeCompiledStream:
        def __init__(self, fn: Callable[[], Any]) -> None:
            self._fn = fn
            self.rate = 0.0
            self.removed = False

        def __call__(self) -> Any:
            return self._fn()

        def remove(self) -> None:
            self.removed = True

    class _FakeCompiledTelemetryClient(FakeClient):
        def __init__(self, vessels: list[FakeVessel], *, ut: float = 100.0) -> None:
            super().__init__(vessels, ut=ut)
            self.compile_calls = 0
            self.compiled_streams: list[_FakeCompiledStream] = []
            self.wait_calls = 0
            self.fail_compile = False

        def compile(self, func: Callable[..., Any]) -> Callable[..., Any]:
            self.compile_calls += 1
            if self.fail_compile:
                raise RuntimeError("compile unsupported")
            return func

        def run(self, expr: Callable[..., Any], *args: Any) -> Any:
            return expr(*args)

        def add_stream(self, func: Callable[..., Any], *args: Any) -> Any:
            if not args and self.compile_calls > 0 and not self.fail_compile:
                stream = _FakeCompiledStream(func)
                self.compiled_streams.append(stream)
                return stream
            return super().add_stream(func, *args)

        def wait_for_stream_update(self, timeout: float | None = None) -> bool:
            self.wait_calls += 1
            self.stream_update_condition.wait(timeout=min(timeout or 0.01, 0.01))
            return True

    vessel = FakeVessel(name="Booster 1")
    client = _FakeCompiledTelemetryClient([vessel], ut=500.0)
    tel = Telemetry(
        client=client,
        vessel=vessel,
        frame=vessel.surface_reference_frame,
        telemetry_hz=40.0,
    )
    tel.start()
    try:
        assert len(client.compiled_streams) == 1
        assert client.compiled_streams[0].rate == 40.0
        assert tel._compiled_mode is True
        snap1 = tel.wait_for_snapshot(timeout=1.0)
        assert snap1 is not None
        assert snap1.ut == 500.0
        assert snap1.position == Vector3(10.0, 20.0, 30.0)
        assert snap1.atmosphere_depth == 70000.0
        assert snap1.situation == Situation.FLYING
        assert snap1.max_acceleration == pytest.approx(400000.0 / 30000.0)
        assert snap1.available_reaction_wheel_torque.negative == Vector3(1000.0, 800.0, 500.0)

        # Advance UT and verify wait_for_snapshot wakes on newer UT.
        client.space_center.ut = 500.5
        with client.stream_update_condition:
            client.stream_update_condition.notify_all()
        snap2 = tel.wait_for_snapshot(after_ut=500.0, timeout=1.0)
        assert snap2 is not None
        assert snap2.ut == 500.5
        assert client.wait_calls >= 1
    finally:
        tel.stop()
    assert client.compiled_streams[0].removed is True

    # Graceful fallback to 29 legacy streams when compile() fails.
    fb_client = _FakeCompiledTelemetryClient([vessel], ut=600.0)
    fb_client.fail_compile = True
    fb_tel = Telemetry(
        client=fb_client,
        vessel=vessel,
        frame=vessel.surface_reference_frame,
        telemetry_hz=20.0,
    )
    fb_tel.start()
    try:
        assert fb_tel._compiled_mode is False
        assert len(fb_client.streams) == 29
        snap = fb_tel.wait_for_snapshot(timeout=1.0)
        assert snap is not None and snap.ut == 600.0
    finally:
        fb_tel.stop()


