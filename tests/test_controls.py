import pytest

from recovery.ksp.control import VesselControls
from tests.fakes import FakeVessel


def test_throttle_clamped() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    controls.apply(throttle=1.5)
    assert vessel.control.throttle == 1.0
    controls.apply(throttle=-0.5)
    assert vessel.control.throttle == 0.0


def test_target_direction_normalized_and_engages() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    frame = object()
    controls.apply(
        target_direction=(0.0, 0.0, -5.0),
        up=(0.0, 1.0, 0.0),
        roll_angle=10.0,
        reference_frame=frame,
    )
    auto_pilot = vessel.auto_pilot
    assert auto_pilot.reference_frame is frame
    assert auto_pilot.target_direction == (0.0, 0.0, -1.0)
    assert auto_pilot.up_reference == (0.0, 1.0, 0.0)
    assert auto_pilot.target_roll == 10.0
    assert auto_pilot.engaged is True


def test_target_direction_requires_reference_frame() -> None:
    controls = VesselControls(FakeVessel())
    with pytest.raises(ValueError):
        controls.apply(target_direction=(1.0, 0.0, 0.0))


def test_target_direction_zero_rejected() -> None:
    controls = VesselControls(FakeVessel())
    with pytest.raises(ValueError):
        controls.apply(target_direction=(0.0, 0.0, 0.0), reference_frame=object())


def test_mixed_apply() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    frame = object()
    controls.apply(throttle=0.4, target_direction=(0.0, 1.0, 0.0), reference_frame=frame)
    assert vessel.control.throttle == 0.4
    assert vessel.auto_pilot.target_direction == (0.0, 1.0, 0.0)


def test_repoint_does_not_toggle_engaged() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    frame = object()
    controls.apply(target_direction=(0.0, 1.0, 0.0), reference_frame=frame, throttle=0.5)
    assert vessel.auto_pilot.engaged is True
    controls.apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame, throttle=0.3)
    assert vessel.auto_pilot.engaged is True


def test_repoint_after_manual_disengage() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    frame = object()
    controls.apply(target_direction=(0.0, 1.0, 0.0), reference_frame=frame, throttle=0.5)
    controls.disengage_auto_pilot()
    assert vessel.auto_pilot.engaged is False
    controls.apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame, throttle=0.3)
    assert vessel.auto_pilot.engaged is True
    assert vessel.auto_pilot.target_direction == (0.0, 0.0, 1.0)


def test_target_smoothing_time() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    controls.target_smoothing_time = 0.3
    assert controls.target_smoothing_time == 0.3


def test_cut_thrust() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    controls.apply(throttle=0.9)
    controls.engage_auto_pilot()
    controls.cut_thrust()
    assert vessel.control.throttle == 0.0
    assert vessel.auto_pilot.engaged is False


def test_staging_and_action_groups() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    controls.activate_next_stage()
    assert vessel.control.stage_calls == 1
    controls.set_action_group(1, True)
    assert controls.get_action_group(1) is True
    controls.toggle_action_group(1)
    assert controls.get_action_group(1) is False


def test_reference_frame_switches_on_change() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    frame_a = object()
    frame_b = object()
    controls.apply(target_direction=(0.0, 1.0, 0.0), reference_frame=frame_a)
    assert vessel.auto_pilot.reference_frame is frame_a
    controls.apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame_b)
    assert vessel.auto_pilot.reference_frame is frame_b
    # 回切 b → a，确保双向切换都生效
    controls.apply(target_direction=(1.0, 0.0, 0.0), reference_frame=frame_a)
    assert vessel.auto_pilot.reference_frame is frame_a


def test_apply_brakes_forwards() -> None:
    vessel = FakeVessel()
    controls = VesselControls(vessel)
    controls.apply(brakes=True)
    assert vessel.control.brakes is True
    controls.apply(brakes=False)
    assert vessel.control.brakes is False


def test_engaged_cache_avoids_redundant_reads_and_invalidates() -> None:
    class _CountingAutoPilot:
        def __init__(self) -> None:
            self._engaged = False
            self.engaged_reads = 0
            self.reference_frame = None
            self.target_direction = None
            self.up_reference = None
            self.target_roll = None

        @property
        def engaged(self) -> bool:
            self.engaged_reads += 1
            return self._engaged

        @engaged.setter
        def engaged(self, value: bool) -> None:
            self._engaged = value

    vessel = FakeVessel()
    ap = _CountingAutoPilot()
    vessel.auto_pilot = ap  # type: ignore[assignment]
    controls = VesselControls(vessel)
    frame = object()

    controls.apply(target_direction=(0.0, 1.0, 0.0), reference_frame=frame)
    assert ap._engaged is True
    assert ap.engaged_reads == 1

    # Steady-state repointing must not issue redundant engaged read RPCs.
    for z in (0.1, 0.2, 0.3, 0.4):
        controls.apply(target_direction=(0.0, 1.0, z), reference_frame=frame)
    assert ap.engaged_reads == 1

    # External state-altering actions invalidate the cache.
    controls.set_action_group(1, True)
    ap._engaged = False
    controls.apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame)
    assert ap._engaged is True
    assert ap.engaged_reads == 2

    controls.disengage_auto_pilot()
    controls.apply(target_direction=(1.0, 0.0, 0.0), reference_frame=frame)
    assert ap._engaged is True
    # Known False does not need a read RPC before re-engaging.
    assert ap.engaged_reads == 2

    controls.cut_thrust()
    controls.apply(target_direction=(0.0, 1.0, 0.0), reference_frame=frame)
    assert ap._engaged is True
    assert ap.engaged_reads == 2
    controls.clear_cache()
    controls.apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame)
    assert ap.engaged_reads == 3


def test_frame_alias_transforms_vectors_and_uses_backing_frame() -> None:
    from recovery.ksp.reference_frames import DirectionTransform

    vessel = FakeVessel()
    controls = VesselControls(vessel)
    target_frame = object()
    backing_frame = object()
    other_frame = object()
    # Swap X->Y, Y->-X, Z->Z
    xform = DirectionTransform((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    controls.register_frame_alias(target_frame, backing_frame, xform)

    controls.apply(
        target_direction=(0.0, 0.0, 2.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=target_frame,
    )
    assert vessel.auto_pilot.reference_frame is backing_frame
    assert vessel.auto_pilot.target_direction == pytest.approx((0.0, 0.0, 1.0))
    assert vessel.auto_pilot.up_reference == pytest.approx((0.0, 1.0, 0.0))

    # Unregistered frame bypasses alias directly.
    controls.apply(
        target_direction=(1.0, 0.0, 0.0),
        up=(0.0, 1.0, 0.0),
        reference_frame=other_frame,
    )
    assert vessel.auto_pilot.reference_frame is other_frame
    assert vessel.auto_pilot.target_direction == pytest.approx((1.0, 0.0, 0.0))
    assert vessel.auto_pilot.up_reference == pytest.approx((0.0, 1.0, 0.0))


def test_point_at_order_and_cache_invalidation_on_frame_switch() -> None:
    class _RecordingAutoPilot:
        def __init__(self) -> None:
            self.writes: list[tuple[str, object]] = []
            self._engaged = False

        @property
        def engaged(self) -> bool:
            return self._engaged

        @engaged.setter
        def engaged(self, value: bool) -> None:
            self._engaged = value
            self.writes.append(("engaged", value))

        def __setattr__(self, name: str, value: object) -> None:
            object.__setattr__(self, name, value)
            if name in ("reference_frame", "up_reference", "target_direction", "target_roll"):
                self.writes.append((name, value))

    vessel = FakeVessel()
    ap = _RecordingAutoPilot()
    vessel.auto_pilot = ap  # type: ignore[assignment]
    controls = VesselControls(vessel)
    frame_a = object()
    frame_b = object()

    controls.apply(
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame_a,
    )
    assert [name for name, _ in ap.writes] == [
        "reference_frame",
        "up_reference",
        "target_direction",
        "target_roll",
        "engaged",
    ]

    # Switching frames must re-send identical numeric vectors.
    ap.writes.clear()
    controls.apply(
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame_b,
    )
    assert [name for name, _ in ap.writes] == [
        "reference_frame",
        "up_reference",
        "target_direction",
        "target_roll",
    ]

    # clear_cache must also invalidate _last_ref_frame.
    ap.writes.clear()
    controls.clear_cache()
    controls.apply(
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame_b,
    )
    assert ("reference_frame", frame_b) in ap.writes


def test_reset_auto_pilot() -> None:
    class _ResettableAutoPilot:
        def __init__(self) -> None:
            self.engaged = True
            self.reference_frame: object = None
            self.target_direction: object = None
            self.up_reference: object = None
            self.target_roll: object = None
            self.reset_calls = 0

        def reset(self) -> None:
            self.reset_calls += 1
            self.engaged = False
            self.reference_frame = None

    vessel = FakeVessel()
    ap = _ResettableAutoPilot()
    vessel.auto_pilot = ap  # type: ignore[assignment]
    controls = VesselControls(vessel)
    controls.apply(target_direction=(0.0, 0.0, 1.0), reference_frame=object())
    controls.reset_auto_pilot()
    assert ap.reset_calls == 1
    assert ap.engaged is False
    assert ap.reference_frame is None


def test_set_reference_frame_destroyed_recovery_and_invalid_state() -> None:
    from recovery.ksp.exceptions import InvalidState

    class ObjectDestroyedException(RuntimeError):
        pass

    class _RecoverableAutoPilot:
        def __init__(self, *, reset_fails: bool) -> None:
            self._poisoned = True
            self._reset_fails = reset_fails
            self.engaged = False
            self._reference_frame: object = None
            self.target_direction: object = None
            self.up_reference: object = None
            self.target_roll: object = None
            self.reset_calls = 0

        @property
        def reference_frame(self) -> object:
            return self._reference_frame

        @reference_frame.setter
        def reference_frame(self, value: object) -> None:
            if self._poisoned:
                raise ObjectDestroyedException("frame destroyed")
            self._reference_frame = value

        def reset(self) -> None:
            self.reset_calls += 1
            if self._reset_fails:
                raise ObjectDestroyedException("frame destroyed in reset")
            self._poisoned = False

    vessel = FakeVessel()
    ap_ok = _RecoverableAutoPilot(reset_fails=False)
    vessel.auto_pilot = ap_ok  # type: ignore[assignment]
    frame = object()
    VesselControls(vessel).apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame)
    assert ap_ok.reset_calls == 1
    assert ap_ok.reference_frame is frame

    vessel_bad = FakeVessel()
    ap_bad = _RecoverableAutoPilot(reset_fails=True)
    vessel_bad.auto_pilot = ap_bad  # type: ignore[assignment]
    with pytest.raises(InvalidState, match="destroyed reference frame"):
        VesselControls(vessel_bad).apply(target_direction=(0.0, 0.0, 1.0), reference_frame=frame)


def test_throttle_and_direction_deadbands_preserve_boundaries() -> None:
    class _CountingControl:
        def __init__(self) -> None:
            self.throttle_writes: list[float] = []

        @property
        def throttle(self) -> float:
            return self.throttle_writes[-1] if self.throttle_writes else 0.0

        @throttle.setter
        def throttle(self, value: float) -> None:
            self.throttle_writes.append(value)

    class _CountingAutoPilot:
        def __init__(self) -> None:
            self.engaged = True
            self.reference_frame: object = None
            self.up_reference: object = None
            self.target_roll: object = None
            self.dir_writes: list[tuple[float, float, float]] = []

        @property
        def target_direction(self) -> tuple[float, float, float]:
            return self.dir_writes[-1]

        @target_direction.setter
        def target_direction(self, value: tuple[float, float, float]) -> None:
            self.dir_writes.append(value)

    vessel = FakeVessel()
    ctl = _CountingControl()
    ap = _CountingAutoPilot()
    vessel.control = ctl  # type: ignore[assignment]
    vessel.auto_pilot = ap  # type: ignore[assignment]
    controls = VesselControls(vessel, throttle_deadband=1e-3, direction_deadband_deg=0.05)
    frame = object()

    controls.apply(throttle=0.5, target_direction=(0.0, 0.0, 1.0), reference_frame=frame)
    assert len(ctl.throttle_writes) == 1
    assert len(ap.dir_writes) == 1

    # Sub-deadband jitter must be suppressed.
    controls.apply(throttle=0.5005, target_direction=(0.0005, 0.0, 1.0), reference_frame=frame)
    assert len(ctl.throttle_writes) == 1
    assert len(ap.dir_writes) == 1

    # Larger change writes through.
    controls.apply(throttle=0.502, target_direction=(0.01, 0.0, 1.0), reference_frame=frame)
    assert len(ctl.throttle_writes) == 2
    assert len(ap.dir_writes) == 2

    # Hard boundaries 0.0 and 1.0 must never be suppressed by deadband.
    controls.apply(throttle=0.0004)
    assert len(ctl.throttle_writes) == 3
    controls.apply(throttle=0.0)
    assert ctl.throttle_writes[-1] == 0.0
    assert len(ctl.throttle_writes) == 4
    controls.apply(throttle=0.9996)
    assert len(ctl.throttle_writes) == 5
    controls.apply(throttle=1.0)
    assert ctl.throttle_writes[-1] == 1.0
    assert len(ctl.throttle_writes) == 6


def test_compiled_atomic_control_batching_and_fallback() -> None:
    from collections.abc import Callable
    from typing import Any

    class _ModernAutoPilot:
        def __init__(self) -> None:
            self.engaged = False
            self.reference_frame: object = None
            self.up_reference: object = None
            self.target_direction: object = None
            self.target_roll: object = None
            self.set_dir_up_calls: list[tuple[object, object, float]] = []

        def set_direction_and_up(
            self, direction: object, up: object, roll: float = 0.0
        ) -> None:
            self.set_dir_up_calls.append((direction, up, roll))
            self.target_direction = direction
            self.up_reference = up
            self.target_roll = roll

    class _FakeCompiledClient:
        def __init__(self, *, fail_compile: bool = False) -> None:
            self.fail_compile = fail_compile
            self.compiled_names: list[str] = []
            self.runs: list[tuple[str, tuple[object, ...]]] = []

        def compile(self, func: Callable[..., Any]) -> str:
            if self.fail_compile:
                raise RuntimeError("compile unsupported")
            self.compiled_names.append(func.__name__)
            return func.__name__

        def run(self, expr: str, *args: object) -> None:
            self.runs.append((expr, args))

    vessel = FakeVessel()
    ap = _ModernAutoPilot()
    vessel.auto_pilot = ap  # type: ignore[assignment]
    client = _FakeCompiledClient()
    controls = VesselControls(vessel, client=client)
    frame = object()

    # Initial combined command batches throttle + dir + up + roll + engage into 1 run.
    controls.apply(
        throttle=0.8,
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame,
    )
    assert len(client.runs) == 1
    assert client.runs[0][0] == "_set_throttle_and_attitude"
    assert client.runs[0][1][4] is True

    # Steady-state throttle + direction batches into 1 run (no redundant up/roll/engage).
    controls.apply(
        throttle=0.75,
        target_direction=(0.0, 0.1, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame,
    )
    assert len(client.runs) == 2
    assert client.runs[1][0] == "_set_throttle_and_direction"

    # Attitude-only multi-field change (after frame change) uses _set_attitude.
    controls.apply(
        target_direction=(0.1, 0.0, 1.0),
        up=(0.0, 1.0, 0.0),
        roll_angle=5.0,
        reference_frame=frame,
    )
    assert len(client.runs) == 3
    assert client.runs[2][0] == "_set_attitude"

    # cut_thrust() uses 1 compiled RPC.
    controls.cut_thrust()
    assert len(client.runs) == 4
    assert client.runs[3][0] == "_cut_thrust"

    # Compilation failure falls back cleanly to sequential writes.
    fb_vessel = FakeVessel()
    fb_ap = _ModernAutoPilot()
    fb_vessel.auto_pilot = fb_ap  # type: ignore[assignment]
    fb_client = _FakeCompiledClient(fail_compile=True)
    fb_controls = VesselControls(fb_vessel, client=fb_client)
    fb_controls.apply(
        throttle=0.6,
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame,
    )
    assert fb_vessel.control.throttle == 0.6
    assert len(fb_ap.set_dir_up_calls) == 1
    assert fb_ap.engaged is True

    # Omitting roll_angle must leave roll unconstrained (skip set_direction_and_up).
    uncon_vessel = FakeVessel()
    uncon_ap = _ModernAutoPilot()
    uncon_vessel.auto_pilot = uncon_ap  # type: ignore[assignment]
    VesselControls(uncon_vessel).apply(
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        reference_frame=frame,
    )
    assert uncon_ap.set_dir_up_calls == []
    assert uncon_ap.target_roll is None
    assert uncon_ap.target_direction == (0.0, 0.0, 1.0)
    assert uncon_ap.up_reference == (1.0, 0.0, 0.0)


def test_compiled_controls_warmup_precompiles_and_avoids_flight_compile() -> None:
    from collections.abc import Callable
    from typing import Any

    class _ModernAutoPilot:
        def __init__(self) -> None:
            self.engaged = False
            self.reference_frame: object = None
            self.up_reference: object = None
            self.target_direction: object = None
            self.target_roll: object = None

        def set_direction_and_up(
            self, direction: object, up: object, roll: float = 0.0
        ) -> None:
            del direction, up, roll

    class _SpyClient:
        def __init__(self) -> None:
            self.compiled: list[str] = []
            self.runs: list[str] = []

        def compile(self, func: Callable[..., Any]) -> str:
            self.compiled.append(func.__name__)
            return func.__name__

        def run(self, expr: str, *args: object) -> None:
            del args
            self.runs.append(expr)

    vessel = FakeVessel()
    vessel.auto_pilot = _ModernAutoPilot()  # type: ignore[assignment]
    client = _SpyClient()
    controls = VesselControls(vessel, client=client)

    assert controls.warmup() is True
    assert set(client.compiled) == {
        "_set_throttle_and_direction",
        "_cut_thrust",
        "_set_throttle_and_attitude",
        "_set_attitude",
    }
    compiled_count = len(client.compiled)
    # Second warmup is idempotent.
    assert controls.warmup() is True
    assert len(client.compiled) == compiled_count

    frame = object()
    controls.apply(
        throttle=0.7,
        target_direction=(0.0, 0.0, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame,
    )
    controls.apply(
        throttle=0.6,
        target_direction=(0.0, 0.1, 1.0),
        up=(1.0, 0.0, 0.0),
        roll_angle=0.0,
        reference_frame=frame,
    )
    controls.cut_thrust()
    # Zero compilations occurred during flight commands.
    assert len(client.compiled) == compiled_count
    assert client.runs == [
        "_set_throttle_and_attitude",
        "_set_throttle_and_direction",
        "_cut_thrust",
    ]
