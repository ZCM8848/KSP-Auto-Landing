import time

import pytest

from recovery.clock import FramePacer


def test_hz_validation() -> None:
    with pytest.raises(ValueError):
        FramePacer(hz=0)
    with pytest.raises(ValueError):
        FramePacer(hz=-1)


def test_tick_paces_to_frame_boundaries(monkeypatch: pytest.MonkeyPatch) -> None:
    times = iter([0.0, 0.10, 0.35, 0.60])
    monkeypatch.setattr(time, "monotonic", lambda: next(times))
    monkeypatch.setattr(time, "sleep", lambda seconds: None)
    pacer = FramePacer(hz=10.0)
    assert pacer.period == pytest.approx(0.1)
    assert pacer.tick() == pytest.approx(0.1)
    assert pacer.tick() == pytest.approx(0.2)
    assert pacer.tick() == pytest.approx(0.3)


def test_hz_changeable_at_runtime() -> None:
    pacer = FramePacer(hz=10.0)
    pacer.hz = 20.0
    assert pacer.period == pytest.approx(0.05)


def test_max_dt_caps_large_delay(monkeypatch: pytest.MonkeyPatch) -> None:
    """A stalled frame reports ``max_dt`` instead of the true elapsed time."""
    times = iter([0.0, 5.0, 7.0])  # origin, then a 5 s stall, then a 2 s stall
    monkeypatch.setattr(time, "monotonic", lambda: next(times))
    monkeypatch.setattr(time, "sleep", lambda seconds: None)
    pacer = FramePacer(hz=10.0, max_dt=0.5)
    assert pacer.tick() == pytest.approx(0.1)  # first frame = period
    assert pacer.tick() == pytest.approx(0.5)  # 5 s elapsed -> capped


def test_max_dt_validation() -> None:
    with pytest.raises(ValueError):
        FramePacer(hz=10.0, max_dt=0.0)
    with pytest.raises(ValueError):
        FramePacer(hz=10.0, max_dt=-1.0)


def test_wait_initial_snapshot_paths() -> None:
    import threading
    from typing import Any

    from recovery.clock import wait_initial_snapshot

    class _EventHandle:
        def __init__(self, snap: Any = None, err: BaseException | None = None) -> None:
            self._snap = snap
            self.telemetry_error = err
            self.wait_calls = 0

        def wait_for_snapshot(
            self, *, after_ut: float | None = None, timeout: float | None = None
        ) -> Any:
            del after_ut, timeout
            self.wait_calls += 1
            return self._snap

        def snapshot(self) -> Any:
            return self._snap

    sentinel = object()
    h_ok = _EventHandle(snap=sentinel)
    assert wait_initial_snapshot(h_ok, timeout=0.2) is sentinel
    assert h_ok.wait_calls == 1

    cancel = threading.Event()
    cancel.set()
    assert wait_initial_snapshot(_EventHandle(), timeout=0.2, cancel_event=cancel) is None

    with pytest.raises(RuntimeError, match="boom"):
        wait_initial_snapshot(_EventHandle(err=RuntimeError("boom")), timeout=0.2)

    with pytest.raises(RuntimeError, match="no telemetry snapshot"):
        wait_initial_snapshot(_EventHandle(snap=None), timeout=0.05)


def test_next_snapshot_event_and_polling() -> None:
    from typing import Any

    class _EventHandle:
        def __init__(self) -> None:
            self.seen_after: list[float | None] = []
            self.snap: Any = object()

        def wait_for_snapshot(
            self, *, after_ut: float | None = None, timeout: float | None = None
        ) -> Any:
            del timeout
            self.seen_after.append(after_ut)
            return self.snap

    eh = _EventHandle()
    pacer = FramePacer(hz=50.0)
    assert pacer.next_snapshot(eh, after_ut=12.5) is eh.snap
    assert eh.seen_after == [12.5]

    class _PollHandle:
        def __init__(self) -> None:
            self.calls = 0
            self.snap: Any = object()

        def snapshot(self) -> Any:
            self.calls += 1
            return self.snap

    ph = _PollHandle()
    pacer_poll = FramePacer(hz=100.0)
    assert pacer_poll.next_snapshot(ph) is ph.snap
    assert ph.calls == 1
