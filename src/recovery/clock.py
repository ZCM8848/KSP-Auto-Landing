"""Realtime loop pacing on top of a monotonic clock."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, cast

from .perf import PROFILER
from .types import FlightState

logger = logging.getLogger(__name__)


def wait_initial_snapshot(
    handle: Any,
    *,
    timeout: float = 10.0,
    cancel_event: threading.Event | None = None,
) -> FlightState | None:
    """Wait until *handle* publishes its first telemetry snapshot.

    Uses ``handle.wait_for_snapshot`` when available (event-driven wakeups) and
    falls back to polling ``handle.snapshot()`` every 20 ms for minimal test
    doubles.  Returns ``None`` only when *cancel_event* is set.
    """
    deadline = time.monotonic() + float(timeout)
    wait_fn = getattr(handle, "wait_for_snapshot", None)
    while time.monotonic() < deadline:
        if cancel_event is not None and cancel_event.is_set():
            return None
        err = handle.telemetry_error
        if err is not None:
            raise RuntimeError(f"telemetry failed while waiting for snapshot: {err}")
        if callable(wait_fn):
            rem = min(max(deadline - time.monotonic(), 0.0), 0.1)
            snap = cast(FlightState | None, wait_fn(timeout=rem))
            if snap is not None:
                return snap
            continue
        polled = cast(FlightState | None, handle.snapshot())
        if polled is not None:
            return polled
        time.sleep(0.02)
    raise RuntimeError(f"no telemetry snapshot received within {float(timeout):.1f} s")


class FramePacer:
    """Paces a loop to a target frequency with drift correction.

    Frame boundaries are anchored to integer multiples of the period from a
    fixed origin, so the long-run average rate matches ``hz`` exactly even when
    individual ticks jitter. If a tick runs past several boundaries the missed
    frames are skipped instead of accumulating lag.

    Usage::

        pacer = FramePacer(hz=50.0)
        while running:
            pacer.tick()
            # ... per-frame work using pacer.hz or pacer.period ...
    """

    def __init__(self, hz: float, *, max_dt: float | None = None) -> None:
        """Create a pacer locked to *hz* frames per second.

        *max_dt* optionally caps the *dt* returned by :meth:`tick` — a frame
        that stalls for longer (GC pause, debugger breakpoint) reports
        ``max_dt`` instead of the true elapsed time, protecting downstream
        integrators from a single huge step.  Note the **first** tick always
        returns ``period`` (there is no previous frame to measure a stall
        against) and is therefore not capped.

        Raises:
            ValueError: if *hz* is not positive.
            ValueError: if *max_dt* is not positive.
        """
        self.hz = hz
        self.max_dt = max_dt
        self._origin = time.monotonic()
        self._prev: float | None = None

    @property
    def hz(self) -> float:
        """Target frequency in frames per second. Setting it re-computes
        ``period`` immediately; the next ``tick()`` call honours the new rate.
        """
        return self._hz

    @hz.setter
    def hz(self, value: float) -> None:
        if value <= 0:
            raise ValueError(f"hz must be positive, got {value}")
        self._hz = float(value)

    @property
    def period(self) -> float:
        """Target frame duration in seconds (``1.0 / hz``)."""
        return 1.0 / self._hz

    @property
    def max_dt(self) -> float | None:
        """Upper bound on the *dt* returned by :meth:`tick` (``None`` = no cap)."""
        return self._max_dt

    @max_dt.setter
    def max_dt(self, value: float | None) -> None:
        if value is not None and value <= 0:
            raise ValueError(f"max_dt must be positive, got {value}")
        self._max_dt = value

    def tick(self) -> float:
        """Block until the next frame boundary and return the elapsed *dt* in
        seconds.

        The returned *dt* equals ``period`` on the first call and the real
        wall-clock delta on subsequent calls (which may be larger than
        ``period`` if the preceding tick was slow — the pacer catches up by
        skipping missed boundaries rather than queuing them).
        """
        with PROFILER.section("pace.tick"):
            now = time.monotonic()
            elapsed = now - self._origin
            # The tiny ``1e-12`` epsilon guards against floating-point round-off
            # landing just below an exact frame boundary (``elapsed * hz`` ending
            # in .999…9), which would otherwise make ``int()`` silently drop a
            # frame.
            frame = int(elapsed * self._hz + 1e-12) + 1
            target = self._origin + frame * self.period
            delay = target - now
            if delay > 0:
                with PROFILER.section("pace.sleep"):
                    time.sleep(delay)
                now = target
            dt = self.period if self._prev is None else now - self._prev
            if dt <= 0:
                # On Windows ``time.monotonic()`` has ~15.6 ms granularity, so
                # ``dt == 0`` can happen on fast loops; only warn when the
                # clock genuinely moved backwards.
                if dt < 0:
                    logger.warning(
                        "FramePacer: negative dt=%g detected (clock moved "
                        "backwards?); substituting period=%g",
                        dt,
                        self.period,
                    )
                dt = self.period
            if self._max_dt is not None:
                dt = min(dt, self._max_dt)
            self._prev = now
            return dt

    def next_snapshot(
        self,
        handle: Any,
        *,
        after_ut: float | None = None,
        max_wait: float = 0.05,
    ) -> FlightState | None:
        """Wait for the next snapshot while enforcing minimum frame spacing.

        On event-driven handles (``wait_for_snapshot``), sleeps only the
        remaining period since the previous tick and then blocks until a
        snapshot newer than *after_ut* arrives, eliminating duplicate-UT polling.
        Handles without ``wait_for_snapshot`` fall back to :meth:`tick` +
        ``handle.snapshot()``.
        """
        wait_fn = getattr(handle, "wait_for_snapshot", None)
        if not callable(wait_fn):
            self.tick()
            return cast(FlightState | None, handle.snapshot())
        if self._prev is not None:
            rem_period = self.period - (time.monotonic() - self._prev)
            if rem_period > 0.0:
                with PROFILER.section("pace.sleep"):
                    time.sleep(rem_period)
        wait_timeout = min(max(self.period, 0.02), float(max_wait))
        snap = cast(FlightState | None, wait_fn(after_ut=after_ut, timeout=wait_timeout))
        if snap is not None:
            self._prev = time.monotonic()
        return snap
