"""Opt-in microsecond profiling hooks for the recovery framework.

Instrumentation is cheap when disabled: :meth:`Profiler.section` returns a
shared no-op context manager after a single boolean check, so the hooks can
stay in production control-loop paths.

Usage::

    from recovery.perf import PROFILER

    PROFILER.enable()
    ...                         # framework records named section durations
    per_frame = PROFILER.take()  # {name: nanoseconds}, resets the totals

Section names currently emitted by the framework:

* ``pace.tick`` / ``pace.sleep`` — :meth:`recovery.clock.FramePacer.tick`
* ``io.snapshot`` / ``io.wait_snapshot`` —
  :meth:`recovery.ksp.connection.KspConnection.snapshot` /
  :meth:`recovery.ksp.connection.KspConnection.wait_for_snapshot`
* ``ctl.apply`` — :meth:`recovery.ksp.control.VesselControls.apply`
* ``ctl.batch`` / ``ctl.attitude`` / ``ctl.throttle`` / ``ctl.refframe`` /
  ``ctl.dir`` / ``ctl.up`` / ``ctl.roll`` / ``ctl.engaged`` / ``ctl.engage`` —
  individual and batched RPCs inside ``VesselControls.apply``.
"""

from __future__ import annotations

import contextvars
import threading
import time
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

_ACTIVE_SCOPE: contextvars.ContextVar[str | None] = contextvars.ContextVar(
    "recovery_profiler_scope", default=None
)


class _Section:
    """Times one ``with`` block and folds it into a :class:`Profiler`."""

    __slots__ = ("_prof", "_name", "_t0")

    def __init__(self, prof: Profiler, name: str) -> None:
        self._prof = prof
        self._name = name
        self._t0 = 0

    def __enter__(self) -> None:
        self._t0 = time.perf_counter_ns()

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        dt = time.perf_counter_ns() - self._t0
        prof = self._prof
        scope = _ACTIVE_SCOPE.get()
        with prof._lock:
            totals = prof._totals
            totals[self._name] = totals.get(self._name, 0) + dt
            counts = prof._counts
            counts[self._name] = counts.get(self._name, 0) + 1
            if scope is not None:
                s_totals = prof._scoped_totals.setdefault(scope, {})
                s_totals[self._name] = s_totals.get(self._name, 0) + dt
                s_counts = prof._scoped_counts.setdefault(scope, {})
                s_counts[self._name] = s_counts.get(self._name, 0) + 1


class _Noop:
    """Zero-overhead stand-in used while the profiler is disabled."""

    __slots__ = ()

    def __enter__(self) -> None:
        return None

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        return None


_NOOP = _Noop()


class Profiler:
    """Accumulates named section durations in nanoseconds (optionally per scope).

    Disabled ``section()`` calls stay lock-free via a shared no-op context
    manager.  Accumulator updates, :meth:`take`, :meth:`report`,
    :meth:`take_by_scope`, and :meth:`report_by_scope` are guarded by a lock
    so concurrent booster threads can safely enable profiling simultaneously.
    """

    def __init__(self) -> None:
        self._enabled = False
        self._lock = threading.Lock()
        self._totals: dict[str, int] = {}
        self._counts: dict[str, int] = {}
        self._scoped_totals: dict[str, dict[str, int]] = {}
        self._scoped_counts: dict[str, dict[str, int]] = {}

    @property
    def enabled(self) -> bool:
        return self._enabled

    def enable(self) -> None:
        self._enabled = True

    def disable(self) -> None:
        self._enabled = False

    @contextmanager
    def scope(self, name: str) -> Iterator[None]:
        """Bind subsequent sections on this thread/context to *name*."""
        token = _ACTIVE_SCOPE.set(name)
        try:
            yield
        finally:
            _ACTIVE_SCOPE.reset(token)

    def section(self, name: str) -> Any:
        """Return a context manager timing *name*, or a no-op when disabled."""
        if not self._enabled:
            return _NOOP
        return _Section(self, name)

    def take(self) -> dict[str, int]:
        """Return accumulated nanoseconds per section since the last take.

        Resets both flat and scoped accumulators, so the next :meth:`take`
        covers only the sections recorded afterwards.
        """
        with self._lock:
            out = self._totals
            self._totals = {}
            self._counts = {}
            self._scoped_totals = {}
            self._scoped_counts = {}
            return out

    def take_by_scope(self) -> dict[str, dict[str, int]]:
        """Return ``{scope: {name: total_ns}}`` and reset all accumulators."""
        with self._lock:
            out = self._scoped_totals
            self._totals = {}
            self._counts = {}
            self._scoped_totals = {}
            self._scoped_counts = {}
            return out

    def report(self) -> dict[str, tuple[int, int]]:
        """Return ``{name: (calls, total_ns)}`` without resetting."""
        with self._lock:
            return {
                name: (self._counts.get(name, 0), total) for name, total in self._totals.items()
            }

    def report_by_scope(self) -> dict[str, dict[str, tuple[int, int]]]:
        """Return ``{scope: {name: (calls, total_ns)}}`` without resetting."""
        with self._lock:
            return {
                scope: {
                    name: (self._scoped_counts.get(scope, {}).get(name, 0), total)
                    for name, total in totals.items()
                }
                for scope, totals in self._scoped_totals.items()
            }


PROFILER = Profiler()
