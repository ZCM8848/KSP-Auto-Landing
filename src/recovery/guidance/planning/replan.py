"""Mission-agnostic MPC replanning cadence, freeze window, and plan acceptance."""

from __future__ import annotations

import numpy as np

from ...types import FlightState
from ..plan import Plan, TerminalTarget


class ReplanPolicy:
    """Controls MPC replanning cadence, freeze window, and plan acceptance."""

    def __init__(self, replan_period: float) -> None:
        self._replan_period = float(replan_period)
        self._last_replan_ut = -1e9
        self._last_solve_s = 0.15

    @property
    def last_replan_ut(self) -> float:
        return self._last_replan_ut

    @property
    def last_solve_s(self) -> float:
        return self._last_solve_s

    def reset(self, now_ut: float = -1e9) -> None:
        self._last_replan_ut = float(now_ut)

    def reset_full(self, now_ut: float) -> None:
        self._last_replan_ut = float(now_ut)
        self._last_solve_s = 0.15

    def record_solve_time_ms(self, solve_time_ms: float) -> None:
        self._last_solve_s = min(max(solve_time_ms / 1000.0, 0.10), 0.50)

    def mark_replanned(self, now_ut: float) -> None:
        self._last_replan_ut = float(now_ut)

    def accept_plan(
        self, active_plan: Plan | None, cand: Plan | None, now_ut: float
    ) -> Plan | None:
        """Accept *cand* when it is strictly newer and has a sane remaining duration."""
        if cand is None:
            return active_plan
        if active_plan is None:
            return cand
        if cand.t0_ut <= active_plan.t0_ut:
            return active_plan
        rem = active_plan.duration - max(now_ut - active_plan.t0_ut, 0.0)
        if rem <= 0.5 or cand.duration <= max(rem * 1.6 + 3.0, 10.0):
            return cand
        return active_plan

    def should_replan(
        self,
        active_plan: Plan | None,
        state: FlightState,
        target: TerminalTarget,
        now_ut: float,
        *,
        replan_min_tgo: float,
        min_freeze_radius: float,
        use_warm_start: bool = True,
    ) -> bool:
        """Return whether a new background solve should be triggered at *now_ut*."""
        if now_ut - self._last_replan_ut < self._replan_period:
            return False
        if use_warm_start and active_plan is not None:
            rem = active_plan.duration - max(now_ut - active_plan.t0_ut, 0.0)
            pos = np.asarray(state.position, dtype=float)
            speed = float(np.linalg.norm(np.asarray(state.velocity, dtype=float)))
            dist_to_target = float(
                np.linalg.norm(pos - np.asarray(target.position, dtype=float))
            )
            freeze_radius = max(float(min_freeze_radius), speed * float(replan_min_tgo) * 1.5)
            if 0.0 < rem < float(replan_min_tgo) and dist_to_target <= freeze_radius:
                return False
        return True
