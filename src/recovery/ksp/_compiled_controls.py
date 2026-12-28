"""kRPC >= 0.9.0 server-side compiled atomic control helpers.

All compiled ``def`` functions live in this real Python module so
``inspect.findsource`` inside ``krpc.functioncompiler`` always succeeds.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

Vec3 = tuple[float, float, float]


class CompiledControlBundle:
    """Compiled atomic server-side control helpers for one vessel (kRPC >= 0.9.0).

    Call :meth:`warmup` during connection startup to precompile all expressions
    before liftoff and avoid mid-flight compilation spikes.  Individual ``run_*``
    methods also lazily compile if called before :meth:`warmup`.
    """

    def __init__(self, client: Any, control: Any, auto_pilot: Any) -> None:
        self._client = client
        self._control = control
        self._auto_pilot = auto_pilot
        self._expr_thr_dir: Any = None
        self._expr_thr_att: Any = None
        self._expr_att: Any = None
        self._expr_cut: Any = None

    def _ensure_expr(self, attr: str, factory: Callable[[], Any]) -> Any:
        expr = getattr(self, attr)
        if expr is not None:
            return expr
        expr = factory()
        setattr(self, attr, expr)
        return expr

    def _compile_thr_dir(self) -> Any:
        control = self._control
        auto_pilot = self._auto_pilot

        def _set_throttle_and_direction(
            throttle: float, direction: tuple[float, float, float]
        ) -> None:
            control.throttle = throttle
            auto_pilot.target_direction = direction

        return self._client.compile(_set_throttle_and_direction)

    def _compile_thr_att(self) -> Any:
        control = self._control
        auto_pilot = self._auto_pilot

        def _set_throttle_and_attitude(
            throttle: float,
            direction: tuple[float, float, float],
            up: tuple[float, float, float],
            roll: float,
            engage: bool,
        ) -> None:
            control.throttle = throttle
            auto_pilot.set_direction_and_up(direction, up, roll)
            if engage:
                auto_pilot.engaged = True

        return self._client.compile(_set_throttle_and_attitude)

    def _compile_att(self) -> Any:
        auto_pilot = self._auto_pilot

        def _set_attitude(
            direction: tuple[float, float, float],
            up: tuple[float, float, float],
            roll: float,
            engage: bool,
        ) -> None:
            auto_pilot.set_direction_and_up(direction, up, roll)
            if engage:
                auto_pilot.engaged = True

        return self._client.compile(_set_attitude)

    def _compile_cut(self) -> Any:
        control = self._control
        auto_pilot = self._auto_pilot

        def _cut_thrust() -> None:
            control.throttle = 0.0
            control.pitch = 0.0
            control.yaw = 0.0
            control.roll = 0.0
            auto_pilot.engaged = False

        return self._client.compile(_cut_thrust)

    def warmup(self) -> None:
        """Eagerly compile all control expressions (idempotent)."""
        self._ensure_expr("_expr_thr_dir", self._compile_thr_dir)
        self._ensure_expr("_expr_cut", self._compile_cut)
        self._ensure_expr("_expr_thr_att", self._compile_thr_att)
        self._ensure_expr("_expr_att", self._compile_att)

    def run_throttle_and_direction(self, throttle: float, direction: Vec3) -> None:
        """Atomically write throttle and target direction in one Unity tick."""
        expr = self._ensure_expr("_expr_thr_dir", self._compile_thr_dir)
        self._client.run(expr, float(throttle), direction)

    def run_throttle_and_attitude(
        self,
        throttle: float,
        direction: Vec3,
        up: Vec3,
        roll: float,
        engage: bool,
    ) -> None:
        """Atomically write throttle, direction, up, roll, and optional engage."""
        expr = self._ensure_expr("_expr_thr_att", self._compile_thr_att)
        self._client.run(expr, float(throttle), direction, up, float(roll), bool(engage))

    def run_attitude(
        self,
        direction: Vec3,
        up: Vec3,
        roll: float,
        engage: bool,
    ) -> None:
        """Atomically write direction, up, roll, and optional engage."""
        expr = self._ensure_expr("_expr_att", self._compile_att)
        self._client.run(expr, direction, up, float(roll), bool(engage))

    def run_cut_thrust(self) -> None:
        """Atomically zero throttle/sticks and disengage autopilot."""
        expr = self._ensure_expr("_expr_cut", self._compile_cut)
        self._client.run(expr)
