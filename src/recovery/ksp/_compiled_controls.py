"""kRPC >= 0.9.0 server-side compiled atomic control helpers.

All compiled ``def`` functions live in this real Python module so
``inspect.findsource`` inside ``krpc.functioncompiler`` always succeeds.
Capability detection keeps kRPC 0.8.x servers and lightweight unit-test
fakes working cleanly through fallback paths.
"""

from __future__ import annotations

import logging
from typing import Any

logger = logging.getLogger(__name__)

Vec3 = tuple[float, float, float]


def supports_compile(client: Any) -> bool:
    """Return ``True`` when *client* exposes kRPC 0.9.0 ``compile`` and ``run``."""
    return (
        client is not None
        and callable(getattr(client, "compile", None))
        and callable(getattr(client, "run", None))
    )


class CompiledControlBundle:
    """Compiled atomic server-side control helpers for one vessel.

    Call :meth:`warmup` during connection startup to precompile all expressions
    before liftoff and avoid mid-flight compilation spikes.  Individual ``run_*``
    methods also lazily compile if called before :meth:`warmup`.  If compilation
    fails (e.g. kRPC 0.8.x without ``compile()``), the bundle logs once,
    disables itself, and returns ``False`` so callers fall back cleanly.
    """

    def __init__(self, client: Any, control: Any, auto_pilot: Any) -> None:
        self._client = client
        self._control = control
        self._auto_pilot = auto_pilot
        self._disabled = False
        self._has_set_direction_and_up = callable(
            getattr(auto_pilot, "set_direction_and_up", None)
        )
        self._expr_thr_dir: Any = None
        self._expr_thr_att: Any = None
        self._expr_att: Any = None
        self._expr_cut: Any = None

    @property
    def disabled(self) -> bool:
        return self._disabled

    def _disable(self, label: str, exc: Exception) -> None:
        if not self._disabled:
            logger.warning(
                "Compiled control RPC %r failed; falling back to sequential writes: %s",
                label,
                exc,
            )
            self._disabled = True

    def _ensure_expr(self, attr: str, label: str, factory: Any) -> Any:
        expr = getattr(self, attr)
        if expr is not None:
            return expr
        try:
            expr = factory()
        except Exception as exc:  # noqa: BLE001 - graceful fallback on kRPC 0.8.x
            self._disable(label, exc)
            return None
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

    def warmup(self) -> bool:
        """Eagerly compile all supported control expressions (idempotent)."""
        if self._disabled:
            return False
        if (
            self._ensure_expr(
                "_expr_thr_dir", "throttle_and_direction", self._compile_thr_dir
            )
            is None
        ):
            return False
        if self._ensure_expr("_expr_cut", "cut_thrust", self._compile_cut) is None:
            return False
        if self._has_set_direction_and_up:
            if (
                self._ensure_expr(
                    "_expr_thr_att", "throttle_and_attitude", self._compile_thr_att
                )
                is None
            ):
                return False
            if self._ensure_expr("_expr_att", "attitude", self._compile_att) is None:
                return False
        return True

    def run_throttle_and_direction(self, throttle: float, direction: Vec3) -> bool:
        """Atomically write throttle and target direction in one Unity tick."""
        if self._disabled:
            return False
        expr = self._ensure_expr("_expr_thr_dir", "throttle_and_direction", self._compile_thr_dir)
        if expr is None:
            return False
        self._client.run(expr, float(throttle), direction)
        return True

    def run_throttle_and_attitude(
        self,
        throttle: float,
        direction: Vec3,
        up: Vec3,
        roll: float,
        engage: bool,
    ) -> bool:
        """Atomically write throttle, direction, up, roll, and optional engage."""
        if self._disabled or not self._has_set_direction_and_up:
            return False
        expr = self._ensure_expr("_expr_thr_att", "throttle_and_attitude", self._compile_thr_att)
        if expr is None:
            return False
        self._client.run(expr, float(throttle), direction, up, float(roll), bool(engage))
        return True

    def run_attitude(
        self,
        direction: Vec3,
        up: Vec3,
        roll: float,
        engage: bool,
    ) -> bool:
        """Atomically write direction, up, roll, and optional engage."""
        if self._disabled or not self._has_set_direction_and_up:
            return False
        expr = self._ensure_expr("_expr_att", "attitude", self._compile_att)
        if expr is None:
            return False
        self._client.run(expr, direction, up, float(roll), bool(engage))
        return True

    def run_cut_thrust(self) -> bool:
        """Atomically zero throttle/sticks and disengage autopilot."""
        if self._disabled:
            return False
        expr = self._ensure_expr("_expr_cut", "cut_thrust", self._compile_cut)
        if expr is None:
            return False
        self._client.run(expr)
        return True
