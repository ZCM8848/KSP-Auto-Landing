"""Streamed telemetry with coherent, event-driven snapshot publishing (kRPC >= 0.9.0).

Uses a single compiled nested-tuple stream evaluated atomically in one Unity
tick and woken via ``client.wait_for_stream_update()``.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Any

from ..types import FlightState, Quaternion, Situation, TorquePair, Vector3

logger = logging.getLogger(__name__)


def _torque_pair(value: Any) -> TorquePair:
    return TorquePair(
        Vector3(float(value[0][0]), float(value[0][1]), float(value[0][2])),
        Vector3(float(value[1][0]), float(value[1][1]), float(value[1][2])),
    )


def _vec3(value: Any) -> Vector3:
    return Vector3(float(value[0]), float(value[1]), float(value[2]))


def _quat(value: Any) -> Quaternion:
    return Quaternion(float(value[0]), float(value[1]), float(value[2]), float(value[3]))


@dataclass(frozen=True, slots=True)
class _CompiledTelemetrySpec:
    expression: Any
    atmosphere_depth: float


def _compile_telemetry_stream(client: Any, vessel: Any, frame: Any) -> _CompiledTelemetrySpec:
    """Compile all 28 dynamic ``FlightState`` fields into a nested tuple.

    kRPC 0.9.0 limits each flat tuple to 7 elements, so fields are grouped into
    5 inner tuples (sizes 7, 6, 7, 3, 5) evaluated atomically in one Unity tick.
    ``atmosphere_depth`` is static per celestial body and sampled once here.
    """
    space_center = client.space_center
    surface = vessel.surface_reference_frame
    vframe = vessel.reference_frame
    flight = vessel.flight(surface)
    control = vessel.control
    atmosphere_depth = float(vessel.orbit.body.atmosphere_depth)

    def _read_telemetry() -> Any:
        return (
            (
                space_center.ut,
                vessel.met,
                vessel.mass,
                vessel.dry_mass,
                control.throttle,
                vessel.situation,
                vessel.loaded,
            ),
            (
                vessel.position(frame),
                vessel.velocity(frame),
                vessel.velocity(surface),
                vessel.rotation(frame),
                vessel.angular_velocity(frame),
                vessel.direction(frame),
            ),
            (
                space_center.transform_direction((0.0, 0.0, 1.0), vframe, frame),
                flight.mean_altitude,
                flight.surface_altitude,
                flight.atmosphere_density,
                vessel.thrust,
                vessel.available_thrust,
                vessel.max_thrust,
            ),
            (
                vessel.max_vacuum_thrust,
                vessel.specific_impulse,
                vessel.packed,
            ),
            (
                vessel.moment_of_inertia,
                vessel.available_reaction_wheel_torque,
                vessel.available_rcs_torque,
                vessel.available_engine_torque,
                vessel.available_control_surface_torque,
            ),
        )

    expr = client.compile(_read_telemetry)
    return _CompiledTelemetrySpec(expression=expr, atmosphere_depth=atmosphere_depth)


class Telemetry:
    """Single compiled-stream telemetry aggregator for one vessel (kRPC >= 0.9.0)."""

    def __init__(
        self,
        *,
        client: Any,
        vessel: Any,
        frame: Any,
        telemetry_hz: float = 20.0,
    ) -> None:
        self._client = client
        self._vessel = vessel
        self._frame = frame
        self._telemetry_hz = float(telemetry_hz)
        self._telemetry_interval = 1.0 / self._telemetry_hz
        self._stream: Any = None
        self._atmosphere_depth = 0.0
        self._snapshot: FlightState | None = None
        self._error: BaseException | None = None
        self._lock = threading.Lock()
        self._snapshot_cond = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def last_error(self) -> BaseException | None:
        """The fatal stream/thread error, or ``None`` while healthy."""
        with self._lock:
            return self._error

    def start(self) -> None:
        """Register the compiled telemetry stream and launch the updater thread."""
        self._register_stream()
        self._thread = threading.Thread(target=self._run, name="telemetry", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Signal the background thread to exit, join it, and remove the stream."""
        self._stop.set()
        with self._snapshot_cond:
            self._snapshot_cond.notify_all()
        stream_cond = self._client.stream_update_condition
        if stream_cond.acquire(blocking=False):
            try:
                stream_cond.notify_all()
            finally:
                stream_cond.release()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
            self._thread = None
            if thread.is_alive():
                return
        stream = self._stream
        self._stream = None
        if stream is not None:
            try:
                stream.remove()
            except Exception:
                logger.warning(
                    "failed to remove telemetry stream during stop",
                    exc_info=True,
                )

    def get(self) -> FlightState | None:
        """Return the latest snapshot, or ``None`` before the first frame."""
        with self._lock:
            return self._snapshot

    def wait_for_snapshot(
        self,
        *,
        after_ut: float | None = None,
        timeout: float | None = None,
    ) -> FlightState | None:
        """Block until a snapshot newer than *after_ut* arrives, error, or stop."""
        deadline = None if timeout is None else time.monotonic() + max(float(timeout), 0.0)
        with self._snapshot_cond:
            while True:
                snap = self._snapshot
                if snap is not None and (after_ut is None or float(snap.ut) > after_ut):
                    return snap
                if self._error is not None or self._stop.is_set():
                    return snap
                if deadline is None:
                    self._snapshot_cond.wait()
                    continue
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return snap
                self._snapshot_cond.wait(timeout=rem)

    def _register_stream(self) -> None:
        spec = _compile_telemetry_stream(self._client, self._vessel, self._frame)
        stream = self._client.add_stream(spec.expression)
        stream.rate = self._telemetry_hz
        self._stream = stream
        self._atmosphere_depth = spec.atmosphere_depth

    def _run(self) -> None:
        stream_cond = self._client.stream_update_condition
        wait_fn = self._client.wait_for_stream_update
        wait_timeout = min(max(self._telemetry_interval * 2.0, 0.05), 0.25)
        while not self._stop.is_set():
            try:
                snapshot = self._build_snapshot()
            except Exception as exc:  # noqa: BLE001 - surface the failure
                with self._snapshot_cond:
                    self._error = exc
                    self._stop.set()
                    self._snapshot_cond.notify_all()
                logger.error(
                    "telemetry thread terminating after build failure: %s",
                    exc,
                    exc_info=True,
                )
                return
            if snapshot is not None:
                with self._snapshot_cond:
                    self._snapshot = snapshot
                    self._snapshot_cond.notify_all()
            if self._stop.is_set():
                return
            with stream_cond:
                if self._stop.is_set():
                    return
                wait_fn(timeout=wait_timeout)

    def _build_snapshot(self) -> FlightState | None:
        raw = self._stream()
        if raw is None:
            return None
        g0, g1, g2, g3, g4 = raw
        ut, met, mass, dry_mass, throttle, situation, loaded = g0
        position, velocity, velocity_surface, rotation, angular_velocity, direction = g1
        (
            bottom_axis,
            altitude,
            surface_altitude,
            atmosphere_density,
            thrust,
            available_thrust,
            max_thrust,
        ) = g2
        max_vacuum_thrust, specific_impulse, packed = g3
        moment_of_inertia, rw_torque, rcs_torque, engine_torque, aero_torque = g4

        parsed_situation = Situation.from_krpc(situation)
        mass_f = float(mass)
        max_thrust_f = float(max_thrust)
        return FlightState(
            ut=float(ut),
            met=float(met),
            position=_vec3(position),
            velocity=_vec3(velocity),
            velocity_surface=_vec3(velocity_surface),
            rotation=_quat(rotation),
            angular_velocity=_vec3(angular_velocity),
            direction=_vec3(direction),
            bottom_axis=_vec3(bottom_axis),
            available_reaction_wheel_torque=_torque_pair(rw_torque),
            available_rcs_torque=_torque_pair(rcs_torque),
            available_engine_torque=_torque_pair(engine_torque),
            available_control_surface_torque=_torque_pair(aero_torque),
            moment_of_inertia=_vec3(moment_of_inertia),
            altitude=float(altitude),
            surface_altitude=float(surface_altitude),
            mass=mass_f,
            dry_mass=float(dry_mass),
            thrust=float(thrust),
            available_thrust=float(available_thrust),
            max_thrust=max_thrust_f,
            max_vacuum_thrust=float(max_vacuum_thrust),
            specific_impulse=float(specific_impulse),
            max_acceleration=max_thrust_f / mass_f if mass_f > 0.0 else 0.0,
            throttle=float(throttle),
            situation=parsed_situation,
            loaded=bool(loaded),
            packed=bool(packed),
            landed=parsed_situation in (Situation.LANDED, Situation.PRE_LAUNCH, Situation.SPLASHED),
            atmosphere_density=float(atmosphere_density),
            atmosphere_depth=self._atmosphere_depth,
            frame=self._frame,
        )
