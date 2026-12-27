"""Streamed telemetry with coherent, rate-limited snapshot publishing.

Uses a single kRPC 0.9.0 compiled nested-tuple stream with event-driven wakeup
when available, falling back cleanly to 29 rate-limited streams on kRPC 0.8.x.
Both paths share :func:`_assemble_flight_state` to keep snapshot construction
single-sourced.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from ..types import FlightState, Quaternion, Situation, TorquePair, Vector3
from ._compiled_controls import supports_compile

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


def _assemble_flight_state(
    *,
    ut: Any,
    met: Any,
    position: Any,
    velocity: Any,
    velocity_surface: Any,
    rotation: Any,
    angular_velocity: Any,
    direction: Any,
    bottom_axis: Any,
    rw_torque: Any,
    rcs_torque: Any,
    engine_torque: Any,
    aero_torque: Any,
    moment_of_inertia: Any,
    altitude: Any,
    surface_altitude: Any,
    mass: Any,
    dry_mass: Any,
    thrust: Any,
    available_thrust: Any,
    max_thrust: Any,
    max_vacuum_thrust: Any,
    specific_impulse: Any,
    throttle: Any,
    situation: Any,
    loaded: Any,
    packed: Any,
    atmosphere_density: Any,
    atmosphere_depth: float,
    frame: Any,
) -> FlightState:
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
        atmosphere_depth=float(atmosphere_depth),
        frame=frame,
    )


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
    """Stream-based telemetry aggregator for a single vessel."""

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
        self._streams: list[tuple[str, Any]] = []
        self._compiled_stream: Any = None
        self._compiled_mode = False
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
        """Register kRPC streams and launch the background updater thread."""
        self._register_streams()
        self._thread = threading.Thread(target=self._run, name="telemetry", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Signal the background thread to exit, join it, and remove all streams."""
        self._stop.set()
        with self._snapshot_cond:
            self._snapshot_cond.notify_all()
        if self._compiled_mode:
            stream_cond = getattr(self._client, "stream_update_condition", None)
            if stream_cond is not None and stream_cond.acquire(blocking=False):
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
        try:
            for name, stream in self._streams:
                try:
                    stream.remove()
                except Exception:
                    logger.warning(
                        "failed to remove telemetry stream %r during stop",
                        name,
                        exc_info=True,
                    )
        finally:
            self._streams.clear()
            self._compiled_stream = None
            self._compiled_mode = False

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

    def _register(self, name: str, func: Callable[..., Any], *args: Any) -> None:
        stream = self._client.add_stream(func, *args)
        stream.rate = self._telemetry_hz
        self._streams.append((name, stream))

    def _register_streams(self) -> None:
        if supports_compile(self._client):
            try:
                spec = _compile_telemetry_stream(self._client, self._vessel, self._frame)
                stream = self._client.add_stream(spec.expression)
                stream.rate = self._telemetry_hz
                self._compiled_stream = stream
                self._atmosphere_depth = spec.atmosphere_depth
                self._compiled_mode = True
                self._streams = [("telemetry", stream)]
                return
            except Exception as exc:  # noqa: BLE001 - fall back to kRPC 0.8.x streams
                logger.warning(
                    "Compiled telemetry stream failed; falling back to 29 streams: %s",
                    exc,
                )
        self._compiled_stream = None
        self._compiled_mode = False
        vessel = self._vessel
        space_center = self._client.space_center
        surface = vessel.surface_reference_frame
        flight = vessel.flight(surface)
        add = self._register

        add("ut", getattr, space_center, "ut")
        add("met", getattr, vessel, "met")
        add("position", vessel.position, self._frame)
        add("velocity", vessel.velocity, self._frame)
        add("velocity_surface", vessel.velocity, surface)
        add("rotation", vessel.rotation, self._frame)
        add("angular_velocity", vessel.angular_velocity, self._frame)
        add("direction", vessel.direction, self._frame)
        add(
            "bottom_axis",
            space_center.transform_direction,
            (0.0, 0.0, 1.0),
            vessel.reference_frame,
            self._frame,
        )
        add("altitude", getattr, flight, "mean_altitude")
        add("surface_altitude", getattr, flight, "surface_altitude")
        add("atmosphere_density", getattr, flight, "atmosphere_density")
        add("atmosphere_depth", getattr, vessel.orbit.body, "atmosphere_depth")
        add("mass", getattr, vessel, "mass")
        add("dry_mass", getattr, vessel, "dry_mass")
        add("thrust", getattr, vessel, "thrust")
        add("available_thrust", getattr, vessel, "available_thrust")
        add("max_thrust", getattr, vessel, "max_thrust")
        add("max_vacuum_thrust", getattr, vessel, "max_vacuum_thrust")
        add("specific_impulse", getattr, vessel, "specific_impulse")
        add("available_reaction_wheel_torque", getattr, vessel, "available_reaction_wheel_torque")
        add("available_rcs_torque", getattr, vessel, "available_rcs_torque")
        add("available_engine_torque", getattr, vessel, "available_engine_torque")
        add("available_control_surface_torque", getattr, vessel, "available_control_surface_torque")
        add("moment_of_inertia", getattr, vessel, "moment_of_inertia")
        add("throttle", getattr, vessel.control, "throttle")
        add("situation", getattr, vessel, "situation")
        add("loaded", getattr, vessel, "loaded")
        add("packed", getattr, vessel, "packed")

    def _run(self) -> None:
        stream_cond = getattr(self._client, "stream_update_condition", None)
        wait_fn = getattr(self._client, "wait_for_stream_update", None)
        use_event_wait = self._compiled_mode and stream_cond is not None and callable(wait_fn)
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
            if use_event_wait and stream_cond is not None and callable(wait_fn):
                with stream_cond:
                    if self._stop.is_set():
                        return
                    wait_fn(timeout=wait_timeout)
            else:
                time.sleep(self._telemetry_interval)

    def _build_snapshot(self) -> FlightState | None:
        if self._compiled_mode:
            raw = self._compiled_stream()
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
            atmosphere_depth = self._atmosphere_depth
        else:
            values = {name: stream() for name, stream in self._streams}
            ut = values["ut"]
            met = values["met"]
            position = values["position"]
            velocity = values["velocity"]
            velocity_surface = values["velocity_surface"]
            rotation = values["rotation"]
            angular_velocity = values["angular_velocity"]
            direction = values["direction"]
            bottom_axis = values["bottom_axis"]
            rw_torque = values["available_reaction_wheel_torque"]
            rcs_torque = values["available_rcs_torque"]
            engine_torque = values["available_engine_torque"]
            aero_torque = values["available_control_surface_torque"]
            moment_of_inertia = values["moment_of_inertia"]
            altitude = values["altitude"]
            surface_altitude = values["surface_altitude"]
            mass = values["mass"]
            dry_mass = values["dry_mass"]
            thrust = values["thrust"]
            available_thrust = values["available_thrust"]
            max_thrust = values["max_thrust"]
            max_vacuum_thrust = values["max_vacuum_thrust"]
            specific_impulse = values["specific_impulse"]
            throttle = values["throttle"]
            situation = values["situation"]
            loaded = values["loaded"]
            packed = values["packed"]
            atmosphere_density = values["atmosphere_density"]
            atmosphere_depth = float(values["atmosphere_depth"])
        return _assemble_flight_state(
            ut=ut,
            met=met,
            position=position,
            velocity=velocity,
            velocity_surface=velocity_surface,
            rotation=rotation,
            angular_velocity=angular_velocity,
            direction=direction,
            bottom_axis=bottom_axis,
            rw_torque=rw_torque,
            rcs_torque=rcs_torque,
            engine_torque=engine_torque,
            aero_torque=aero_torque,
            moment_of_inertia=moment_of_inertia,
            altitude=altitude,
            surface_altitude=surface_altitude,
            mass=mass,
            dry_mass=dry_mass,
            thrust=thrust,
            available_thrust=available_thrust,
            max_thrust=max_thrust,
            max_vacuum_thrust=max_vacuum_thrust,
            specific_impulse=specific_impulse,
            throttle=throttle,
            situation=situation,
            loaded=loaded,
            packed=packed,
            atmosphere_density=atmosphere_density,
            atmosphere_depth=atmosphere_depth,
            frame=self._frame,
        )
