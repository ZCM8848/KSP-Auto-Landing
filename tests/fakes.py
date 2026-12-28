"""Minimal kRPC client fakes for unit tests (no live server required)."""

from __future__ import annotations

import threading
from collections.abc import Callable
from types import SimpleNamespace
from typing import Any

Vector = tuple[float, float, float]


class FakeAutoPilot:
    def __init__(self) -> None:
        self.engaged = False
        self.reference_frame: Any = None
        self.target_direction: Vector | None = None
        self.up_reference: Vector | None = None
        self.target_roll: float | None = None
        self.target_smoothing_time = 0.0
        self.pitch_yaw_attenuation_angle = 1.0

    def set_direction_and_up(self, direction: Vector, up: Vector, roll: float = 0.0) -> None:
        self.target_direction = direction
        self.up_reference = up
        self.target_roll = roll

    def reset(self) -> None:
        self.engaged = False
        self.reference_frame = None


class FakeControl:
    def __init__(self) -> None:
        self.throttle = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.roll = 0.0
        self.sas = False
        self.rcs = False
        self.legs = False
        self.gear = False
        self.lights = False
        self.brakes = False
        self.abort = False
        self.stage_calls = 0

    def activate_next_stage(self) -> list[Any]:
        self.stage_calls += 1
        return []

    def set_action_group(self, group: int, state: bool) -> None:
        self._group = (group, state)

    def get_action_group(self, group: int) -> bool:
        return bool(getattr(self, "_group", (group, False))[1])

    def toggle_action_group(self, group: int) -> None:
        self._group = (group, not self.get_action_group(group))


class FakeEngine:
    def __init__(self, thrust: float, isp: float, *, active: bool = True) -> None:
        self.thrust = thrust
        self.specific_impulse = isp
        self.active = active


class FakeParts:
    def __init__(self, engines: list[FakeEngine]) -> None:
        self.engines = engines


class FakeFlight:
    mean_altitude = 5000.0
    surface_altitude = 300.0
    atmosphere_density = 0.1


class FakeBody:
    def __init__(
        self,
        *,
        name: str = "Kerbin",
        equatorial_radius: float = 600000.0,
        bedrock: float = -100.0,
        surface: float = 50.0,
    ) -> None:
        self.name = name
        self.equatorial_radius = equatorial_radius
        self.reference_frame = object()
        self.rotational_speed = 1.16e-5
        self.gravitational_parameter = 3.5316e12
        self.surface_gravity = 9.81
        self.atmosphere_depth = 70000.0
        self._bedrock = bedrock
        self._surface = surface

    def bedrock_height(self, lat: float, lon: float) -> float:
        return self._bedrock

    def surface_height(self, lat: float, lon: float) -> float:
        return self._surface

    def direction(self, frame: Any) -> Vector:
        del frame
        return (0.0, 0.0, 1.0)

    def position(self, frame: Any) -> Vector:
        del frame
        return (0.0, 0.0, -self.equatorial_radius)

    def density_at(self, altitude: float) -> float:
        del altitude
        return 1.225


class FakeOrbit:
    def __init__(self, body: FakeBody) -> None:
        self.body = body


class FakeVessel:
    def __init__(self, name: str = "Booster 1", *, engines: list[FakeEngine] | None = None) -> None:
        self.name = name
        self.mass = 30000.0
        self.dry_mass = 10000.0
        self.thrust = 100000.0
        self.available_thrust = 300000.0
        self.max_thrust = 400000.0
        self.max_vacuum_thrust = 450000.0
        self.specific_impulse = 300.0
        self.met = 100.0
        self.loaded = True
        self.packed = False
        self.physics_range = 0.0
        self.surface_reference_frame = object()
        self.orbital_reference_frame = object()
        self.reference_frame = object()
        self.control = FakeControl()
        self.auto_pilot = FakeAutoPilot()
        self.parts = FakeParts(engines if engines is not None else [FakeEngine(100000.0, 300.0)])
        self.orbit = FakeOrbit(FakeBody())
        self.situation = SimpleNamespace(name="flying")
        self.available_reaction_wheel_torque = ((1000.0, 800.0, 500.0), (1000.0, 800.0, 500.0))
        self.available_rcs_torque = ((500.0, 400.0, 300.0), (500.0, 400.0, 300.0))
        self.available_engine_torque = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        self.available_control_surface_torque = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        self.moment_of_inertia = (1000.0, 1000.0, 1000.0)

    def position(self, frame: Any) -> Vector:
        return (10.0, 20.0, 30.0)

    def velocity(self, frame: Any) -> Vector:
        return (1.0, 2.0, 3.0)

    def direction(self, frame: Any) -> Vector:
        return (0.0, 1.0, 0.0)

    def rotation(self, frame: Any) -> tuple[float, float, float, float]:
        return (0.0, 0.0, 0.0, 1.0)

    def angular_velocity(self, frame: Any) -> Vector:
        return (0.1, -0.2, 0.05)

    def flight(self, frame: Any) -> FakeFlight:
        return FakeFlight()


class FakeReferenceFrame:
    calls: list[tuple[Vector, tuple[float, float, float, float]]] = []

    @classmethod
    def create_relative(
        cls,
        reference_frame: Any,
        position: Vector = (0.0, 0.0, 0.0),
        rotation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
        velocity: Vector = (0.0, 0.0, 0.0),
        angular_velocity: Vector = (0.0, 0.0, 0.0),
    ) -> str:
        cls.calls.append((position, rotation))
        return f"frame-{len(cls.calls)}"


class FakeSpaceCenter:
    def __init__(self, vessels: list[FakeVessel], *, ut: float = 1000.0) -> None:
        self.vessels = vessels
        self.ut = ut
        self.ReferenceFrame = FakeReferenceFrame
        self.bodies: dict[str, FakeBody] = {}
        for vessel in vessels:
            body = vessel.orbit.body
            self.bodies[body.name] = body

    def transform_direction(self, direction: Vector, from_: Any, to: Any) -> Vector:
        return direction


class FakeStream:
    def __init__(self, getter: Callable[[], Any]) -> None:
        self._getter = getter
        self.rate = 0.0
        self.removed = False

    def remove(self) -> None:
        self.removed = True

    def __call__(self) -> Any:
        return self._getter()


class FakeLine:
    def __init__(self, start: Vector, end: Vector, frame: Any) -> None:
        self.start = start
        self.end = end
        self.frame = frame
        self.visible = True
        self.color: Vector = (1.0, 1.0, 1.0)
        self.thickness = 0.1
        self.removed = False

    def remove(self) -> None:
        self.removed = True


class FakePolyline:
    def __init__(self, vertices: list[Vector], frame: Any) -> None:
        self._vertices = list(vertices)
        self.frame = frame
        self.visible = True
        self.color: Vector = (1.0, 1.0, 1.0)
        self.thickness = 0.1
        self.removed = False
        self.vertex_updates = 0

    @property
    def vertices(self) -> list[Vector]:
        return self._vertices

    @vertices.setter
    def vertices(self, value: list[Vector]) -> None:
        self._vertices = list(value)
        self.vertex_updates += 1

    def remove(self) -> None:
        self.removed = True


class FakeDrawing:
    def __init__(self) -> None:
        self.lines: list[FakeLine] = []
        self.polylines: list[FakePolyline] = []
        self.axes_calls = 0

    def add_line(self, start: Vector, end: Vector, frame: Any, *, visible: bool = True) -> FakeLine:
        line = FakeLine(start, end, frame)
        line.visible = visible
        self.lines.append(line)
        return line

    def add_direction(
        self, direction: Vector, frame: Any, *, length: float = 10.0, visible: bool = True
    ) -> FakeLine:
        line = FakeLine((0.0, 0.0, 0.0), direction, frame)
        line.visible = visible
        self.lines.append(line)
        return line

    def add_axes(self, frame: Any, *, length: float = 10.0) -> list[FakeLine]:
        self.axes_calls += 1
        specs: tuple[tuple[Vector, Vector], ...] = (
            ((length, 0.0, 0.0), (1.0, 0.0, 0.0)),
            ((0.0, length, 0.0), (0.0, 1.0, 0.0)),
            ((0.0, 0.0, length), (0.0, 0.0, 1.0)),
        )
        created: list[FakeLine] = []
        for end, color in specs:
            line = FakeLine((0.0, 0.0, 0.0), end, frame)
            line.color = color
            created.append(line)
        self.lines.extend(created)
        return created

    def add_polyline(
        self, vertices: list[Vector], frame: Any, *, visible: bool = True
    ) -> FakePolyline:
        poly = FakePolyline(vertices, frame)
        poly.visible = visible
        self.polylines.append(poly)
        return poly


class FakeClient:
    def __init__(self, vessels: list[FakeVessel], *, ut: float = 1000.0) -> None:
        self.space_center = FakeSpaceCenter(vessels, ut=ut)
        self.drawing = FakeDrawing()
        self.stream_update_condition = threading.Condition()
        self.streams: list[FakeStream] = []
        self.compiled_funcs: list[str] = []
        self.run_calls: list[tuple[str, tuple[Any, ...]]] = []
        self.wait_calls = 0
        self.closed = False

    def compile(self, func: Callable[..., Any]) -> Callable[..., Any]:
        self.compiled_funcs.append(func.__name__)
        return func

    def run(self, expr: Callable[..., Any], *args: Any) -> Any:
        self.run_calls.append((expr.__name__, args))
        return expr(*args)

    def add_stream(self, func: Callable[..., Any], *args: Any) -> FakeStream:
        stream = FakeStream(lambda: func(*args))
        self.streams.append(stream)
        return stream

    def wait_for_stream_update(self, timeout: float | None = None) -> bool:
        self.wait_calls += 1
        wait_s = 0.01 if timeout is None else min(timeout, 0.01)
        return self.stream_update_condition.wait(timeout=wait_s)

    def close(self) -> None:
        self.closed = True
