"""Unit tests for KSP hardware inspection helpers and AsyncDebugDrawer."""

from __future__ import annotations

import time
from types import SimpleNamespace

import numpy as np
import pytest

from recovery.ksp import AsyncDebugDrawer, BodyInfo, ConnectionManager
from recovery.types import FlightState, Quaternion, Situation, Vector3
from tests.fakes import FakeClient, FakeVessel


def _make_snap(*, available_thrust: float, isp: float = 300.0) -> FlightState:
    return FlightState(
        ut=10.0,
        met=10.0,
        position=Vector3(0.0, 0.0, 10.0),
        velocity=Vector3(0.0, 0.0, 0.0),
        velocity_surface=Vector3(0.0, 0.0, 0.0),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=10.0,
        surface_altitude=6.0,
        mass=20000.0,
        dry_mass=5000.0,
        thrust=0.0,
        available_thrust=available_thrust,
        max_thrust=available_thrust,
        max_vacuum_thrust=available_thrust,
        specific_impulse=isp,
        max_acceleration=available_thrust / 20000.0,
        throttle=0.0,
        situation=Situation.PRE_LAUNCH,
        loaded=True,
        packed=False,
        landed=True,
        atmosphere_density=1.225,
        atmosphere_depth=70000.0,
        frame=None,
    )


def _connect(monkeypatch: pytest.MonkeyPatch, vessel: FakeVessel) -> FakeClient:
    client = FakeClient([vessel])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    monkeypatch.setattr("recovery.ksp.debug.krpc.connect", lambda **kw: client)
    return client


def test_vessel_metadata_and_sampling(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="VTVL")
    eng_part = SimpleNamespace(
        position=lambda frame: (0.0, -5.0, 0.0),
        bounding_box=lambda frame: ((-1.0, -5.0, -1.0), (1.0, 6.0, 1.0)),
    )
    gimbal_eng = SimpleNamespace(
        active=False,
        has_fuel=True,
        available_thrust=100000.0,
        max_thrust=100000.0,
        gimballed=True,
        gimbal_range=5.0,
        part=eng_part,
    )
    vessel.parts.engines = [gimbal_eng]  # type: ignore[list-item]
    vessel.parts.all = [eng_part]  # type: ignore[attr-defined]
    flight = vessel.flight(vessel.surface_reference_frame)
    flight.latitude = -0.09  # type: ignore[attr-defined]
    flight.longitude = -74.5  # type: ignore[attr-defined]
    vessel.flight = lambda frame: flight  # type: ignore[method-assign]

    _connect(monkeypatch, vessel)
    with ConnectionManager() as km:
        b = km.add_booster("vtvl", "VTVL")
        info = b.body_info()
        assert info == BodyInfo(name="Kerbin", equatorial_radius=600000.0, atmosphere_depth=70000.0)
        assert b.surface_coordinates() == pytest.approx((-0.09, -74.5))
        assert b.part_count() == 1
        assert b.sample_vessel_length(6.0) == pytest.approx(12.0)
        torque = b.sample_powered_pitch_torque()
        assert torque is not None and torque > 40000.0

        b.snapshot = lambda: _make_snap(available_thrust=100000.0)  # type: ignore[method-assign]
        armed = b.arm_engines(timeout=1.0)
        assert gimbal_eng.active is True
        assert armed.available_thrust == pytest.approx(100000.0)


def test_async_debug_drawer_draws_and_stops(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="VTVL")
    client = _connect(monkeypatch, vessel)
    with ConnectionManager() as km:
        b = km.add_booster("vtvl", "VTVL")
        km.register_target("vtvl", lon=-74.5, lat=-0.1)
        km.enable_debug()
        with AsyncDebugDrawer(b.debug, max_plan_points=4) as drawer:
            drawer.submit_plan(np.array([[0.0, 0.0, float(k)] for k in range(10)]))
            drawer.submit_trail((0.0, 0.0, 0.0))
            drawer.submit_trail((1.0, 0.0, 1.0))
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and len(client.drawing.polylines) < 2:
                time.sleep(0.01)
        # 3 frame axis lines (add_axes) + 2 polylines (plan + trail).
        assert client.drawing.axes_calls == 1
        assert len(client.drawing.lines) == 3
        assert len(client.drawing.polylines) == 2
        assert len(client.drawing.polylines[0].vertices) == 4
        assert len(client.drawing.polylines[1].vertices) == 2
