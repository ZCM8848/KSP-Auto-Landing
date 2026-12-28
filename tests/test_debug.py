import time

import numpy as np
import pytest

from recovery.ksp import ConnectionManager
from recovery.ksp.debug import AsyncDebugDrawer
from tests.fakes import FakeClient, FakeVessel


def _connect(monkeypatch: pytest.MonkeyPatch, *vessels: FakeVessel) -> FakeClient:
    client = FakeClient(list(vessels))
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    monkeypatch.setattr("recovery.ksp.debug.krpc.connect", lambda **kw: client)
    return client


def test_debug_requires_enable(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    km = ConnectionManager()
    km.add_booster("b1", "Booster 1")
    with pytest.raises(RuntimeError):
        _ = km.vessel("b1").debug
    km.close()
    assert client.closed is True


def test_reference_frame_axes(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.473, lat=-0.185)
        km.enable_debug()
        marker = km.vessel("b1").debug.reference_frame(frame_name="target", length=10.0)
        assert client.drawing.axes_calls == 1
        assert len(client.drawing.lines) == 3
        colors = {line.color for line in client.drawing.lines}
        assert colors == {(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)}
        marker.clear()
        assert all(line.removed for line in client.drawing.lines)


def test_trajectory_create_update_clear(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.473, lat=-0.185)
        km.enable_debug()
        proxy = booster.debug
        traj = proxy.trajectory([(0, 0, 0), (1, 1, 1), (2, 2, 2), (3, 3, 3)], name="predicted")
        assert traj is not None
        assert len(client.drawing.polylines) == 1
        poly = client.drawing.polylines[0]
        proxy.trajectory([(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)], name="predicted")
        assert len(client.drawing.polylines) == 1
        assert poly.vertex_updates == 1
        assert proxy.get_trajectory("predicted") is traj
        assert proxy.trajectories == {"predicted": traj}
        # Changing waypoint count updates the single polyline in place.
        proxy.trajectory([(0, 0, 0), (5, 5, 5)], name="predicted")
        assert len(client.drawing.polylines) == 1
        assert poly.vertex_updates == 2
        assert poly.vertices == [(0.0, 0.0, 0.0), (5.0, 5.0, 5.0)]
        proxy.clear("predicted")
        assert poly.removed is True
        assert proxy.get_trajectory("predicted") is None


def test_trajectory_numpy_input(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.473, lat=-0.185)
        km.enable_debug()
        points = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        booster.debug.trajectory(points, name="t")
        assert len(client.drawing.polylines) == 1
        assert client.drawing.polylines[0].vertices == [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
        ]


def test_direction_and_line(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.473, lat=-0.185)
        km.enable_debug()
        direction = booster.debug.direction((0.0, -1.0, 0.0), length=30.0, color=(1.0, 0.5, 0.0))
        line = booster.debug.line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), color=(0.0, 0.0, 1.0))
        assert len(client.drawing.lines) == 2
        assert client.drawing.lines[0].color == (1.0, 0.5, 0.0)
        direction.remove()
        line.visible = False
        assert client.drawing.lines[1].visible is False
        assert client.drawing.lines[0].removed is True


def test_clear_all(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.473, lat=-0.185)
        km.enable_debug()
        proxy = booster.debug
        proxy.reference_frame()
        proxy.trajectory([(0, 0, 0), (1, 1, 1), (2, 2, 2)], name="t")
        proxy.clear_all()
        assert all(line.removed for line in client.drawing.lines)
        assert all(poly.removed for poly in client.drawing.polylines)
        assert proxy.trajectories == {}


def test_unknown_frame(monkeypatch: pytest.MonkeyPatch) -> None:
    _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.enable_debug()
        with pytest.raises(KeyError):
            booster.debug.reference_frame(frame_name="bogus")


def test_get_trajectory_missing_returns_none(monkeypatch: pytest.MonkeyPatch) -> None:
    _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.enable_debug()
        assert booster.debug.get_trajectory("missing") is None


def test_target_required_before_draw(monkeypatch: pytest.MonkeyPatch) -> None:
    _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.enable_debug()
        with pytest.raises(RuntimeError):
            booster.debug.reference_frame(frame_name="target")


def test_vessel_surface_orbital_frames(monkeypatch: pytest.MonkeyPatch) -> None:
    vessel = FakeVessel(name="Booster 1")
    client = _connect(monkeypatch, vessel)
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.enable_debug()
        proxy = booster.debug
        for name in ("vessel", "surface", "orbital"):
            marker = proxy.reference_frame(frame_name=name, length=10.0)
            marker.clear()
        assert client.drawing.axes_calls == 3
        assert all(line.removed for line in client.drawing.lines)


def test_polyline_properties_and_async_debug_drawer(monkeypatch: pytest.MonkeyPatch) -> None:
    client = _connect(monkeypatch, FakeVessel(name="Booster 1"))
    with ConnectionManager() as km:
        booster = km.add_booster("b1", "Booster 1")
        km.register_target("b1", lon=-74.473, lat=-0.185)
        km.enable_debug()
        proxy = booster.debug

        traj = proxy.trajectory([(0, 0, 0), (1, 1, 1), (2, 2, 2)], name="plan")
        poly = client.drawing.polylines[0]
        traj.color = (1.0, 0.0, 0.0)
        traj.thickness = 0.5
        traj.visible = False
        assert poly.color == (1.0, 0.0, 0.0)
        assert poly.thickness == 0.5
        assert traj.visible is False
        proxy.clear("plan")
        assert poly.removed is True

        # AsyncDebugDrawer renders trail as one bounded polyline without add_line.
        with AsyncDebugDrawer(proxy, max_trail_points=4) as drawer:
            for k in range(8):
                drawer.submit_trail((float(k), 0.0, float(k)))
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and not client.drawing.polylines[1:]:
                time.sleep(0.01)
            time.sleep(0.05)
        assert client.drawing.axes_calls == 1
        assert len(client.drawing.polylines) == 2
        trail_poly = client.drawing.polylines[1]
        assert len(trail_poly.vertices) <= 4
        assert trail_poly.vertices[-1] == (7.0, 0.0, 7.0)
