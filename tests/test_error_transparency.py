"""Regression tests for error-transparency fixes.

Each test locks in a behaviour that was previously silent (``inf`` return,
bare ``except: pass``, ``BaseException`` swallow, NaN propagation, divide-by-
zero) and must now raise or log with an attributable cause.
"""

from __future__ import annotations

from typing import Any

import pytest

from recovery.control import ApproachingModel, AutoPilot
from recovery.control.local_attitude import max_acc_from_snapshot
from recovery.guidance import (
    ControlledPredictor,
    ControlSegment,
    RetrogradeNose,
    VirtualControl,
)
from recovery.ksp import ConnectionManager
from recovery.ksp.sampling import _beta_from_reference_force
from recovery.specs import BodySpec
from recovery.types import FlightState, Quaternion, Situation, TorquePair, Vector3
from tests.fakes import FakeClient, FakeVessel

# ---------------------------------------------------------------------------
# sampling.py: silent ``float("inf")`` -> descriptive ValueError
# ---------------------------------------------------------------------------


class _FakeBody:
    """Duck-typed stand-in exposing only what ``_beta_from_reference_force`` reads."""

    def __init__(self, *, center: tuple[float, float, float], density: float) -> None:
        self._center = center
        self._density = density
        self.equatorial_radius = 600_000.0

    def position(self, frame: Any) -> tuple[float, float, float]:
        del frame
        return self._center

    def density_at(self, altitude: float) -> float:
        del altitude
        return self._density


class _FakeFlight:
    def __init__(self, force: tuple[float, float, float]) -> None:
        self._force = force

    def simulate_aerodynamic_force_at(
        self, body: Any, pos: Any, vel: Any, quat: Any
    ) -> tuple[float, float, float]:
        del body, pos, vel, quat
        return self._force


def test_beta_raises_on_degenerate_frame() -> None:
    """Body centre at the origin makes 'up' undefined -> raise, not inf."""
    body = _FakeBody(center=(0.0, 0.0, 0.0), density=1.225)
    with pytest.raises(ValueError, match="degenerate"):
        _beta_from_reference_force(
            body, _FakeFlight((0.0, 0.0, 0.0)), object(),
            mass=1000.0, ref_altitude=1000.0, ref_speed=100.0,
        )


def test_beta_raises_on_no_atmosphere() -> None:
    """Near-vacuum at the reference altitude -> raise with the altitude, not inf."""
    body = _FakeBody(center=(0.0, 0.0, -600_000.0), density=1e-13)
    with pytest.raises(ValueError, match="near vacuum"):
        _beta_from_reference_force(
            body, _FakeFlight((0.0, 0.0, 0.0)), object(),
            mass=1000.0, ref_altitude=1000.0, ref_speed=100.0,
        )


def test_beta_raises_on_no_measurable_drag() -> None:
    """Zero simulated drag force -> raise with the ref state, not inf -> cd_area=0."""
    body = _FakeBody(center=(0.0, 0.0, -600_000.0), density=1.225)
    with pytest.raises(ValueError, match="drag force"):
        _beta_from_reference_force(
            body, _FakeFlight((0.0, 0.0, 0.0)), object(),
            mass=1000.0, ref_altitude=1000.0, ref_speed=100.0,
        )


# ---------------------------------------------------------------------------
# controlled.py: NaN/inf inputs must raise, not silently produce hit=False
# ---------------------------------------------------------------------------


def _predictor() -> ControlledPredictor:
    spec = BodySpec(
        mu=3.5316e12, omega=(0.0, 0.0, 0.0),
        body_center=(0.0, 0.0, -600_000.0),
        body_radius=600_000.0, surface_gravity=9.81,
    )
    return ControlledPredictor.from_body_spec(spec)


def _coast() -> VirtualControl:
    return VirtualControl(
        (ControlSegment.coast(nose=RetrogradeNose()),), dry_mass=1000.0,
    )


def test_predict_rejects_nan_position() -> None:
    with pytest.raises(ValueError, match="finite"):
        _predictor().predict(
            (float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0), 1000.0, _coast(),
        )


def test_predict_rejects_inf_velocity() -> None:
    with pytest.raises(ValueError, match="finite"):
        _predictor().predict(
            (0.0, 0.0, 1000.0), (0.0, float("inf"), 0.0), 1000.0, _coast(),
        )


def test_predict_rejects_nan_mass() -> None:
    with pytest.raises(ValueError, match="finite"):
        _predictor().predict(
            (0.0, 0.0, 1000.0), (0.0, 0.0, 0.0), float("nan"), _coast(),
        )


# ---------------------------------------------------------------------------
# local_attitude.py: zero moment-of-inertia must raise, not produce inf sticks
# ---------------------------------------------------------------------------


def _snapshot(*, moi: tuple[float, float, float]) -> FlightState:
    return FlightState(
        ut=0.0, met=0.0,
        position=Vector3(0.0, 0.0, 0.0),
        velocity=Vector3(0.0, 0.0, 0.0),
        velocity_surface=Vector3(0.0, 0.0, 0.0),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=0.0, surface_altitude=0.0,
        mass=1.0, dry_mass=1.0,
        thrust=0.0, available_thrust=0.0,
        max_thrust=0.0, max_vacuum_thrust=0.0,
        specific_impulse=0.0, max_acceleration=0.0, throttle=0.0,
        situation=Situation.FLYING, loaded=True, packed=False, landed=False,
        atmosphere_density=0.0, atmosphere_depth=0.0, frame=None,
        direction=Vector3(0.0, 1.0, 0.0),
        bottom_axis=Vector3(0.0, 0.0, 1.0),
        moment_of_inertia=Vector3(*moi),
        available_reaction_wheel_torque=TorquePair(
            Vector3(1.0, 1.0, 1.0), Vector3(1.0, 1.0, 1.0)),
        available_rcs_torque=TorquePair(
            Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0)),
        available_engine_torque=TorquePair(
            Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0)),
        available_control_surface_torque=TorquePair(
            Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0)),
    )


def test_max_acc_rejects_zero_moi() -> None:
    with pytest.raises(ValueError, match="strictly positive"):
        max_acc_from_snapshot(_snapshot(moi=(0.0, 1000.0, 1000.0)))


def test_max_acc_rejects_negative_moi() -> None:
    with pytest.raises(ValueError, match="strictly positive"):
        max_acc_from_snapshot(_snapshot(moi=(1000.0, -1.0, 1000.0)))


# ---------------------------------------------------------------------------
# auto_pilot.py / dynamics.py: non-positive settling_time / dt must raise
# ---------------------------------------------------------------------------


def test_auto_pilot_rejects_zero_settling_time() -> None:
    with pytest.raises(ValueError, match="settling_time must be positive"):
        AutoPilot(settling_time=0.0)


def test_auto_pilot_rejects_negative_settling_time() -> None:
    with pytest.raises(ValueError, match="settling_time must be positive"):
        AutoPilot(settling_time=-1.0)


def test_auto_pilot_update_config_rejects_zero_settling_time() -> None:
    ap = AutoPilot(settling_time=0.5)
    with pytest.raises(ValueError, match="settling_time must be positive"):
        ap.update_config(settling_time=0.0)


def test_approaching_model_rejects_non_positive_dt() -> None:
    model = ApproachingModel(k=-1e-3, b=0.0, max_acc=1.0, max_spd=1.0)
    with pytest.raises(ValueError, match="dt must be positive"):
        model.next_acc(1.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# manager.py: abort_all catches non-OSError exceptions too
# ---------------------------------------------------------------------------


def test_abort_all_records_non_os_exceptions(monkeypatch: pytest.MonkeyPatch) -> None:
    """A RuntimeError (not just OSError) during cut_thrust must be recorded,
    not propagated, so the remaining boosters still get aborted."""
    vessel_a = FakeVessel(name="Booster 1")
    vessel_b = FakeVessel(name="Booster 2")
    client = FakeClient([vessel_a, vessel_b])
    monkeypatch.setattr("recovery.ksp.connection.krpc.connect", lambda **kw: client)
    km = ConnectionManager()
    km.add_booster("b1", "Booster 1")
    handle_b = km.add_booster("b2", "Booster 2")
    km.start()

    assert km.abort_all() == []

    def boom() -> None:
        raise RuntimeError("krpc RPCError: vessel not loaded")

    handle_b.controls.cut_thrust = boom  # type: ignore[method-assign]
    # The RuntimeError must not escape; booster b2 is recorded as failed and
    # the loop continues (b1 stays at zero throttle from the first abort_all).
    assert km.abort_all() == ["b2"]
    assert vessel_a.control.throttle == 0.0
    km.close()
