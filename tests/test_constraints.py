"""Tests for aerospace propulsion/envelope constraints and CommandGuard."""

from __future__ import annotations

import math

import numpy as np
import pytest

from recovery.guidance import (
    CommandGuard,
    FlightEnvelope,
    PlanExecutor,
    PolynomialConfig,
    PolynomialTerminalGuidance,
    PropulsionConstraints,
    TerminalTarget,
    TrackingConfig,
    allocate_accel,
    plan_thrust,
    tilt_angle_deg,
)
from recovery.guidance.plan import Plan
from recovery.types import FlightState, Quaternion, Situation, Vector3


def _state(*, mass: float = 20000.0, avail: float = 400000.0, z: float = 50.0) -> FlightState:
    return FlightState(
        ut=10.0,
        met=10.0,
        position=Vector3(0.0, 0.0, z),
        velocity=Vector3(0.0, 0.0, -5.0),
        velocity_surface=Vector3(0.0, 0.0, -5.0),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=z,
        surface_altitude=z,
        mass=mass,
        dry_mass=3000.0,
        thrust=0.0,
        available_thrust=avail,
        max_thrust=avail,
        max_vacuum_thrust=avail,
        specific_impulse=307.5,
        max_acceleration=avail / mass,
        throttle=0.0,
        situation=Situation.FLYING,
        loaded=True,
        packed=False,
        landed=False,
        atmosphere_density=1.0,
        atmosphere_depth=80000.0,
        frame=None,
    )


def test_propulsion_and_envelope_validation() -> None:
    p = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95)
    assert p.planning_bounds(0.02) == pytest.approx((0.42, 0.93))
    with pytest.raises(ValueError):
        PropulsionConstraints(min_throttle=0.95, max_throttle=0.40)
    with pytest.raises(ValueError):
        PropulsionConstraints(max_throttle_rate=0.0)
    with pytest.raises(ValueError):
        PropulsionConstraints(max_restarts=-1)

    env = FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5)
    assert env.plan_max_tilt_deg == pytest.approx(12.5)
    with pytest.raises(ValueError):
        FlightEnvelope(max_tilt_deg=90.0)
    with pytest.raises(ValueError):
        FlightEnvelope(terminal_max_tilt_deg=20.0, max_tilt_deg=15.0)
    with pytest.raises(ValueError):
        FlightEnvelope(max_angular_rate_deg_s=-1.0)


def test_command_guard_enforces_tilt_slew_and_throttle_band() -> None:
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_throttle_rate=1.5)
    env = FlightEnvelope(max_tilt_deg=15.0, max_angular_rate_deg_s=10.0)
    guard = CommandGuard(prop, env)
    guard.reset(initial_nose=(0.0, 0.0, 1.0), initial_throttle=0.0, engine_lit=False)

    # First lit tick snaps into [min, max] even if raw demand is 0.1 or 1.2.
    c0 = guard.apply(0.1, (1.0, 0.0, 0.0), dt=0.1, engine_lit=True)
    assert c0.throttle == pytest.approx(0.40)
    assert c0.throttle_clamped
    assert c0.tilt_clamped
    assert c0.slew_limited
    assert c0.tilt_deg == pytest.approx(1.0, abs=1e-6)  # 10 deg/s * 0.1 s

    # Subsequent tick respects throttle slew rate (max +0.15 in 0.1 s).
    c1 = guard.apply(1.2, (1.0, 0.0, 0.0), dt=0.1, engine_lit=True)
    assert c1.throttle == pytest.approx(0.55)
    assert c1.throttle_clamped
    assert c1.tilt_deg == pytest.approx(2.0, abs=1e-6)

    # Hold long enough to saturate at max_tilt_deg and max_throttle.
    for _ in range(30):
        c_last = guard.apply(1.2, (1.0, 0.0, 0.0), dt=0.1, engine_lit=True)
    assert c_last.throttle == pytest.approx(0.95)
    assert c_last.tilt_deg <= 15.0 + 1e-9
    assert c_last.tilt_deg == pytest.approx(15.0, abs=1e-6)

    # Engine off cuts straight to 0.0.
    c_off = guard.apply(0.9, (0.0, 0.0, 1.0), dt=0.1, engine_lit=False)
    assert c_off.throttle == 0.0


def test_allocate_accel_prioritizes_vertical_and_respects_cone() -> None:
    thr, nose, tilt_clamped, _ = allocate_accel(
        np.array([20.0, 0.0, 12.0]),
        mass=20000.0,
        available_thrust=400000.0,
        min_throttle=0.40,
        max_throttle=0.95,
        max_tilt_deg=15.0,
    )
    assert tilt_clamped
    assert 0.40 <= thr <= 0.95
    assert tilt_angle_deg(nose) <= 15.0 + 1e-9
    # Vertical component is preserved as priority over lateral.
    assert thr * 400000.0 / 20000.0 * nose[2] == pytest.approx(12.0, rel=1e-6)


def test_executor_terminal_and_tracking_honor_max_throttle() -> None:
    plan = Plan(
        t0_ut=10.0,
        times=np.array([0.0, 10.0]),
        positions=np.array([[0.0, 0.0, 50.0], [0.0, 0.0, 0.0]]),
        velocities=np.array([[0.0, 0.0, -5.0], [0.0, 0.0, 0.0]]),
        masses=np.array([20000.0, 19000.0]),
        thrusts=np.array([[0.0, 0.0, 400000.0], [0.0, 0.0, 400000.0]]),
    )
    ex = PlanExecutor(min_throttle=0.40, max_throttle=0.95)
    cmd = ex.command(plan, 0.0, available_thrust=400000.0, coast_nose=(0.0, 0.0, 1.0))
    assert cmd.throttle == pytest.approx(0.95)

    trk = plan_thrust(
        plan,
        _state(),
        0.0,
        config=TrackingConfig(min_throttle=0.40, max_throttle=0.95, max_tilt_deg=15.0),
        burning=True,
    )
    assert trk.throttle == pytest.approx(0.95)
    assert trk.nose[2] >= math.cos(math.radians(15.0)) - 1e-9

    term = PolynomialTerminalGuidance(
        PolynomialConfig(min_throttle=0.40, max_throttle=0.95, max_tilt_deg=15.0)
    ).command(
        FlightState(
            **{
                **_state().__dict__,
                "velocity": Vector3(0.0, 0.0, -50.0),
            }
        ),
        target=TerminalTarget((0.0, 0.0, 0.0)),
        gravity=(0.0, 0.0, -9.81),
        available_thrust=200000.0,
        time_to_go=5.0,
    )
    assert term.throttle == pytest.approx(0.95)

    # Low demand while burning clamps up to min_throttle = 0.40.
    term_low = PolynomialTerminalGuidance(
        PolynomialConfig(min_throttle=0.40, max_throttle=0.95, max_tilt_deg=15.0)
    ).command(
        _state(),
        target=TerminalTarget((0.0, 0.0, 0.0)),
        gravity=(0.0, 0.0, -9.81),
        available_thrust=200000.0,
        time_to_go=5.0,
    )
    assert term_low.throttle == pytest.approx(0.40)
