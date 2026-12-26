"""Tests for aerospace propulsion/envelope constraints and CommandGuard."""

from __future__ import annotations

import math
from dataclasses import replace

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
    VehicleCapabilities,
    allocate_accel,
    tilt_angle_deg,
)
from recovery.guidance.plan import Plan
from recovery.specs import BodySpec
from recovery.types import FlightState, Quaternion, Situation, TorquePair, Vector3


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


def test_executor_and_terminal_honor_max_throttle() -> None:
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

    term = PolynomialTerminalGuidance(
        PolynomialConfig(min_throttle=0.40, max_throttle=0.95, max_tilt_deg=15.0)
    ).command(
        replace(_state(), velocity=Vector3(0.0, 0.0, -50.0)),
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


def test_allocate_accel_preserves_tilt_under_vertical_saturation() -> None:
    thr, nose, tilt_clamped, thr_clamped = allocate_accel(
        np.array([4.0, 0.0, 18.0]),
        mass=20000.0,
        available_thrust=300000.0,
        min_throttle=0.40,
        max_throttle=0.95,
        max_tilt_deg=15.0,
    )
    assert thr_clamped
    assert not tilt_clamped
    assert thr == pytest.approx(0.95)
    # Lateral steering must NOT collapse to 0 deg when vertical demand saturates thrust.
    expected_tilt = math.degrees(math.atan2(4.0, 18.0))
    assert tilt_angle_deg(nose) == pytest.approx(expected_tilt, abs=1e-6)
    assert nose[0] > 0.2


def test_flight_envelope_allows_unbounded_speeds() -> None:
    env = FlightEnvelope(max_ascent_speed=None, max_descent_speed=None)
    assert env.max_ascent_speed is None
    assert env.max_descent_speed is None
    with pytest.raises(ValueError):
        FlightEnvelope(max_ascent_speed=0.0)
    with pytest.raises(ValueError):
        FlightEnvelope(max_descent_speed=-10.0)


def test_vehicle_capabilities_across_vehicle_classes() -> None:
    body = BodySpec(
        mu=25105024000000.0,
        omega=(0.0, 0.0, 0.0),
        body_center=(0.0, 0.0, -1600000.0),
        body_radius=1600000.0,
        surface_gravity=9.80665,
    )
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95)
    env = FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5)

    hover_state = replace(
        _state(mass=28000.0, avail=432000.0, z=10.0),
        moment_of_inertia=Vector3(1.0e5, 2.0e4, 1.0e5),
        available_reaction_wheel_torque=TorquePair(
            Vector3(-2000.0, -500.0, -2000.0), Vector3(2000.0, 500.0, 2000.0)
        ),
        available_engine_torque=TorquePair(
            Vector3(-250000.0, 0.0, -250000.0), Vector3(250000.0, 0.0, 250000.0)
        ),
    )
    caps_hover = VehicleCapabilities.from_state(body, hover_state, prop, env)
    assert caps_hover.can_hover
    assert caps_hover.alpha_att_powered > caps_hover.alpha_att_coast > 0.0
    assert 0.0 < caps_hover.cmd_max_tilt_deg < env.max_tilt_deg
    assert caps_hover.plan_max_tilt_deg <= caps_hover.cmd_max_tilt_deg

    # Light high-TWR hoverslam vehicle (TWR_min > 1.0)
    slam_state = replace(
        hover_state,
        mass=14000.0,
        moment_of_inertia=Vector3(2.0e6, 2.0e5, 2.0e6),
        available_engine_torque=TorquePair(
            Vector3(-500000.0, 0.0, -500000.0), Vector3(500000.0, 0.0, 500000.0)
        ),
    )
    caps_slam = VehicleCapabilities.from_state(body, slam_state, prop, env)
    assert not caps_slam.can_hover
    assert caps_slam.twr_min > 1.0
    # Higher MOI relative to torque yields slower attitude response time.
    assert caps_slam.tau_att > caps_hover.tau_att

    # High-MOI orbital booster gets a physics-bounded slew limit below envelope default.
    orbital_state = replace(
        hover_state,
        mass=88822.8,
        available_thrust=2024572.5,
        max_thrust=2024572.5,
        moment_of_inertia=Vector3(9.17e6, 1.78e5, 9.17e6),
        available_reaction_wheel_torque=TorquePair(
            Vector3(-30000.0, -30000.0, -30000.0),
            Vector3(30000.0, 30000.0, 30000.0),
        ),
        available_engine_torque=TorquePair(
            Vector3(-2.62e6, 0.0, -2.62e6), Vector3(2.62e6, 0.0, 2.62e6)
        ),
    )
    caps_orb = VehicleCapabilities.from_state(body, orbital_state, prop, env)
    assert 0.0 < caps_orb.alpha_att_min_powered < caps_orb.alpha_att_powered
    assert caps_orb.cmd_max_angular_rate_deg_s < caps_hover.cmd_max_angular_rate_deg_s
    assert caps_orb.cmd_max_angular_rate_deg_s < env.max_angular_rate_deg_s
    assert 0.10 <= caps_orb.autopilot_attenuation_deg <= 0.20
    assert 0.10 <= caps_hover.autopilot_attenuation_deg <= 1.0
    assert 0.10 <= caps_slam.autopilot_attenuation_deg <= 1.0

    guard = CommandGuard(prop, env)
    guard.reset(initial_nose=(0.0, 0.0, 1.0), initial_throttle=0.0, engine_lit=False)
    c_limited = guard.apply(
        0.5, (1.0, 0.0, 0.0), dt=0.5, engine_lit=True, max_angular_rate_deg_s=4.0
    )
    assert c_limited.slew_limited
    assert c_limited.tilt_deg == pytest.approx(2.0, abs=1e-6)


def test_coast_max_angular_rate_bounded_by_coast_authority() -> None:
    body = BodySpec(
        mu=25105024000000.0,
        omega=(0.0, 0.0, 0.0),
        body_center=(0.0, 0.0, -1600322.525),
        body_radius=1600322.525,
        surface_gravity=9.80665,
    )
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95)
    env = FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5, max_angular_rate_deg_s=12.0)

    state = _state(mass=28948.0, avail=432289.0, z=6000.0)
    state = replace(
        state,
        velocity=Vector3(30.0, 0.0, -20.0),
        moment_of_inertia=Vector3(1.857e5, 2.0e4, 1.857e5),
        available_reaction_wheel_torque=TorquePair(
            Vector3(-1000.0, -1000.0, -1000.0), Vector3(1000.0, 1000.0, 1000.0)
        ),
        available_engine_torque=TorquePair(
            Vector3(-3.4e5, 0.0, -3.4e5), Vector3(3.4e5, 0.0, 3.4e5)
        ),
    )
    caps = VehicleCapabilities.from_state(body, state, prop, env)
    assert caps.alpha_att_coast > 0.0
    assert caps.alpha_att_coast < caps.alpha_att_min_powered
    assert 3.0 <= caps.coast_max_angular_rate_deg_s < caps.cmd_max_angular_rate_deg_s

    zero_moi = replace(state, moment_of_inertia=Vector3(0.0, 0.0, 0.0))
    caps_zero = VehicleCapabilities.from_state(body, zero_moi, prop, env)
    assert caps_zero.alpha_att_coast == 0.0
    assert caps_zero.coast_max_angular_rate_deg_s == caps_zero.cmd_max_angular_rate_deg_s

