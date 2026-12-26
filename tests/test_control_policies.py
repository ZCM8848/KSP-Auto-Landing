"""Unit tests for mission-agnostic control policies, replanning, and BallisticModel.

Deliberately imports ZERO symbols from ``recovery.missions`` to prove that the
GNC functional layers remain fully decoupled from mission profiles.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from recovery.guidance import (
    BallisticModel,
    ClusterPolicyConfig,
    EngineClusterPolicy,
    FlightEnvelope,
    PdgSolution,
    Plan,
    PlanTrackingController,
    PropulsionConstraints,
    RelightConfig,
    ReplanPolicy,
    TerminalTarget,
    VehicleCapabilities,
    compute_descent_funnel,
    evaluate_coast_relight,
    predict_ballistic_apogee,
    propagate_ballistic_for,
    tilt_angle_deg,
)
from recovery.specs import BodySpec, DragSpec
from recovery.types import FlightState, Quaternion, Situation, TorquePair, Vector3

BODY = BodySpec(
    mu=25105024000000.0,
    omega=(1.45842581e-4, 0.0, 0.0),
    body_center=(0.0, 0.0, -1600322.525),
    body_radius=1600322.525,
    surface_gravity=9.80665,
)
ALTS = np.linspace(0.0, 80000.0, 160)
DENS = 1.225 * np.exp(-ALTS / 7000.0)
DENS[-1] = 0.0
DRAG = DragSpec(
    ballistic_coefficient=5503.0,
    density_alts=ALTS,
    density_vals=DENS,
    body_center=BODY.body_center,
    sea_level_radius=1600000.0,
    cd_area=5.115,
)


def _state(
    *,
    ut: float = 100.0,
    pos: tuple[float, float, float] = (0.0, 0.0, 1000.0),
    vel: tuple[float, float, float] = (0.0, 0.0, -50.0),
    mass: float = 60000.0,
    avail: float = 2_024_572.5,
    direction: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> FlightState:
    return FlightState(
        ut=ut,
        met=ut,
        position=Vector3(*pos),
        velocity=Vector3(*vel),
        velocity_surface=Vector3(*vel),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=pos[2] + 322.5,
        surface_altitude=pos[2],
        mass=mass,
        dry_mass=20000.0,
        thrust=0.0,
        available_thrust=avail,
        max_thrust=avail,
        max_vacuum_thrust=avail * 1.05,
        specific_impulse=334.0,
        max_acceleration=avail / mass,
        throttle=0.0,
        situation=Situation.FLYING,
        loaded=True,
        packed=False,
        landed=False,
        atmosphere_density=1.0,
        atmosphere_depth=80000.0,
        frame=None,
        direction=Vector3(*direction),
        available_reaction_wheel_torque=TorquePair(
            Vector3(-30000.0, -30000.0, -30000.0),
            Vector3(30000.0, 30000.0, 30000.0),
        ),
        available_engine_torque=TorquePair(
            Vector3(-2.62e6, 0.0, -2.62e6),
            Vector3(2.62e6, 0.0, 2.62e6),
        ),
        moment_of_inertia=Vector3(9.17e6, 1.78e5, 9.17e6),
    )


def test_ballistic_model_matches_module_functions() -> None:
    model = BallisticModel.from_specs(BODY, DRAG)
    r0 = np.array([10.0, 0.0, 500.0], dtype=float)
    v0 = np.array([5.0, 0.0, 80.0], dtype=float)

    r1, v1 = model.propagate_for(r0, v0, 25000.0, 2.0, dt=0.05)
    r2, v2 = propagate_ballistic_for(BODY, DRAG, r0, v0, 25000.0, 2.0, dt=0.05)
    np.testing.assert_allclose(r1, r2, atol=1e-12)
    np.testing.assert_allclose(v1, v2, atol=1e-12)

    ap1, xy1, t1 = model.predict_apogee(r0, v0, 25000.0, 6.7, dt=0.1)
    ap2, xy2, t2 = predict_ballistic_apogee(BODY, DRAG, r0, v0, 25000.0, 6.7, dt=0.1)
    assert ap1 == pytest.approx(ap2)
    np.testing.assert_allclose(xy1, xy2, atol=1e-12)
    assert t1 == pytest.approx(t2)


def test_engine_cluster_policy_scales_once_and_gates_tiers() -> None:
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95)
    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0)
    policy = EngineClusterPolicy(
        ClusterPolicyConfig(
            propulsion=prop,
            envelope=env,
            throttle_margin=0.05,
            center_thrust_fraction=1.0 / 3.0,
        )
    )
    pad_state = _state(mass=88000.0, pos=(0.0, 0.0, 20.0), vel=(0.0, 0.0, 0.0))
    policy.reset(pad_state)

    caps_heavy = VehicleCapabilities.from_state(BODY, pad_state, prop, env, throttle_margin=0.05)
    assert not policy.should_switch_in_coast(
        pad_state,
        capabilities=caps_heavy,
        plan_max_tilt_deg=caps_heavy.plan_max_tilt_deg,
        vz=0.0,
        t_to_apex=0.0,
    )

    light_state = replace(pad_state, mass=48000.0)
    assert policy.should_switch_in_coast(
        light_state,
        capabilities=caps_heavy,
        plan_max_tilt_deg=caps_heavy.plan_max_tilt_deg,
        vz=-1.0,
        t_to_apex=0.0,
    )

    policy.activate_center_engine()
    assert policy.center_engine_only
    stale_scaled = policy.state_for_derivation(light_state)
    assert stale_scaled.available_thrust == pytest.approx(
        light_state.available_thrust / 3.0, rel=0.06
    )
    assert stale_scaled.available_engine_torque.positive.x == pytest.approx(
        light_state.available_engine_torque.positive.x / 3.0, rel=1e-6
    )

    # Already-scaled telemetry must not be double-scaled.
    actual_scaled = policy.state_for_derivation(stale_scaled)
    assert actual_scaled.available_engine_torque.positive.x == pytest.approx(
        stale_scaled.available_engine_torque.positive.x, rel=1e-6
    )


def test_replan_policy_accepts_and_freezes() -> None:
    policy = ReplanPolicy(0.25)
    plan_a = Plan(
        t0_ut=10.0,
        times=np.array([0.0, 10.0]),
        positions=np.array([[0.0, 0.0, 100.0], [0.0, 0.0, 10.0]]),
        velocities=np.array([[0.0, 0.0, -10.0], [0.0, 0.0, -1.0]]),
        masses=np.array([28000.0, 27000.0]),
        thrusts=np.array([[0.0, 0.0, 280000.0], [0.0, 0.0, 280000.0]]),
    )
    assert policy.accept_plan(None, plan_a, 10.0) is plan_a
    plan_same = replace(plan_a, t0_ut=10.0)
    assert policy.accept_plan(plan_a, plan_same, 10.5) is plan_a
    plan_huge = Plan(
        t0_ut=10.5,
        times=np.array([0.0, 40.0]),
        positions=plan_a.positions,
        velocities=plan_a.velocities,
        masses=plan_a.masses,
        thrusts=plan_a.thrusts,
    )
    assert policy.accept_plan(plan_a, plan_huge, 10.5) is plan_a

    # Inside terminal freeze radius with little remaining time -> do not replan.
    policy.mark_replanned(18.0)
    near_state = _state(ut=19.5, pos=(0.0, 0.0, 20.0), vel=(0.0, 0.0, -5.0), mass=27000.0)
    assert not policy.should_replan(
        plan_a,
        near_state,
        TerminalTarget((0.0, 0.0, 10.0)),
        19.5,
        replan_min_tgo=1.5,
        min_freeze_radius=40.0,
    )


def test_evaluate_coast_relight_funnel_and_tracker() -> None:
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95)
    env = FlightEnvelope(max_tilt_deg=15.0)
    cfg = RelightConfig(propulsion=prop, envelope=env)
    state = _state(
        ut=50.0,
        pos=(0.0, 0.0, 3000.0),
        vel=(0.0, 0.0, -80.0),
        mass=25000.0,
        avail=432289.0,
    )
    caps = VehicleCapabilities.from_state(BODY, state, prop, env, throttle_margin=0.05)
    ballistics = BallisticModel.from_specs(BODY, DRAG)

    dec_high = evaluate_coast_relight(
        config=cfg,
        capabilities=caps,
        plan_max_tilt_deg=caps.plan_max_tilt_deg,
        cmd_max_tilt_deg=caps.cmd_max_tilt_deg,
        h_gate=20.0,
        v_gate=5.0,
        vessel_length=12.0,
        ballistics=ballistics,
        has_drag=True,
        state=state,
        sol=None,
        available_thrust=432289.0,
        pad_z=6.7,
        now_ut=50.0,
        h_agl=2993.3,
        pos=np.asarray(state.position, dtype=float),
        vel=np.asarray(state.velocity, dtype=float),
    )
    assert not dec_high.should_relight

    low_state = replace(
        state, position=Vector3(0.0, 0.0, 200.0), velocity=Vector3(0.0, 0.0, -120.0)
    )
    dec_low = evaluate_coast_relight(
        config=cfg,
        capabilities=caps,
        plan_max_tilt_deg=caps.plan_max_tilt_deg,
        cmd_max_tilt_deg=caps.cmd_max_tilt_deg,
        h_gate=20.0,
        v_gate=5.0,
        vessel_length=12.0,
        ballistics=ballistics,
        has_drag=True,
        state=low_state,
        sol=None,
        available_thrust=432289.0,
        pad_z=6.7,
        now_ut=50.0,
        h_agl=193.3,
        pos=np.asarray(low_state.position, dtype=float),
        vel=np.asarray(low_state.velocity, dtype=float),
    )
    assert dec_low.should_relight

    funnel_tilt, dob_faded = compute_descent_funnel(
        capabilities=caps,
        plan_max_tilt_deg=caps.plan_max_tilt_deg,
        cmd_max_tilt_deg=caps.cmd_max_tilt_deg,
        terminal_max_tilt_deg=env.terminal_max_tilt_deg,
        h_gate=20.0,
        v_gate=5.0,
        use_funnel=True,
        h_agl=25.0,
        vz=-6.0,
        rem_est=0.2,
        d_hat=np.array([1.0, 0.5, -0.2]),
    )
    assert funnel_tilt is not None
    assert funnel_tilt <= env.terminal_max_tilt_deg + 1e-6
    assert dob_faded[0] == pytest.approx(0.0)
    assert dob_faded[2] == pytest.approx(-0.2)

    tracker = PlanTrackingController(
        propulsion=prop,
        gravity=caps.gravity,
        kp_xy=0.05,
        kd_xy=0.4,
        kp_z=0.1,
        kd_z=0.6,
        max_fb_xy=2.0,
        max_fb_z=4.0,
        cmd_max_tilt_deg=caps.cmd_max_tilt_deg,
        a_lat_plan=caps.a_lat_plan,
    )
    plan = Plan(
        t0_ut=50.0,
        times=np.array([0.0, 10.0]),
        positions=np.array([[0.0, 0.0, 3000.0], [0.0, 0.0, 2000.0]]),
        velocities=np.array([[0.0, 0.0, -80.0], [0.0, 0.0, -60.0]]),
        masses=np.array([25000.0, 24000.0]),
        thrusts=np.array([[0.0, 0.0, 300000.0], [0.0, 0.0, 300000.0]]),
    )
    thr, nose, des_p, des_v = tracker.compute(
        plan, state, available_thrust=432289.0, min_accel_z=15.0
    )
    assert 0.40 <= thr <= 0.95
    assert nose[2] >= math.cos(math.radians(15.0)) - 1e-6
    assert des_p[2] == pytest.approx(3000.0)
    assert des_v[2] == pytest.approx(-80.0)
    _ = PdgSolution


def test_coast_aero_nose_ramps_smoothly_independent_of_horizontal_speed() -> None:
    from recovery.guidance.control.tracking import coast_aero_nose

    max_tilt = 8.7
    for vh in (40.0, 100.0):
        t_15 = tilt_angle_deg(coast_aero_nose(np.array([vh, 0.0, -15.0]), max_tilt_deg=max_tilt))
        t_23 = tilt_angle_deg(coast_aero_nose(np.array([vh, 0.0, -23.0]), max_tilt_deg=max_tilt))
        assert t_15 == pytest.approx(0.0, abs=1e-9)
        assert t_23 < 2.0, f"vh={vh}: tilt jumped prematurely to {t_23:.2f} deg at vz=-23"

        samples = [
            tilt_angle_deg(coast_aero_nose(np.array([vh, 0.0, vz]), max_tilt_deg=max_tilt))
            for vz in (-15.0, -25.0, -40.0, -55.0, -65.0)
        ]
        assert all(b > a for a, b in zip(samples, samples[1:], strict=False)), samples
        assert samples[-1] == pytest.approx(max_tilt, abs=1e-2)

