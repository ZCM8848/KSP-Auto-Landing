"""Tests for the unified TWR-normalized OpenSCvx 3-DOF PDG solver & helpers."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

pytest.importorskip("openscvx")

from recovery.guidance import (  # noqa: E402
    CommandGuard,
    FlightEnvelope,
    PdgConfig,
    PdgPlanner,
    PdgSolver,
    PropulsionConstraints,
    TerminalTarget,
    predict_ballistic_apogee,
    propagate_ballistic_for,
)
from recovery.specs import BodySpec, DragSpec  # noqa: E402
from recovery.types import FlightState, Quaternion, Situation, Vector3  # noqa: E402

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
    pos: tuple[float, float, float],
    vel: tuple[float, float, float],
    *,
    mass: float = 25500.0,
    ut: float = 100.0,
) -> FlightState:
    return FlightState(
        ut=ut,
        met=10.0,
        position=Vector3(*pos),
        velocity=Vector3(*vel),
        velocity_surface=Vector3(*vel),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=pos[2] + 322.5,
        surface_altitude=pos[2],
        mass=mass,
        dry_mass=3040.7,
        thrust=0.0,
        available_thrust=432289.0,
        max_thrust=432289.0,
        max_vacuum_thrust=459670.0,
        specific_impulse=307.5,
        max_acceleration=432289.0 / mass,
        throttle=0.0,
        situation=Situation.FLYING,
        loaded=True,
        packed=False,
        landed=False,
        atmosphere_density=1.2,
        atmosphere_depth=80000.0,
        frame=None,
    )


def test_pdg_vtvl_descent_constraints_and_glide_slope() -> None:
    cfg = PdgConfig(
        n_nodes=21,
        propulsion=PropulsionConstraints(min_throttle=0.40, max_throttle=0.95),
        envelope=FlightEnvelope(
            max_tilt_deg=15.0,
            plan_tilt_margin_deg=2.5,
            terminal_max_tilt_deg=2.0,
            glide_slope_deg=45.0,
        ),
        throttle_margin=0.02,
        enforce_glide_slope=True,
        terminal_upright_nodes=4,
    )
    solver = PdgSolver(BODY, DRAG, config=cfg)
    state = _state((100.0, 0.0, 356.7), (0.0, 0.0, 0.0), mass=25500.0)
    target = TerminalTarget((0.0, 0.0, 6.7), (0.0, 0.0, -0.8))
    sol = solver.solve(state, target=target)

    thrust_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
    throttle = thrust_mag / state.available_thrust
    tilts = np.degrees(
        np.arccos(np.clip(sol.plan.thrusts[:, 2] / np.maximum(thrust_mag, 1e-9), -1.0, 1.0))
    )

    assert sol.slack_violation < 1e-2
    assert np.all(throttle >= 0.42 - 5e-3)
    assert np.all(throttle <= 0.93 + 5e-3)
    assert np.all(tilts <= 12.5 + 0.1)
    assert np.all(tilts[-4:] <= 2.0 + 0.1)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.1
    assert np.linalg.norm(sol.plan.velocities[-1] - np.asarray(target.velocity)) < 0.1
    assert np.all(sol.plan.masses >= state.dry_mass - 1e-2)

    r_lat = np.linalg.norm(sol.plan.positions[1:-1, :2], axis=1)
    height = sol.plan.positions[1:-1, 2] - target.position[2]
    assert np.all(r_lat <= height * math.tan(math.radians(45.0)) + 0.1)


def test_pdg_ascent_divert_to_apex() -> None:
    cfg = PdgConfig(enforce_glide_slope=False, terminal_upright_nodes=3)
    solver = PdgSolver(BODY, DRAG, config=cfg)
    state = _state((0.0, 0.0, 32.0), (0.0, 0.0, 18.0), mass=27800.0)
    target = TerminalTarget((100.0, 0.0, 356.7), (0.0, 0.0, 0.0))
    sol = solver.solve(state, target=target)
    thrust_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
    throttle = thrust_mag / state.available_thrust
    assert np.all(throttle >= 0.42 - 5e-3)
    assert np.all(throttle <= 0.93 + 5e-3)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.1


def test_pdg_hoverslam_high_twr_feasible() -> None:
    """When T_min > m*g, OpenSCvx PDG solves a short terminal hoverslam."""
    cfg = PdgConfig(enforce_glide_slope=True, terminal_upright_nodes=2)
    solver = PdgSolver(BODY, DRAG, config=cfg)
    state = _state((10.0, 0.0, 92.0), (-2.0, 0.0, -25.0), mass=14000.0)
    target = TerminalTarget((0.0, 0.0, 6.7), (0.0, 0.0, -0.8))
    sol = solver.solve(state, target=target)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.2


def test_pdg_1km_descent_and_unbounded_speed() -> None:
    cfg = PdgConfig(
        n_nodes=21,
        propulsion=PropulsionConstraints(min_throttle=0.40, max_throttle=0.95),
        envelope=FlightEnvelope(
            max_tilt_deg=15.0,
            plan_tilt_margin_deg=2.5,
            max_ascent_speed=None,
            max_descent_speed=None,
        ),
        enforce_glide_slope=True,
        terminal_upright_nodes=4,
    )
    solver = PdgSolver(BODY, DRAG, config=cfg)
    state = _state((100.0, 0.0, 900.0), (0.0, 0.0, -75.0), mass=24000.0)
    target = TerminalTarget((0.0, 0.0, 20.0), (0.0, 0.0, -4.0))
    sol = solver.solve(state, target=target)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.2


def test_pdg_hoverslam_1km_bracketing() -> None:
    """High-TWR hoverslam rocket (TWR_min > 1) solves cleanly from high-speed drop."""
    cfg = PdgConfig(enforce_glide_slope=True, terminal_upright_nodes=3)
    solver = PdgSolver(BODY, DRAG, config=cfg)
    state = _state((40.0, 0.0, 420.0), (-2.0, 0.0, -75.0), mass=14000.0)
    target = TerminalTarget((0.0, 0.0, 15.0), (0.0, 0.0, -4.0))
    sol = solver.solve(state, target=target)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.2


def test_pdg_planner_async_lifecycle_and_cold_refresh() -> None:
    solver = PdgSolver(BODY, DRAG, config=PdgConfig(enforce_glide_slope=True))
    with PdgPlanner(solver) as planner:
        target = TerminalTarget((0.0, 0.0, 20.0), (0.0, 0.0, -4.0))
        planner.refresh(
            _state((100.0, 0.0, 900.0), (0.0, 0.0, -20.0), mass=24000.0, ut=10.0),
            target=target,
            use_warm_start=False,
        )
        assert planner.wait_idle(timeout=10.0)
        assert planner.latest_plan() is not None
        assert planner.solve_count == 1
        assert planner.fail_count == 0

        planner.refresh(
            _state((90.0, 0.0, 600.0), (0.0, 0.0, -65.0), mass=24000.0, ut=15.0),
            target=target,
            use_warm_start=False,
        )
        assert planner.wait_idle(timeout=10.0)
        assert planner.solve_count == 2
        assert planner.fail_count == 0


def test_pdg_slew_rate_and_terminal_hold() -> None:
    """Opt-in cross-node slew constraint bounds rate and terminal_hold_s holds upright."""
    base_env = FlightEnvelope(
        max_tilt_deg=15.0,
        plan_tilt_margin_deg=2.5,
        max_angular_rate_deg_s=3.5,
    )
    state = replace(
        _state((112.0, -79.0, 586.0), (-16.5, 11.8, -99.0), mass=63500.0),
        available_thrust=2_024_572.5,
        max_thrust=2_024_572.5,
        max_vacuum_thrust=2_146_000.0,
        specific_impulse=334.0,
        max_acceleration=2_024_572.5 / 63500.0,
        dry_mass=20133.1,
    )
    target = TerminalTarget((0.0, 0.0, 29.9), (0.0, 0.0, -6.6))

    def _max_rate(plan_thrusts: np.ndarray, times: np.ndarray) -> float:
        norms = np.linalg.norm(plan_thrusts, axis=1, keepdims=True)
        hats = plan_thrusts / np.maximum(norms, 1e-6)
        dots = np.clip(np.sum(hats[:-1] * hats[1:], axis=1), -1.0, 1.0)
        return float(np.max(np.degrees(np.arccos(dots)) / np.diff(times)))

    sol_free = PdgSolver(
        BODY,
        DRAG,
        config=PdgConfig(
            n_nodes=21,
            envelope=base_env,
            enforce_glide_slope=True,
            terminal_upright_nodes=4,
            enforce_slew_rate=False,
        ),
    ).solve(state, target=target)
    sol_slew = PdgSolver(
        BODY,
        DRAG,
        config=PdgConfig(
            n_nodes=21,
            envelope=base_env,
            enforce_glide_slope=True,
            terminal_upright_nodes=4,
            enforce_slew_rate=True,
            terminal_hold_s=0.85,
        ),
    ).solve(state, target=target)

    assert _max_rate(sol_slew.plan.thrusts, sol_slew.plan.times) < _max_rate(
        sol_free.plan.thrusts, sol_free.plan.times
    )
    t_arr = sol_slew.plan.times
    hold_mask = (t_arr[-1] - t_arr) <= 0.85 + 1e-9
    norms = np.linalg.norm(sol_slew.plan.thrusts, axis=1)
    tilts = np.degrees(
        np.arccos(np.clip(sol_slew.plan.thrusts[:, 2] / np.maximum(norms, 1e-6), -1.0, 1.0))
    )
    assert float(np.max(tilts[hold_mask])) <= base_env.terminal_max_tilt_deg + 1.0
    assert float(tilts[-1]) <= base_env.terminal_max_tilt_deg + 0.2


def test_pdg_accel_bias_extreme_twr_and_numba_ballistics() -> None:
    """Verify accel_bias parameter, extreme-TWR lunar scaling, Numba ballistics, and guard."""
    lunar = BodySpec(
        mu=4.9048695e12,
        omega=(0.0, 0.0, 0.0),
        body_center=(0.0, 0.0, -1737400.0),
        body_radius=1737400.0,
        surface_gravity=1.625,
    )
    state = replace(
        _state((100.0, 0.0, 900.0), (0.0, 0.0, -35.0), mass=4600.0),
        dry_mass=1500.0,
        available_thrust=5000.0 * 1.625 * 4.0,
        max_thrust=5000.0 * 1.625 * 4.0,
        specific_impulse=315.0,
    )
    target = TerminalTarget((0.0, 0.0, 15.0), (0.0, 0.0, -3.0))
    sol = PdgSolver(lunar, None, config=PdgConfig(n_nodes=21)).solve(
        state, target=target, accel_bias=np.array([0.05, 0.0, 0.0])
    )
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.2

    # Numba ballistic kernels match expected free-fall physics.
    r_end, v_end = propagate_ballistic_for(
        lunar, None, np.array([0.0, 0.0, 100.0]), np.array([0.0, 0.0, 20.0]), 5000.0, 2.0
    )
    assert r_end[2] > 100.0
    assert v_end[2] < 20.0
    ap_agl, ap_xy, t_ap = predict_ballistic_apogee(
        lunar, None, np.array([0.0, 0.0, 100.0]), np.array([1.0, 0.0, 16.25]), 5000.0, 0.0
    )
    assert 170.0 < ap_agl < 190.0
    assert 9.0 < t_ap < 11.0
    assert ap_xy[0] > 5.0

    # CommandGuard public properties expose last state cleanly.
    guard = CommandGuard()
    assert guard.prev_throttle == 0.0
    assert not guard.prev_lit
    guard.apply(0.6, (0.0, 0.0, 1.0), 0.1, engine_lit=True)
    assert guard.prev_lit
    assert math.isclose(guard.prev_throttle, 0.6, abs_tol=1e-9)


def test_pdg_concurrent_distinct_templates_thread_safe() -> None:
    """Concurrent ascent and descent solves across distinct templates must serialize cleanly."""
    import threading

    ascent_solver = PdgSolver(
        BODY,
        DRAG,
        config=PdgConfig(enforce_glide_slope=False, terminal_upright_nodes=3),
    )
    descent_solver = PdgSolver(
        BODY,
        DRAG,
        config=PdgConfig(enforce_glide_slope=True, terminal_upright_nodes=4),
    )
    ascent_solver.warmup()
    descent_solver.warmup()

    asc_state = _state((0.0, 0.0, 32.0), (0.0, 0.0, 18.0), mass=27800.0)
    asc_target = TerminalTarget((100.0, 0.0, 356.7), (0.0, 0.0, 0.0))
    des_state = _state((100.0, 0.0, 356.7), (0.0, 0.0, 0.0), mass=25500.0)
    des_target = TerminalTarget((0.0, 0.0, 6.7), (0.0, 0.0, -0.8))

    barrier = threading.Barrier(2)
    errors: list[BaseException] = []
    results: dict[str, np.ndarray] = {}

    def run_ascent() -> None:
        try:
            for _ in range(2):
                barrier.wait(timeout=15.0)
                sol = ascent_solver.solve(asc_state, target=asc_target)
                results["ascent"] = sol.plan.positions[-1]
        except BaseException as exc:  # noqa: BLE001
            errors.append(exc)

    def run_descent() -> None:
        try:
            for _ in range(2):
                barrier.wait(timeout=15.0)
                sol = descent_solver.solve(des_state, target=des_target)
                results["descent"] = sol.plan.positions[-1]
        except BaseException as exc:  # noqa: BLE001
            errors.append(exc)

    t_asc = threading.Thread(target=run_ascent)
    t_des = threading.Thread(target=run_descent)
    t_asc.start()
    t_des.start()
    t_asc.join(timeout=60.0)
    t_des.join(timeout=60.0)

    assert not t_asc.is_alive() and not t_des.is_alive()
    assert errors == []
    assert np.linalg.norm(results["ascent"] - np.asarray(asc_target.position)) < 0.2
    assert np.linalg.norm(results["descent"] - np.asarray(des_target.position)) < 0.2

