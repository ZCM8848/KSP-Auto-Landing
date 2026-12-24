"""Tests for the DPP-compiled G-FOLD lossless convexification solver."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

pytest.importorskip("cvxpy")

from recovery.guidance import (  # noqa: E402
    FlightEnvelope,
    GfoldConfig,
    GfoldPlanner,
    GfoldSolver,
    PropulsionConstraints,
    TerminalTarget,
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


def test_gfold_vtvl_descent_constraints_and_lossless() -> None:
    cfg = GfoldConfig(
        n_steps=30,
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
    solver = GfoldSolver(BODY, DRAG, config=cfg)
    assert solver._ensure_compiled().problem.is_dcp(dpp=True)  # noqa: SLF001

    state = _state((100.0, 0.0, 356.7), (0.0, 0.0, 0.0), mass=25500.0)
    target = TerminalTarget((0.0, 0.0, 6.7), (0.0, 0.0, -0.8))
    sol = solver.solve(state, target=target)

    thrust_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
    throttle = thrust_mag / state.available_thrust
    tilts = np.degrees(
        np.arccos(np.clip(sol.plan.thrusts[:, 2] / np.maximum(thrust_mag, 1e-9), -1.0, 1.0))
    )

    assert sol.lossless_gap < 1e-3
    assert sol.slack_violation < 1e-3
    assert np.all(throttle >= 0.42 - 1e-3)
    assert np.all(throttle <= 0.93 + 1e-3)
    assert np.all(tilts <= 12.5 + 1e-2)
    assert np.all(tilts[-4:] <= 2.0 + 1e-2)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.05
    assert np.linalg.norm(sol.plan.velocities[-1] - np.asarray(target.velocity)) < 0.05
    assert np.all(sol.plan.masses >= state.dry_mass)

    # Check glide slope cone on interior nodes
    r_lat = np.linalg.norm(sol.plan.positions[1:-1, :2], axis=1)
    height = sol.plan.positions[1:-1, 2] - target.position[2]
    assert np.all(r_lat <= height * math.tan(math.radians(45.0)) + 1e-2)


def test_gfold_ascent_divert_to_apex() -> None:
    cfg = GfoldConfig(enforce_glide_slope=False, terminal_upright_nodes=3)
    solver = GfoldSolver(BODY, DRAG, config=cfg)
    state = _state((0.0, 0.0, 32.0), (0.0, 0.0, 18.0), mass=27800.0)
    target = TerminalTarget((100.0, 0.0, 356.7), (0.0, 0.0, 0.0))
    sol = solver.solve(state, target=target)
    thrust_mag = np.linalg.norm(sol.plan.thrusts, axis=1)
    throttle = thrust_mag / state.available_thrust
    assert sol.lossless_gap < 1e-3
    assert np.all(throttle >= 0.42 - 1e-3)
    assert np.all(throttle <= 0.93 + 1e-3)
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.05


def test_gfold_hoverslam_high_twr_feasible() -> None:
    """When T_min > m*g, G-FOLD still solves a short terminal hoverslam."""
    cfg = GfoldConfig(enforce_glide_slope=True, terminal_upright_nodes=2)
    solver = GfoldSolver(BODY, DRAG, config=cfg)
    # At m=14 t, T_min/m = 12.97 m/s^2 (net +3.16 m/s^2 upward), so stopping
    # from -25 m/s consumes ~85 m; start at z=92 m (85 m AGL above pad).
    state = _state((10.0, 0.0, 92.0), (-2.0, 0.0, -25.0), mass=14000.0)
    target = TerminalTarget((0.0, 0.0, 6.7), (0.0, 0.0, -0.8))
    sol = solver.solve(state, target=target)
    assert sol.lossless_gap < 1e-3
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.1


def test_gfold_planner_async_lifecycle() -> None:
    solver = GfoldSolver(BODY, DRAG, config=GfoldConfig(enforce_glide_slope=True))
    planner = GfoldPlanner(solver)
    planner.start()
    try:
        state = _state((100.0, 0.0, 356.7), (0.0, 0.0, 0.0), mass=25500.0)
        target = TerminalTarget((0.0, 0.0, 6.7), (0.0, 0.0, -0.8))
        planner.refresh(state, target=target)
        deadline = time.monotonic() + 5.0
        while planner.latest_plan() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert planner.latest_plan() is not None
        assert planner.last_error is None
        assert planner.solve_count >= 1
    finally:
        planner.stop()


def test_gfold_1km_descent_and_unbounded_speed() -> None:
    cfg = GfoldConfig(
        n_steps=30,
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
    solver = GfoldSolver(BODY, DRAG, config=cfg)
    state = _state((100.0, 0.0, 900.0), (0.0, 0.0, -75.0), mass=24000.0)
    target = TerminalTarget((0.0, 0.0, 20.0), (0.0, 0.0, -4.0))
    sol = solver.solve(state, target=target)
    assert sol.lossless_gap < 1e-3
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.1


def test_gfold_hoverslam_1km_bracketing() -> None:
    """High-TWR hoverslam rocket (TWR_min > 1) solves cleanly from high-speed drop."""
    cfg = GfoldConfig(enforce_glide_slope=True, terminal_upright_nodes=4)
    solver = GfoldSolver(BODY, DRAG, config=cfg)
    state = _state((40.0, 0.0, 420.0), (-2.0, 0.0, -75.0), mass=14000.0)
    target = TerminalTarget((0.0, 0.0, 15.0), (0.0, 0.0, -4.0))
    sol = solver.solve(state, target=target)
    assert sol.lossless_gap < 1e-3
    assert np.linalg.norm(sol.plan.positions[-1] - np.asarray(target.position)) < 0.15


def test_gfold_planner_cold_refresh_skips_warm_start() -> None:
    solver = GfoldSolver(BODY, DRAG, config=GfoldConfig(enforce_glide_slope=True))
    planner = GfoldPlanner(solver)
    planner.start()
    try:
        target = TerminalTarget((0.0, 0.0, 20.0), (0.0, 0.0, -4.0))
        planner.refresh(
            _state((100.0, 0.0, 900.0), (0.0, 0.0, -20.0), mass=24000.0, ut=10.0),
            target=target,
            use_warm_start=False,
        )
        deadline = time.monotonic() + 5.0
        while planner.solve_count < 1 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert planner.solve_count == 1
        planner.refresh(
            _state((90.0, 0.0, 600.0), (0.0, 0.0, -65.0), mass=24000.0, ut=15.0),
            target=target,
            use_warm_start=False,
        )
        deadline = time.monotonic() + 5.0
        while planner.solve_count < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert planner.solve_count == 2
        assert planner.last_error is None
    finally:
        planner.stop()
