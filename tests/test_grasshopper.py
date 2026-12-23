"""Closed-loop nonlinear simulation test for the VTVL Grasshopper mission."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

pytest.importorskip("cvxpy")

from recovery.guidance import (  # noqa: E402
    FlightEnvelope,
    GfoldPlanner,
    GrasshopperConfig,
    GrasshopperMission,
    HopMode,
    HopPhase,
    PropulsionConstraints,
    tilt_angle_deg,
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
G0 = 9.80665
AVAIL_THRUST = 432289.0
ISP = 307.5
PAD_Z = 6.68
DRY_MASS = 3040.7


def _make_state(
    ut: float,
    pos: np.ndarray,
    vel: np.ndarray,
    mass: float,
    nose: np.ndarray,
    throttle: float,
) -> FlightState:
    landed = bool(pos[2] <= PAD_Z + 0.05 and abs(vel[2]) < 1.0)
    return FlightState(
        ut=ut,
        met=ut,
        position=Vector3(float(pos[0]), float(pos[1]), float(pos[2])),
        velocity=Vector3(float(vel[0]), float(vel[1]), float(vel[2])),
        velocity_surface=Vector3(float(vel[0]), float(vel[1]), float(vel[2])),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=float(pos[2]) + 322.5,
        surface_altitude=float(pos[2]),
        mass=mass,
        dry_mass=DRY_MASS,
        thrust=throttle * AVAIL_THRUST,
        available_thrust=AVAIL_THRUST,
        max_thrust=AVAIL_THRUST,
        max_vacuum_thrust=459670.0,
        specific_impulse=ISP,
        max_acceleration=AVAIL_THRUST / mass,
        throttle=throttle,
        situation=Situation.LANDED if landed else Situation.FLYING,
        loaded=True,
        packed=False,
        landed=landed,
        atmosphere_density=1.2,
        atmosphere_depth=80000.0,
        frame=None,
        direction=Vector3(float(nose[0]), float(nose[1]), float(nose[2])),
    )


def test_continuous_hop_closed_loop_simulation() -> None:
    """Full nonlinear RK4 + attitude-lag simulation of the 350 m / 100 m hop."""
    cfg = GrasshopperConfig(
        mode=HopMode.CONTINUOUS,
        hop_altitude=350.0,
        divert_xy=(100.0, 0.0),
        hover_duration=3.0,
        propulsion=PropulsionConstraints(min_throttle=0.40, max_throttle=0.95),
        envelope=FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5),
    )
    mission = GrasshopperMission(BODY, DRAG, config=cfg)

    pos = np.array([0.0, 0.0, PAD_Z], dtype=float)
    vel = np.zeros(3, dtype=float)
    mass = 28148.0
    nose = np.array([0.0, 0.0, 1.0], dtype=float)
    throttle = 0.0
    dt = 0.02
    tau_att = 0.25
    ut = 0.0
    center = np.asarray(BODY.body_center, dtype=float)
    omega = np.asarray(BODY.omega, dtype=float)

    state = _make_state(ut, pos, vel, mass, nose, throttle)
    mission.start(state)

    peak_agl = 0.0
    max_divert = 0.0
    max_body_tilt = 0.0
    max_cmd_tilt = 0.0
    min_lit_thr = 1.0
    max_lit_thr = 0.0
    td_recorded = False
    td_miss = float("inf")
    td_vz = float("inf")
    td_tilt = float("inf")

    try:
        # Let the background solver keep pace with simulated time (mimics real-time KSP).
        def wait_for_solve(
            planner: GfoldPlanner, prev_count: int, timeout: float = 2.0
        ) -> None:
            deadline = time.monotonic() + timeout
            while planner.solve_count == prev_count and time.monotonic() < deadline:
                time.sleep(0.005)

        wait_for_solve(mission._ascent, 0)  # noqa: SLF001
        last_asc_solves = mission._ascent.solve_count  # noqa: SLF001
        last_des_solves = mission._descent.solve_count  # noqa: SLF001
        last_phase = mission.phase

        for tick in range(int(90.0 / dt)):
            state = _make_state(ut, pos, vel, mass, nose, throttle)
            cmd = mission.step(state, dt=dt)

            if cmd.phase != last_phase:
                if cmd.phase == HopPhase.APEX_HOVER:
                    wait_for_solve(mission._descent, last_des_solves)  # noqa: SLF001
                    last_des_solves = mission._descent.solve_count  # noqa: SLF001
                last_phase = cmd.phase

            if cmd.engine_lit:
                assert 0.40 - 1e-9 <= cmd.throttle <= 0.95 + 1e-9
                min_lit_thr = min(min_lit_thr, cmd.throttle)
                max_lit_thr = max(max_lit_thr, cmd.throttle)
            else:
                assert cmd.throttle == 0.0

            max_cmd_tilt = max(max_cmd_tilt, cmd.guarded.tilt_deg)
            assert cmd.guarded.tilt_deg <= 15.0 + 1e-9

            throttle = cmd.throttle
            # First-order attitude lag mimicking KSP AutoPilot response
            cmd_nose = np.asarray(cmd.nose, dtype=float)
            nose = nose + (dt / tau_att) * (cmd_nose - nose)
            nose = nose / float(np.linalg.norm(nose))
            max_body_tilt = max(max_body_tilt, tilt_angle_deg(nose))

            # Nonlinear rotating-planet + drag + thrust step (RK4 on v, r)
            def accel(
                r: np.ndarray,
                v: np.ndarray,
                m: float,
                th: float = throttle,
                ns: np.ndarray = nose,
            ) -> np.ndarray:
                d = r - center
                dist = float(np.linalg.norm(d))
                g = -BODY.mu * d / (dist * dist * dist)
                rot = -2.0 * np.cross(omega, v) - np.cross(omega, np.cross(omega, d))
                alt = dist - 1600000.0
                rho = float(np.interp(max(alt, 0.0), ALTS, DENS))
                spd = float(np.linalg.norm(v))
                drag_a = -0.5 * rho * 5.115 * spd * v / m
                thr_a = (th * AVAIL_THRUST / m) * ns
                return g + rot + drag_a + thr_a

            a1 = accel(pos, vel, mass)
            p2, v2 = pos + 0.5 * dt * vel, vel + 0.5 * dt * a1
            a2 = accel(p2, v2, mass)
            p3, v3 = pos + 0.5 * dt * v2, vel + 0.5 * dt * a2
            a3 = accel(p3, v3, mass)
            p4, v4 = pos + dt * v3, vel + dt * a3
            a4 = accel(p4, v4, mass)

            pos = pos + (dt / 6.0) * (vel + 2.0 * v2 + 2.0 * v3 + v4)
            vel = vel + (dt / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
            mass = max(mass - (throttle * AVAIL_THRUST / (ISP * G0)) * dt, DRY_MASS)
            ut += dt

            if pos[2] <= PAD_Z:
                if not td_recorded and ut > 10.0:
                    td_recorded = True
                    td_miss = float(math.hypot(pos[0], pos[1]))
                    td_vz = float(vel[2])
                    td_tilt = tilt_angle_deg(nose)
                pos[2] = PAD_Z
                if vel[2] < 0.0:
                    vel[:] = 0.0

            peak_agl = max(peak_agl, float(pos[2]) - PAD_Z)
            max_divert = max(max_divert, float(math.hypot(pos[0], pos[1])))

            if cmd.done:
                break
            # Yield at replan boundaries so simulated time tracks real-time MPC.
            if tick % 25 == 0:
                if cmd.phase == HopPhase.ASCENT_DIVERT:
                    wait_for_solve(mission._ascent, last_asc_solves, 0.5)  # noqa: SLF001
                    last_asc_solves = mission._ascent.solve_count  # noqa: SLF001
                elif cmd.phase in (HopPhase.APEX_HOVER, HopPhase.POWERED_DESCENT):
                    wait_for_solve(mission._descent, last_des_solves, 0.5)  # noqa: SLF001
                    last_des_solves = mission._descent.solve_count  # noqa: SLF001

        assert mission.phase == HopPhase.COMPLETE, f"ended in {mission.phase} at z={pos[2]:.1f}"
        assert mission.restarts_used == 0
        assert 335.0 <= peak_agl <= 365.0
        assert 95.0 <= max_divert <= 110.0
        assert td_recorded
        assert td_miss < 3.0, f"touchdown miss {td_miss:.2f} m"
        assert abs(td_vz) < 1.2, f"touchdown vz {td_vz:.2f} m/s"
        assert td_tilt < 2.5, f"touchdown tilt {td_tilt:.2f} deg"
        assert max_body_tilt <= 15.0 + 1e-6, f"body tilt {max_body_tilt:.2f} deg"
        assert min_lit_thr >= 0.40 - 1e-9
        assert max_lit_thr <= 0.95 + 1e-9
    finally:
        mission.close()


def test_coast_relight_mode_single_restart() -> None:
    """COAST_RELIGHT cuts engine during coast and performs exactly 1 relight."""
    cfg = GrasshopperConfig(
        mode=HopMode.COAST_RELIGHT,
        hop_altitude=350.0,
        divert_xy=(50.0, 0.0),
        propulsion=PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1),
        envelope=FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5),
    )
    mission = GrasshopperMission(BODY, DRAG, config=cfg)
    pos = np.array([0.0, 0.0, PAD_Z], dtype=float)
    vel = np.array([0.0, 0.0, 30.0], dtype=float)
    nose = np.array([0.0, 0.0, 1.0], dtype=float)
    mission.start(_make_state(0.0, pos, vel, 26000.0, nose, 0.0))
    try:
        # Advance past pad clear and reach apex -> enters COAST with throttle 0.
        clear_state = _make_state(
            1.0, np.array([0.0, 0.0, 40.0]), vel, 25900.0, nose, 0.8
        )
        cmd_clear = mission.step(clear_state, dt=0.02)
        assert cmd_clear.phase == HopPhase.ASCENT_DIVERT

        apex_state = _make_state(
            10.0, np.array([50.0, 0.0, PAD_Z + 350.0]), np.zeros(3), 25000.0, nose, 0.5
        )
        cmd_coast = mission.step(apex_state, dt=0.02)
        assert cmd_coast.phase == HopPhase.COAST
        assert not cmd_coast.engine_lit
        assert cmd_coast.throttle == 0.0
        assert mission.restarts_used == 0

        # Wait for descent planner to solve from the coast state.
        deadline = time.monotonic() + 5.0
        while mission._descent.latest_plan() is None and time.monotonic() < deadline:  # noqa: SLF001
            time.sleep(0.01)
        assert mission._descent.latest_plan() is not None  # noqa: SLF001

        # Descend below 85% apex -> single relight into POWERED_DESCENT.
        cmd_relight = mission.step(
            _make_state(
                15.0,
                np.array([50.0, 0.0, PAD_Z + 250.0]),
                np.array([0.0, 0.0, -20.0]),
                25000.0,
                nose,
                0.0,
            ),
            dt=0.02,
        )
        assert cmd_relight.phase == HopPhase.POWERED_DESCENT
        assert cmd_relight.engine_lit
        assert 0.40 <= cmd_relight.throttle <= 0.95
        assert mission.restarts_used == 1
    finally:
        mission.close()
