"""Closed-loop nonlinear simulation tests for adaptive VTVL Grasshopper missions."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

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
from recovery.types import FlightState, Quaternion, Situation, TorquePair, Vector3  # noqa: E402

G0 = 9.80665

KERBIN_BODY = BodySpec(
    mu=25105024000000.0,
    omega=(1.45842581e-4, 0.0, 0.0),
    body_center=(0.0, 0.0, -1600322.525),
    body_radius=1600322.525,
    surface_gravity=9.80665,
)
ALTS = np.linspace(0.0, 80000.0, 160)
DENS = 1.225 * np.exp(-ALTS / 7000.0)
DENS[-1] = 0.0
KERBIN_DRAG = DragSpec(
    ballistic_coefficient=5503.0,
    density_alts=ALTS,
    density_vals=DENS,
    body_center=KERBIN_BODY.body_center,
    sea_level_radius=1600000.0,
    cd_area=5.115,
)

LUNAR_BODY = BodySpec(
    mu=4.9048695e12,
    omega=(0.0, 0.0, 0.0),
    body_center=(0.0, 0.0, -1737400.0),
    body_radius=1737400.0,
    surface_gravity=1.625,
)


@dataclass(frozen=True)
class VehicleSpec:
    name: str
    body: BodySpec
    drag: DragSpec | None
    mass: float
    dry_mass: float
    avail_thrust: float
    isp: float
    pad_z: float
    vessel_length: float
    moi_perp: float
    rw_torque: float
    eng_torque: float
    min_throttle: float = 0.40
    max_throttle: float = 0.95
    sea_level_radius: float = 1600000.0


VTVL = VehicleSpec(
    name="VTVL",
    body=KERBIN_BODY,
    drag=KERBIN_DRAG,
    mass=28148.0,
    dry_mass=3040.7,
    avail_thrust=432289.0,
    isp=307.5,
    pad_z=6.68,
    vessel_length=11.4,
    moi_perp=1.73e5,
    rw_torque=1000.0,
    eng_torque=3.4e5,
)

HEAVY_BOOSTER = VehicleSpec(
    name="HeavyBooster",
    body=KERBIN_BODY,
    drag=DragSpec(
        ballistic_coefficient=8000.0,
        density_alts=ALTS,
        density_vals=DENS,
        body_center=KERBIN_BODY.body_center,
        sea_level_radius=1600000.0,
        cd_area=10.0,
    ),
    mass=80000.0,
    dry_mass=18000.0,
    avail_thrust=80000.0 * 9.80665 * 1.38,
    isp=295.0,
    pad_z=12.0,
    vessel_length=24.0,
    moi_perp=4.5e6,
    rw_torque=5000.0,
    eng_torque=1.2e6,
    min_throttle=0.45,
)

HOVERSLAM_STAGE = VehicleSpec(
    name="HoverslamStage",
    body=KERBIN_BODY,
    drag=KERBIN_DRAG,
    mass=14000.0,
    dry_mass=3040.7,
    avail_thrust=14000.0 * 9.80665 * 3.15,
    isp=307.5,
    pad_z=6.68,
    vessel_length=11.4,
    moi_perp=8.0e4,
    rw_torque=1000.0,
    eng_torque=3.4e5,
    min_throttle=0.40,
)

LUNAR_LANDER = VehicleSpec(
    name="LunarLander",
    body=LUNAR_BODY,
    drag=None,
    mass=5000.0,
    dry_mass=1500.0,
    avail_thrust=5000.0 * 1.625 * 2.2,
    isp=315.0,
    pad_z=2.5,
    vessel_length=5.0,
    moi_perp=1.2e4,
    rw_torque=300.0,
    eng_torque=2000.0,
    min_throttle=0.40,
)


VTVL_GRIDFIN = VehicleSpec(
    name="VTVLGridFin",
    body=KERBIN_BODY,
    drag=DragSpec(
        ballistic_coefficient=28948.0 / 0.22,
        density_alts=ALTS,
        density_vals=DENS,
        body_center=KERBIN_BODY.body_center,
        sea_level_radius=1600000.0,
        cd_area=0.22,
    ),
    mass=28948.0,
    dry_mass=3840.7,
    avail_thrust=432289.0,
    isp=307.5,
    pad_z=6.79,
    vessel_length=11.4,
    moi_perp=1.857e5,
    rw_torque=1000.0,
    eng_torque=3.4e5,
)


def _make_state(
    veh: VehicleSpec,
    ut: float,
    pos: np.ndarray,
    vel: np.ndarray,
    mass: float,
    nose: np.ndarray,
    throttle: float,
    *,
    surface_altitude: float | None = None,
) -> FlightState:
    surf_alt = float(pos[2]) if surface_altitude is None else float(surface_altitude)
    landed = bool(surf_alt <= veh.pad_z + 0.05 and abs(vel[2]) < 1.0)
    rw = veh.rw_torque
    eng = veh.eng_torque
    return FlightState(
        ut=ut,
        met=ut,
        position=Vector3(float(pos[0]), float(pos[1]), float(pos[2])),
        velocity=Vector3(float(vel[0]), float(vel[1]), float(vel[2])),
        velocity_surface=Vector3(float(vel[0]), float(vel[1]), float(vel[2])),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        angular_velocity=Vector3(0.0, 0.0, 0.0),
        altitude=float(pos[2]),
        surface_altitude=surf_alt,
        mass=mass,
        dry_mass=veh.dry_mass,
        thrust=throttle * veh.avail_thrust,
        available_thrust=veh.avail_thrust,
        max_thrust=veh.avail_thrust,
        max_vacuum_thrust=veh.avail_thrust * 1.06,
        specific_impulse=veh.isp,
        max_acceleration=veh.avail_thrust / mass,
        throttle=throttle,
        situation=Situation.LANDED if landed else Situation.FLYING,
        loaded=True,
        packed=False,
        landed=landed,
        atmosphere_density=1.2 if veh.drag is not None else 0.0,
        atmosphere_depth=80000.0 if veh.drag is not None else 0.0,
        frame=None,
        direction=Vector3(float(nose[0]), float(nose[1]), float(nose[2])),
        available_reaction_wheel_torque=TorquePair(
            Vector3(-rw, -rw * 0.25, -rw), Vector3(rw, rw * 0.25, rw)
        ),
        available_engine_torque=TorquePair(
            Vector3(-eng, 0.0, -eng), Vector3(eng, 0.0, eng)
        ),
        moment_of_inertia=Vector3(veh.moi_perp, veh.moi_perp * 0.2, veh.moi_perp),
    )


def _run_closed_loop(
    veh: VehicleSpec,
    *,
    mode: HopMode,
    altitude: float,
    divert_xy: tuple[float, float] = (100.0, 0.0),
    hover_duration: float = 3.0,
    max_sim_s: float = 140.0,
    tau_att: float | None = None,
    initial_pos: tuple[float, float, float] | None = None,
) -> dict[str, float | int | str | bool]:
    cfg = GrasshopperConfig(
        mode=mode,
        hop_altitude=altitude,
        divert_xy=divert_xy,
        hover_duration=hover_duration,
        propulsion=PropulsionConstraints(
            min_throttle=veh.min_throttle,
            max_throttle=veh.max_throttle,
            max_restarts=1,
        ),
        envelope=FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5),
        vessel_length=veh.vessel_length,
    )
    mission = GrasshopperMission(veh.body, veh.drag, config=cfg)

    launch_xyz = (
        np.array(initial_pos, dtype=float)
        if initial_pos is not None
        else np.array([0.0, 0.0, veh.pad_z], dtype=float)
    )
    launch_ground_z = float(launch_xyz[2]) - veh.pad_z
    pos = launch_xyz.copy()
    vel = np.zeros(3, dtype=float)
    mass = veh.mass
    nose = np.array([0.0, 0.0, 1.0], dtype=float)
    throttle = 0.0
    dt = 0.02
    ut = 0.0
    center = np.asarray(veh.body.body_center, dtype=float)
    omega = np.asarray(veh.body.omega, dtype=float)

    def _radar_alt(p: np.ndarray) -> float:
        near_launch = math.hypot(p[0] - launch_xyz[0], p[1] - launch_xyz[1]) < 100.0
        g_z = launch_ground_z if near_launch else 0.0
        return max(float(p[2]) - g_z, 0.0)

    mission.start(
        _make_state(veh, ut, pos, vel, mass, nose, throttle, surface_altitude=_radar_alt(pos))
    )
    assert mission.derived is not None
    att_lag = mission.derived.capabilities.tau_att if tau_att is None else tau_att

    peak_agl = 0.0
    max_divert = 0.0
    max_body_tilt = 0.0
    min_lit_thr = 1.0
    max_lit_thr = 0.0
    td_recorded = False
    td_miss = float("inf")
    td_vz = float("inf")
    td_vh = float("inf")
    td_tilt = float("inf")

    def wait_for_solve(planner: GfoldPlanner, prev_count: int, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while planner.attempt_count == prev_count and time.monotonic() < deadline:
            time.sleep(0.005)

    try:
        assert mission._ascent is not None  # noqa: SLF001
        assert mission._descent is not None  # noqa: SLF001
        wait_for_solve(mission._ascent, 0)  # noqa: SLF001
        last_asc_solves = mission._ascent.attempt_count  # noqa: SLF001
        last_des_solves = mission._descent.attempt_count  # noqa: SLF001
        last_phase = mission.phase

        for tick in range(int(max_sim_s / dt)):
            state = _make_state(
                veh, ut, pos, vel, mass, nose, throttle, surface_altitude=_radar_alt(pos)
            )
            cmd = mission.step(state, dt=dt)

            if cmd.phase != last_phase:
                if cmd.phase == HopPhase.APEX_HOVER:
                    wait_for_solve(mission._descent, last_des_solves)  # noqa: SLF001
                    last_des_solves = mission._descent.attempt_count  # noqa: SLF001
                last_phase = cmd.phase

            if cmd.engine_lit:
                assert veh.min_throttle - 1e-9 <= cmd.throttle <= veh.max_throttle + 1e-9
                min_lit_thr = min(min_lit_thr, cmd.throttle)
                max_lit_thr = max(max_lit_thr, cmd.throttle)
            else:
                assert cmd.throttle == 0.0

            assert cmd.guarded.tilt_deg <= 15.0 + 1e-9
            throttle = cmd.throttle
            cmd_nose = np.asarray(cmd.nose, dtype=float)
            nose = nose + (dt / max(att_lag, dt)) * (cmd_nose - nose)
            nose = nose / float(np.linalg.norm(nose))
            max_body_tilt = max(max_body_tilt, tilt_angle_deg(nose))

            def accel(
                r: np.ndarray,
                v: np.ndarray,
                m: float,
                th: float = throttle,
                ns: np.ndarray = nose,
            ) -> np.ndarray:
                d = r - center
                dist = float(np.linalg.norm(d))
                g = -veh.body.mu * d / (dist * dist * dist)
                rot = -2.0 * np.cross(omega, v) - np.cross(omega, np.cross(omega, d))
                drag_a = np.zeros(3, dtype=float)
                if veh.drag is not None and veh.drag.cd_area is not None:
                    alt = dist - veh.drag.sea_level_radius
                    rho = float(
                        np.interp(
                            max(alt, 0.0),
                            veh.drag.density_alts,
                            veh.drag.density_vals,
                        )
                    )
                    spd = float(np.linalg.norm(v))
                    drag_a = -0.5 * rho * veh.drag.cd_area * spd * v / m
                thr_a = (th * veh.avail_thrust / m) * ns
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
            mass = max(mass - (throttle * veh.avail_thrust / (veh.isp * G0)) * dt, veh.dry_mass)
            ut += dt

            if pos[2] <= veh.pad_z:
                if not td_recorded and ut > 5.0:
                    td_recorded = True
                    td_miss = float(math.hypot(pos[0], pos[1]))
                    td_vz = float(vel[2])
                    td_vh = float(math.hypot(vel[0], vel[1]))
                    td_tilt = tilt_angle_deg(nose)
                pos[2] = veh.pad_z
                if vel[2] < 0.0:
                    vel[:] = 0.0

            peak_agl = max(peak_agl, float(pos[2]) - veh.pad_z)
            max_divert = max(max_divert, float(math.hypot(pos[0], pos[1])))

            if cmd.done:
                break

            if tick % 25 == 0:
                if cmd.phase == HopPhase.ASCENT_DIVERT:
                    wait_for_solve(mission._ascent, last_asc_solves, 0.5)  # noqa: SLF001
                    last_asc_solves = mission._ascent.attempt_count  # noqa: SLF001
                elif cmd.phase in (
                    HopPhase.COAST,
                    HopPhase.APEX_HOVER,
                    HopPhase.POWERED_DESCENT,
                ):
                    wait_for_solve(mission._descent, last_des_solves, 0.5)  # noqa: SLF001
                    last_des_solves = mission._descent.attempt_count  # noqa: SLF001

        return {
            "phase": mission.phase.value,
            "restarts": mission.restarts_used,
            "peak_agl": peak_agl,
            "max_divert": max_divert,
            "td_recorded": td_recorded,
            "td_miss": td_miss,
            "td_vz": td_vz,
            "td_vh": td_vh,
            "td_tilt": td_tilt,
            "max_body_tilt": max_body_tilt,
            "min_lit_thr": min_lit_thr,
            "max_lit_thr": max_lit_thr,
            "end_z": float(pos[2]),
        }
    finally:
        mission.close()


def _assert_clean_landing(
    res: dict[str, float | int | str | bool],
    *,
    expected_restarts: int,
    alt_target: float,
    alt_tol: float = 60.0,
    max_miss: float = 3.0,
    max_td_vz: float = 1.2,
    max_td_vh: float = 1.0,
    max_td_tilt: float = 2.5,
) -> None:
    assert res["phase"] == HopPhase.COMPLETE.value, f"ended in {res}"
    assert res["restarts"] == expected_restarts, f"restarts {res}"
    assert res["td_recorded"], f"never touched down: {res}"
    assert abs(float(res["peak_agl"]) - alt_target) <= alt_tol, f"peak_agl {res}"
    assert float(res["td_miss"]) < max_miss, f"td_miss {res}"
    assert abs(float(res["td_vz"])) < max_td_vz, f"td_vz {res}"
    assert float(res["td_vh"]) < max_td_vh, f"td_vh {res}"
    assert float(res["td_tilt"]) < max_td_tilt, f"td_tilt {res}"
    assert float(res["max_body_tilt"]) <= 15.0 + 1e-6, f"max_body_tilt {res}"


def test_continuous_hop_closed_loop_simulation() -> None:
    """350 m / 100 m continuous hop on VTVL."""
    res = _run_closed_loop(VTVL, mode=HopMode.CONTINUOUS, altitude=350.0, divert_xy=(100.0, 0.0))
    _assert_clean_landing(res, expected_restarts=0, alt_target=350.0, alt_tol=20.0)


def test_continuous_1km_hop_closed_loop_simulation() -> None:
    """1000 m / 100 m continuous hop on VTVL."""
    res = _run_closed_loop(
        VTVL, mode=HopMode.CONTINUOUS, altitude=1000.0, divert_xy=(100.0, 0.0), max_sim_s=150.0
    )
    _assert_clean_landing(res, expected_restarts=0, alt_target=1000.0, alt_tol=35.0)


def test_coast_relight_350m_closed_loop_simulation() -> None:
    """350 m / 100 m coast-relight hop lands accurately with 1 restart."""
    res = _run_closed_loop(
        VTVL, mode=HopMode.COAST_RELIGHT, altitude=350.0, divert_xy=(100.0, 0.0), max_sim_s=120.0
    )
    _assert_clean_landing(res, expected_restarts=1, alt_target=350.0, alt_tol=40.0)


def test_coast_relight_1km_closed_loop_simulation() -> None:
    """1000 m / 100 m coast-relight hop lands accurately with 1 restart."""
    res = _run_closed_loop(
        VTVL, mode=HopMode.COAST_RELIGHT, altitude=1000.0, divert_xy=(100.0, 0.0), max_sim_s=150.0
    )
    _assert_clean_landing(res, expected_restarts=1, alt_target=1000.0, alt_tol=60.0)


def test_adaptive_heavy_booster_1km_coast_relight() -> None:
    """Heavy low-TWR high-MOI booster adapts automatically with zero manual gain tuning."""
    res = _run_closed_loop(
        HEAVY_BOOSTER,
        mode=HopMode.COAST_RELIGHT,
        altitude=1000.0,
        divert_xy=(100.0, 0.0),
        max_sim_s=180.0,
        tau_att=0.45,
    )
    _assert_clean_landing(res, expected_restarts=1, alt_target=1000.0, alt_tol=80.0)


def test_adaptive_hoverslam_stage_1km_coast_relight() -> None:
    """High-TWR hoverslam stage (TWR_min > 1.0, cannot hover) lands with 1 restart."""
    res = _run_closed_loop(
        HOVERSLAM_STAGE,
        mode=HopMode.COAST_RELIGHT,
        altitude=1000.0,
        divert_xy=(60.0, 0.0),
        max_sim_s=150.0,
    )
    _assert_clean_landing(
        res,
        expected_restarts=1,
        alt_target=1000.0,
        alt_tol=80.0,
        max_td_vz=2.0,
    )


def test_adaptive_lunar_lander_1km_coast_relight() -> None:
    """Low-gravity vacuum lunar lander (g = 1.625 m/s²) adapts automatically."""
    res = _run_closed_loop(
        LUNAR_LANDER,
        mode=HopMode.COAST_RELIGHT,
        altitude=1000.0,
        divert_xy=(100.0, 0.0),
        max_sim_s=200.0,
    )
    _assert_clean_landing(res, expected_restarts=1, alt_target=1000.0, alt_tol=80.0)


def test_coast_relight_5km_closed_loop_simulation() -> None:
    """5000 m / 100 m coast-relight hop on grid-fin VTVL lands cleanly with 1 restart."""
    res = _run_closed_loop(
        VTVL_GRIDFIN,
        mode=HopMode.COAST_RELIGHT,
        altitude=5000.0,
        divert_xy=(100.0, 0.0),
        max_sim_s=200.0,
    )
    _assert_clean_landing(res, expected_restarts=1, alt_target=5000.0, alt_tol=150.0)


def test_point_to_point_lz3_10km_coast_relight() -> None:
    """10 km point-to-point Launchpad -> LZ3 hop with elevation delta lands cleanly."""
    res = _run_closed_loop(
        VTVL_GRIDFIN,
        mode=HopMode.COAST_RELIGHT,
        altitude=10000.0,
        divert_xy=(0.0, 0.0),
        max_sim_s=260.0,
        initial_pos=(1027.0, -765.0, 11.72),
    )
    _assert_clean_landing(
        res,
        expected_restarts=1,
        alt_target=10000.0,
        alt_tol=200.0,
        max_td_vz=1.5,
    )


def test_coast_holds_retrograde_and_triggers_attitude_divergence_relight() -> None:
    """High-altitude descending coast holds retrograde and relights on divergence."""
    from recovery.guidance.gfold import GfoldSolution
    from recovery.guidance.plan import Plan

    cfg = GrasshopperConfig(
        mode=HopMode.COAST_RELIGHT,
        hop_altitude=5000.0,
        divert_xy=(100.0, 0.0),
        propulsion=PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1),
        envelope=FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5),
        vessel_length=VTVL_GRIDFIN.vessel_length,
    )
    mission = GrasshopperMission(VTVL_GRIDFIN.body, VTVL_GRIDFIN.drag, config=cfg)

    class _StubDescent:
        def __init__(self, sol: GfoldSolution) -> None:
            self._sol = sol
            self.last_error: str | None = None

        def reset(self) -> None:
            pass

        def start(self) -> None:
            pass

        def stop(self) -> None:
            pass

        def refresh(self, *args: object, **kwargs: object) -> None:
            pass

        def latest_plan(self) -> Plan | None:
            return self._sol.plan

        def latest_solution(self) -> GfoldSolution | None:
            return self._sol

    tilt_rad = math.radians(12.0)
    plan = Plan(
        t0_ut=10.0,
        times=np.array([0.0, 25.0], dtype=float),
        positions=np.array([[100.0, 0.0, 4000.0], [90.0, 0.0, 3900.0]], dtype=float),
        velocities=np.array([[-10.0, 0.0, -80.0], [-10.0, 0.0, -70.0]], dtype=float),
        thrusts=np.array(
            [
                [
                    math.sin(tilt_rad) * 200000.0,
                    0.0,
                    math.cos(tilt_rad) * 200000.0,
                ],
                [0.0, 0.0, 200000.0],
            ],
            dtype=float,
        ),
        masses=np.array([22000.0, 21900.0], dtype=float),
    )
    stub_sol = GfoldSolution(
        plan=plan,
        tf=40.0,
        fuel_used=500.0,
        lossless_gap=0.0,
        solve_time_ms=10.0,
        solver_name="STUB",
        slack_violation=0.0,
    )
    stub_descent = _StubDescent(stub_sol)
    mission._descent = stub_descent  # type: ignore[assignment]
    mission._injected_descent = stub_descent  # type: ignore[assignment]

    pad_state = _make_state(
        VTVL_GRIDFIN,
        0.0,
        np.array([0.0, 0.0, VTVL_GRIDFIN.pad_z]),
        np.zeros(3),
        VTVL_GRIDFIN.mass,
        np.array([0.0, 0.0, 1.0]),
        0.0,
    )
    try:
        mission.start(pad_state)
        cmd_pad = mission.step(pad_state, dt=0.02)
        assert cmd_pad.phase == HopPhase.PAD_CLEAR
        assert cmd_pad.brakes is False

        mission._phase = HopPhase.COAST  # noqa: SLF001

        # Across apogee with nonzero horizontal velocity, aero nose stays upright.
        from recovery.guidance.grasshopper import _coast_aero_nose

        apogee_nose = _coast_aero_nose(
            np.array([14.0, 0.0, 0.5], dtype=float), max_tilt_deg=13.4
        )
        assert apogee_nose == (0.0, 0.0, 1.0)

        # High-speed upward coast far from apogee keeps aero brakes stowed.
        vel_up = np.array([0.0, 0.0, 120.0], dtype=float)
        pos_up = np.array([0.0, 0.0, VTVL_GRIDFIN.pad_z + 3500.0], dtype=float)
        up_state = _make_state(
            VTVL_GRIDFIN, 5.0, pos_up, vel_up, 22000.0, np.array([0.0, 0.0, 1.0]), 0.0
        )
        cmd_up = mission.step(up_state, dt=0.02)
        assert cmd_up.phase == HopPhase.COAST
        assert cmd_up.brakes is False

        # Well above relight altitude with small sideways drift: must hold
        # retrograde (-x opposing vx=+10), not +12 deg plan thrust, and deploy brakes.
        vel = np.array([10.0, 0.0, -80.0], dtype=float)
        retro = -vel / float(np.linalg.norm(vel))
        pos = np.array([0.0, 0.0, VTVL_GRIDFIN.pad_z + 4000.0], dtype=float)
        coast_state = _make_state(VTVL_GRIDFIN, 10.0, pos, vel, 22000.0, retro, 0.0)
        cmd = mission.step(coast_state, dt=1.0)
        assert cmd.phase == HopPhase.COAST
        assert not cmd.engine_lit
        assert cmd.brakes is True
        assert cmd.nose[0] < -0.05
        assert abs(cmd.guarded.tilt_deg - tilt_angle_deg(retro)) < 1.0

        # Large attitude divergence near cmd_max_tilt_deg must trigger Gate 5 relight.
        assert mission.derived is not None
        bad_tilt = math.radians(mission.derived.cmd_max_tilt_deg + 0.5)
        bad_nose = np.array([math.sin(bad_tilt), 0.0, math.cos(bad_tilt)], dtype=float)
        bad_state = _make_state(VTVL_GRIDFIN, 10.5, pos, vel, 22000.0, bad_nose, 0.0)
        cmd_div = mission.step(bad_state, dt=0.02)
        assert cmd_div.phase == HopPhase.POWERED_DESCENT
        assert cmd_div.engine_lit
        assert cmd_div.brakes is True
        assert cmd_div.restarts_used == 1
    finally:
        mission.close()


def test_powered_descent_braking_floor_and_terminal_upward_abort() -> None:
    """Braking floor overrides low-throttle plans; upward escape aborts terminal."""
    from recovery.guidance.gfold import GfoldSolution
    from recovery.guidance.plan import Plan

    cfg = GrasshopperConfig(
        mode=HopMode.COAST_RELIGHT,
        hop_altitude=10000.0,
        divert_xy=(0.0, 0.0),
        propulsion=PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1),
        envelope=FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5),
        vessel_length=VTVL_GRIDFIN.vessel_length,
    )
    mission = GrasshopperMission(VTVL_GRIDFIN.body, VTVL_GRIDFIN.drag, config=cfg)

    class _StubPlanner:
        def __init__(self, sol: GfoldSolution) -> None:
            self._sol = sol
            self.last_error: str | None = None

        def reset(self) -> None:
            pass

        def start(self) -> None:
            pass

        def stop(self) -> None:
            pass

        def refresh(self, *args: object, **kwargs: object) -> None:
            pass

        def latest_plan(self) -> Plan | None:
            return self._sol.plan

        def latest_solution(self) -> GfoldSolution | None:
            return self._sol

    low_thrust = 0.50 * VTVL_GRIDFIN.avail_thrust
    plan = Plan(
        t0_ut=100.0,
        times=np.array([0.0, 20.0], dtype=float),
        positions=np.array([[0.0, 0.0, 1500.0], [0.0, 0.0, 20.0]], dtype=float),
        velocities=np.array([[0.0, 0.0, -170.0], [0.0, 0.0, -5.0]], dtype=float),
        thrusts=np.array([[0.0, 0.0, low_thrust], [0.0, 0.0, low_thrust]], dtype=float),
        masses=np.array([20500.0, 18500.0], dtype=float),
    )
    stub = _StubPlanner(
        GfoldSolution(
            plan=plan,
            tf=20.0,
            fuel_used=2000.0,
            lossless_gap=0.0,
            solve_time_ms=5.0,
            solver_name="STUB",
            slack_violation=0.0,
        )
    )
    mission._descent = stub  # type: ignore[assignment]
    mission._injected_descent = stub  # type: ignore[assignment]
    pad_state = _make_state(
        VTVL_GRIDFIN,
        0.0,
        np.array([0.0, 0.0, VTVL_GRIDFIN.pad_z]),
        np.zeros(3),
        VTVL_GRIDFIN.mass,
        np.array([0.0, 0.0, 1.0]),
        0.0,
    )
    try:
        mission.start(pad_state)
        mission._phase = HopPhase.POWERED_DESCENT  # noqa: SLF001
        mission._active_plan = plan  # noqa: SLF001

        fast_state = _make_state(
            VTVL_GRIDFIN,
            100.0,
            np.array([0.0, 0.0, VTVL_GRIDFIN.pad_z + 1500.0]),
            np.array([0.0, 0.0, -170.0]),
            20500.0,
            np.array([0.0, 0.0, 1.0]),
            0.50,
        )
        cmd_brake = mission.step(fast_state, dt=0.5)
        assert cmd_brake.phase == HopPhase.POWERED_DESCENT
        assert cmd_brake.throttle > 0.85

        mission._phase = HopPhase.TERMINAL_TOUCHDOWN  # noqa: SLF001
        bounce_state = _make_state(
            VTVL_GRIDFIN,
            101.0,
            np.array([0.0, 0.0, VTVL_GRIDFIN.pad_z + 0.5]),
            np.array([0.0, 0.0, 3.5]),
            18000.0,
            np.array([0.0, 0.0, 1.0]),
            0.40,
        )
        cmd_abort = mission.step(bounce_state, dt=0.02)
        assert cmd_abort.phase == HopPhase.ABORT
        assert not cmd_abort.engine_lit
        assert cmd_abort.throttle == 0.0
    finally:
        mission.close()
