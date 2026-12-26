"""Closed-loop nonlinear simulation tests for adaptive VTVL Grasshopper missions."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np
import pytest

pytest.importorskip("openscvx")

from recovery.guidance import (  # noqa: E402
    FlightEnvelope,
    PropulsionConstraints,
    tilt_angle_deg,
)
from recovery.missions import (  # noqa: E402
    GrasshopperConfig,
    GrasshopperMission,
    HopMode,
    HopPhase,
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

NEW_SHEPARD_VTVL = VehicleSpec(
    name="NewShepardVTVL",
    body=KERBIN_BODY,
    drag=DragSpec(
        ballistic_coefficient=88822.8 / 2.5,
        density_alts=ALTS,
        density_vals=DENS,
        body_center=KERBIN_BODY.body_center,
        sea_level_radius=1600000.0,
        cd_area=2.5,
    ),
    mass=88822.8,
    dry_mass=20133.1,
    avail_thrust=2024572.5,
    isp=334.0,
    pad_z=20.80,
    vessel_length=41.31,
    moi_perp=9.17e6,
    rw_torque=30000.0,
    eng_torque=2.62e6,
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
    center_thrust_fraction: float | None = None,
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
        center_thrust_fraction=center_thrust_fraction,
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
    att_lag = mission.derived.tuning.capabilities.tau_att if tau_att is None else tau_att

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
    center_only = False
    used_center_engine = False

    def _active_veh() -> VehicleSpec:
        if center_only and center_thrust_fraction is not None:
            return replace(
                veh,
                avail_thrust=veh.avail_thrust * center_thrust_fraction,
                eng_torque=veh.eng_torque * center_thrust_fraction,
            )
        return veh

    try:
        mission.wait_planners_idle()

        for _tick in range(int(max_sim_s / dt)):
            cur_veh = _active_veh()
            state = _make_state(
                cur_veh, ut, pos, vel, mass, nose, throttle, surface_altitude=_radar_alt(pos)
            )
            cmd = mission.step(state, dt=dt)
            mission.wait_planners_idle()
            if cmd.center_engine_only and not center_only:
                center_only = True
                used_center_engine = True
                cur_veh = _active_veh()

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

            cur_avail = cur_veh.avail_thrust

            def accel(
                r: np.ndarray,
                v: np.ndarray,
                m: float,
                th: float = throttle,
                ns: np.ndarray = nose,
                avail_t: float = cur_avail,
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
                thr_a = (th * avail_t / m) * ns
                return np.asarray(g + rot + drag_a + thr_a, dtype=float)

            a1 = accel(pos, vel, mass)
            p2, v2 = pos + 0.5 * dt * vel, vel + 0.5 * dt * a1
            a2 = accel(p2, v2, mass)
            p3, v3 = pos + 0.5 * dt * v2, vel + 0.5 * dt * a2
            a3 = accel(p3, v3, mass)
            p4, v4 = pos + dt * v3, vel + dt * a3
            a4 = accel(p4, v4, mass)

            pos = pos + (dt / 6.0) * (vel + 2.0 * v2 + 2.0 * v3 + v4)
            vel = vel + (dt / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4)
            mass = max(mass - (throttle * cur_avail / (veh.isp * G0)) * dt, veh.dry_mass)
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
            "used_center_engine": used_center_engine,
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
        max_td_vh=1.5,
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
    from recovery.guidance.plan import Plan
    from recovery.guidance.planning.pdg import PdgSolution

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
        def __init__(self, sol: PdgSolution) -> None:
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

        def wait_idle(self, timeout: float = 5.0) -> bool:
            del timeout
            return True

        def latest_plan(self) -> Plan | None:
            return self._sol.plan

        def latest_solution(self) -> PdgSolution | None:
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
    stub_sol = PdgSolution(
        plan=plan,
        tf=40.0,
        fuel_used=500.0,
        solve_time_ms=10.0,
        solver_name="STUB",
        slack_violation=0.0,
    )
    stub_descent = _StubDescent(stub_sol)
    mission = GrasshopperMission(
        VTVL_GRIDFIN.body,
        VTVL_GRIDFIN.drag,
        config=cfg,
        descent_planner=stub_descent,  # type: ignore[arg-type]
    )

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
        from recovery.guidance.control.tracking import coast_aero_nose

        apogee_nose = coast_aero_nose(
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
        bad_tilt = math.radians(mission.derived.tuning.cmd_max_tilt_deg + 0.5)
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
    from recovery.guidance.plan import Plan
    from recovery.guidance.planning.pdg import PdgSolution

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
        def __init__(self, sol: PdgSolution) -> None:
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

        def wait_idle(self, timeout: float = 5.0) -> bool:
            del timeout
            return True

        def latest_plan(self) -> Plan | None:
            return self._sol.plan

        def latest_solution(self) -> PdgSolution | None:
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
        PdgSolution(
            plan=plan,
            tf=20.0,
            fuel_used=2000.0,
            solve_time_ms=5.0,
            solver_name="STUB",
            slack_violation=0.0,
        )
    )
    mission = GrasshopperMission(
        VTVL_GRIDFIN.body,
        VTVL_GRIDFIN.drag,
        config=cfg,
        descent_planner=stub,  # type: ignore[arg-type]
    )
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
        from recovery.guidance.modes import LandingStage

        mission.start(pad_state)
        assert mission.landing is not None
        mission._phase = HopPhase.POWERED_DESCENT  # noqa: SLF001
        mission.landing.enter(LandingStage.POWERED_DESCENT, pad_state, active_plan=plan)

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


def test_orbital_booster_10km_lz3_3_to_1_landing() -> None:
    """Full-tank orbital booster performs 10 km Launchpad -> LZ3 with 3->1 cutoff."""
    res = _run_closed_loop(
        NEW_SHEPARD_VTVL,
        mode=HopMode.COAST_RELIGHT,
        altitude=10000.0,
        divert_xy=(0.0, 0.0),
        max_sim_s=280.0,
        initial_pos=(1038.0, -752.0, 26.36),
        center_thrust_fraction=1.0 / 3.0,
    )
    assert res["used_center_engine"] is True, f"expected 3->1 cutoff: {res}"
    _assert_clean_landing(
        res,
        expected_restarts=1,
        alt_target=10000.0,
        alt_tol=250.0,
        max_td_vz=1.2,
    )


def test_orbital_booster_light_return_1_engine_landing() -> None:
    """Light return mass switches to center engine in COAST before relight."""
    light = replace(NEW_SHEPARD_VTVL, mass=48000.0)
    res = _run_closed_loop(
        light,
        mode=HopMode.COAST_RELIGHT,
        altitude=1000.0,
        divert_xy=(60.0, 0.0),
        max_sim_s=180.0,
        center_thrust_fraction=1.0 / 3.0,
    )
    assert res["used_center_engine"] is True, f"expected Tier-1 cutoff: {res}"
    _assert_clean_landing(
        res,
        expected_restarts=1,
        alt_target=1000.0,
        alt_tol=80.0,
        max_td_vz=1.2,
    )


def test_orbital_booster_heavy_no_premature_center_cutoff() -> None:
    """Heavy 1 km hop stays on all 3 engines and never starves thrust."""
    res = _run_closed_loop(
        NEW_SHEPARD_VTVL,
        mode=HopMode.COAST_RELIGHT,
        altitude=1000.0,
        divert_xy=(0.0, 0.0),
        max_sim_s=180.0,
        center_thrust_fraction=1.0 / 3.0,
    )
    assert res["used_center_engine"] is False, f"unexpected cutoff while heavy: {res}"
    _assert_clean_landing(
        res,
        expected_restarts=1,
        alt_target=1000.0,
        alt_tol=100.0,
        max_td_vz=2.0,
    )


def test_orbital_booster_high_q_prograde_and_descent_funnel_cap() -> None:
    """Verify physics-derived entry tilt, high-q prograde hold, and descent funnel cap."""
    from recovery.guidance.plan import Plan
    from recovery.guidance.planning.pdg import PdgSolution
    from recovery.missions.hop_sizing import derive_mission_params

    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0)
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1)

    ns_cfg = GrasshopperConfig(
        mode=HopMode.COAST_RELIGHT,
        hop_altitude=10000.0,
        divert_xy=(0.0, 0.0),
        propulsion=prop,
        envelope=env,
        vessel_length=NEW_SHEPARD_VTVL.vessel_length,
        center_thrust_fraction=1.0 / 3.0,
    )
    ns_pad = _make_state(
        NEW_SHEPARD_VTVL,
        0.0,
        np.array([0.0, 0.0, NEW_SHEPARD_VTVL.pad_z]),
        np.zeros(3),
        NEW_SHEPARD_VTVL.mass,
        np.array([0.0, 0.0, 1.0]),
        0.0,
    )
    ns_derived = derive_mission_params(
        NEW_SHEPARD_VTVL.body,
        NEW_SHEPARD_VTVL.drag,
        ns_pad,
        ns_cfg,
        pad_z=NEW_SHEPARD_VTVL.pad_z,
        include_meco=False,
    )
    assert ns_derived.tuning.terminal_entry_tilt_deg < 3.5

    ns_land = _make_state(
        NEW_SHEPARD_VTVL,
        150.0,
        np.array([0.0, 0.0, NEW_SHEPARD_VTVL.pad_z + 20.0]),
        np.array([0.0, 0.0, -15.0]),
        60000.0,
        np.array([0.0, 0.0, 1.0]),
        0.50,
    )
    ns_land_derived = derive_mission_params(
        NEW_SHEPARD_VTVL.body,
        NEW_SHEPARD_VTVL.drag,
        ns_land,
        ns_cfg,
        pad_z=NEW_SHEPARD_VTVL.pad_z,
        include_meco=False,
        h_ref_for_mass=0.0,
    )
    assert ns_land_derived.tuning.terminal_entry_tilt_deg <= env.terminal_max_tilt_deg + 0.1

    agile_cfg = GrasshopperConfig(
        mode=HopMode.COAST_RELIGHT,
        hop_altitude=1000.0,
        divert_xy=(0.0, 0.0),
        propulsion=prop,
        envelope=env,
        vessel_length=VTVL.vessel_length,
    )
    agile_pad = _make_state(
        VTVL,
        0.0,
        np.array([0.0, 0.0, VTVL.pad_z]),
        np.zeros(3),
        VTVL.mass,
        np.array([0.0, 0.0, 1.0]),
        0.0,
    )
    agile_derived = derive_mission_params(
        VTVL.body,
        VTVL.drag,
        agile_pad,
        agile_cfg,
        pad_z=VTVL.pad_z,
        include_meco=False,
    )
    assert math.isclose(agile_derived.tuning.terminal_entry_tilt_deg, 5.0, abs_tol=1e-6)

    class _StubPlanner:
        def __init__(self, sol: PdgSolution) -> None:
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

        def wait_idle(self, timeout: float = 5.0) -> bool:
            del timeout
            return True

        def latest_plan(self) -> Plan | None:
            return self._sol.plan

        def latest_solution(self) -> PdgSolution | None:
            return self._sol

    pad_z = NEW_SHEPARD_VTVL.pad_z
    dummy_plan = Plan(
        t0_ut=100.0,
        times=np.array([0.0, 10.0], dtype=float),
        positions=np.array([[0.0, 0.0, pad_z + 2000.0], [0.0, 0.0, pad_z + 5000.0]], dtype=float),
        velocities=np.array([[0.0, 0.0, 260.0], [0.0, 0.0, 280.0]], dtype=float),
        thrusts=np.array(
            [
                [1.5e5, -1.5e5, 0.55 * NEW_SHEPARD_VTVL.avail_thrust],
                [1.5e5, -1.5e5, 0.55 * NEW_SHEPARD_VTVL.avail_thrust],
            ],
            dtype=float,
        ),
        masses=np.array([75000.0, 72000.0], dtype=float),
    )
    stub = _StubPlanner(
        PdgSolution(
            plan=dummy_plan,
            tf=10.0,
            fuel_used=3000.0,
            solve_time_ms=5.0,
            solver_name="STUB",
            slack_violation=0.0,
        )
    )
    mission = GrasshopperMission(
        NEW_SHEPARD_VTVL.body,
        NEW_SHEPARD_VTVL.drag,
        config=ns_cfg,
        ascent_planner=stub,  # type: ignore[arg-type]
        descent_planner=stub,  # type: ignore[arg-type]
    )
    try:
        mission.start(ns_pad)
        # Case 2: POWERED_DESCENT inside 2 * tau_att upright funnel with 5 m lateral error.
        desc_plan = Plan(
            t0_ut=100.0,
            times=np.array([0.0, 0.5], dtype=float),
            positions=np.array([[0.0, 0.0, pad_z + 18.0], [0.0, 0.0, pad_z + 12.0]], dtype=float),
            velocities=np.array([[0.0, 0.0, -14.0], [0.0, 0.0, -12.0]], dtype=float),
            thrusts=np.array(
                [
                    [0.0, 0.0, 0.45 * NEW_SHEPARD_VTVL.avail_thrust],
                    [0.0, 0.0, 0.45 * NEW_SHEPARD_VTVL.avail_thrust],
                ],
                dtype=float,
            ),
            masses=np.array([60000.0, 59500.0], dtype=float),
        )
        from recovery.guidance.modes import LandingStage

        assert mission.landing is not None
        mission._phase = HopPhase.POWERED_DESCENT  # noqa: SLF001
        mission.landing.enter(LandingStage.POWERED_DESCENT, ns_pad, active_plan=desc_plan)
        mission._guard.reset(  # noqa: SLF001
            initial_nose=(0.0, 0.0, 1.0),
            initial_throttle=0.45,
            engine_lit=True,
        )
        desc_state = _make_state(
            NEW_SHEPARD_VTVL,
            100.2,
            np.array([5.0, 0.0, pad_z + 15.0]),
            np.array([-2.5, 0.0, -13.0]),
            59800.0,
            np.array([0.0, 0.0, 1.0]),
            0.45,
        )
        cmd_desc = mission.step(desc_state, dt=0.5)
        assert cmd_desc.guarded.tilt_deg <= env.terminal_max_tilt_deg + 0.05

        # Case 3a: Stale high-q ascent far from MECO bounds AoA within terminal_max_tilt_deg.
        assert mission._runtime is not None  # noqa: SLF001
        mission._phase = HopPhase.ASCENT_DIVERT  # noqa: SLF001
        mission._runtime.active_ascent_plan = dummy_plan  # noqa: SLF001
        stub.last_error = "infeasible"
        vel_asc = np.array([-8.0, 8.0, 260.0], dtype=float)
        vel_unit = vel_asc / float(np.linalg.norm(vel_asc))
        mission._guard.reset(  # noqa: SLF001
            initial_nose=(float(vel_unit[0]), float(vel_unit[1]), float(vel_unit[2])),
            initial_throttle=0.55,
            engine_lit=True,
        )
        asc_state = _make_state(
            NEW_SHEPARD_VTVL,
            101.0,
            np.array([800.0, -800.0, pad_z + 2500.0]),
            vel_asc,
            75000.0,
            vel_unit,
            0.55,
        )
        cmd_asc = mission.step(asc_state, dt=1.0)
        nose_arr = np.asarray(cmd_asc.nose, dtype=float)
        nose_unit = nose_arr / max(float(np.linalg.norm(nose_arr)), 1e-12)
        aoa_deg = math.degrees(math.acos(float(np.clip(np.dot(nose_unit, vel_unit), -1.0, 1.0))))
        assert aoa_deg <= env.terminal_max_tilt_deg + 0.15, (
            f"expected bounded high-q AoA <= {env.terminal_max_tilt_deg + 0.15:.2f} deg, "
            f"got {aoa_deg:.3f} deg"
        )

        # Case 3b: Near MECO settles cleanly onto zero-AoA prograde with ballistic lead.
        vel_meco = np.array([-8.0, 8.0, 285.0], dtype=float)
        vel_meco_unit = vel_meco / float(np.linalg.norm(vel_meco))
        mission._guard.reset(  # noqa: SLF001
            initial_nose=(
                float(vel_meco_unit[0]),
                float(vel_meco_unit[1]),
                float(vel_meco_unit[2]),
            ),
            initial_throttle=0.50,
            engine_lit=True,
        )
        meco_state = _make_state(
            NEW_SHEPARD_VTVL,
            102.0,
            np.array([800.0, -800.0, pad_z + 5500.0]),
            vel_meco,
            73000.0,
            vel_meco_unit,
            0.50,
        )
        cmd_meco = mission.step(meco_state, dt=1.0)
        nose_meco = np.asarray(cmd_meco.nose, dtype=float)
        nose_meco_unit = nose_meco / max(float(np.linalg.norm(nose_meco)), 1e-12)
        aoa_meco_deg = math.degrees(
            math.acos(float(np.clip(np.dot(nose_meco_unit, vel_meco_unit), -1.0, 1.0)))
        )
        assert aoa_meco_deg < 0.5, (
            f"expected near-zero AoA prograde settle near MECO, got {aoa_meco_deg:.3f} deg"
        )
    finally:
        mission.close()


def test_terminal_center_engine_torque_scaling_standup_and_com_shift() -> None:
    """Verify center-engine torque scaling, flare stand-up taper, and CoM-shift safety."""
    from dataclasses import replace

    from recovery.guidance.control.terminal import TerminalTouchdownController

    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0, touchdown_speed=0.8)
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1)

    # 2. Stand-up taper to 0.0 deg inside final hover flare when flare_alt > 0.
    term_flare = TerminalTouchdownController(
        propulsion=prop,
        envelope=env,
        gravity=9.81,
        handoff_alt=10.0,
        decel=2.0,
        flare_alt=2.0,
        max_vz=5.0,
        kz=1.0,
        kp_xy=0.2,
        kd_xy=0.8,
        entry_tilt_deg=4.0,
    )
    assert term_flare.tilt_limit_deg(0.5) == pytest.approx(0.0, abs=1e-9)
    assert 0.0 < term_flare.tilt_limit_deg(1.25) < env.terminal_max_tilt_deg
    assert term_flare.tilt_limit_deg(2.0) == pytest.approx(env.terminal_max_tilt_deg, abs=1e-9)

    term_no_flare = TerminalTouchdownController(
        propulsion=prop,
        envelope=env,
        gravity=9.81,
        handoff_alt=10.0,
        decel=2.0,
        flare_alt=0.0,
        max_vz=5.0,
        kz=1.0,
        kp_xy=0.2,
        kd_xy=0.8,
        entry_tilt_deg=4.0,
    )
    assert term_no_flare.tilt_limit_deg(0.1) == pytest.approx(
        env.terminal_max_tilt_deg, abs=1e-9
    )

    # 1. Center-engine switchdown scales stale 3-engine torque without double-scaling.
    cfg = GrasshopperConfig(
        mode=HopMode.COAST_RELIGHT,
        hop_altitude=10000.0,
        divert_xy=(0.0, 0.0),
        propulsion=prop,
        envelope=env,
        vessel_length=NEW_SHEPARD_VTVL.vessel_length,
        center_thrust_fraction=1.0 / 3.0,
    )
    mission = GrasshopperMission(NEW_SHEPARD_VTVL.body, NEW_SHEPARD_VTVL.drag, config=cfg)
    try:
        pad_z = NEW_SHEPARD_VTVL.pad_z
        ns_pad = _make_state(
            NEW_SHEPARD_VTVL,
            0.0,
            np.array([0.0, 0.0, pad_z]),
            np.zeros(3),
            NEW_SHEPARD_VTVL.mass,
            np.array([0.0, 0.0, 1.0]),
            0.0,
        )
        mission.start(ns_pad)
        assert mission.derived is not None
        assert mission.landing is not None
        alpha_3eng = mission.derived.tuning.capabilities.alpha_att_powered
        kp_3eng = mission.derived.tuning.terminal_kp_xy

        stale_3eng_td = _make_state(
            NEW_SHEPARD_VTVL,
            160.0,
            np.array([0.5, 0.0, pad_z + 4.5]),
            np.array([0.3, 0.0, -1.0]),
            60400.0,
            np.array([0.0, 0.0, 1.0]),
            0.40,
            surface_altitude=pad_z + 4.5,
        )
        mission.landing.activate_center_engine(
            stale_3eng_td, h_agl=4.5, replan_descent=False
        )
        assert mission.derived is not None
        alpha_1eng_stale = mission.derived.tuning.capabilities.alpha_att_powered
        kp_1eng_stale = mission.derived.tuning.terminal_kp_xy
        assert alpha_1eng_stale < 0.45 * alpha_3eng
        assert kp_1eng_stale < kp_3eng

        # Subsequent refresh with actual 1-engine telemetry must NOT double-scale.
        f_c = 1.0 / 3.0
        tq = stale_3eng_td.available_engine_torque
        actual_1eng_td = replace(
            stale_3eng_td,
            ut=160.2,
            available_thrust=stale_3eng_td.available_thrust * f_c,
            max_thrust=stale_3eng_td.max_thrust * f_c,
            available_engine_torque=TorquePair(
                Vector3(tq.negative.x * f_c, tq.negative.y * f_c, tq.negative.z * f_c),
                Vector3(tq.positive.x * f_c, tq.positive.y * f_c, tq.positive.z * f_c),
            ),
        )
        mission.landing.refresh_for_mass(actual_1eng_td, h_agl=4.3)
        assert mission.derived is not None
        assert mission.derived.tuning.capabilities.alpha_att_powered == pytest.approx(
            alpha_1eng_stale, rel=1e-2
        )

        # 3. CoM shift: h_td == 0.0 with vz == -0.80 and landed == False stays lit & upright.
        mission._phase = HopPhase.TERMINAL_TOUCHDOWN  # noqa: SLF001
        mission._guard.reset(  # noqa: SLF001
            initial_nose=(0.0, 0.0, 1.0),
            initial_throttle=0.88,
            engine_lit=True,
        )
        com_shift_state = replace(
            actual_1eng_td,
            ut=165.0,
            position=Vector3(1.0, 0.0, pad_z),
            velocity=Vector3(0.2, 0.0, -0.80),
            surface_altitude=pad_z - 0.5,
            landed=False,
        )
        cmd_air = mission.step(com_shift_state, dt=0.05)
        assert cmd_air.phase == HopPhase.TERMINAL_TOUCHDOWN
        assert cmd_air.engine_lit
        assert cmd_air.guarded.tilt_deg <= 0.15

        # Once real leg contact occurs and holds past debounce, transition to SETTLE.
        landed_t0 = replace(
            com_shift_state, ut=165.2, landed=True, velocity=Vector3(0.0, 0.0, -0.1)
        )
        cmd_c0 = mission.step(landed_t0, dt=0.05)
        assert cmd_c0.phase == HopPhase.TERMINAL_TOUCHDOWN
        landed_t1 = replace(landed_t0, ut=165.4)
        cmd_c1 = mission.step(landed_t1, dt=0.2)
        assert cmd_c1.phase == HopPhase.SETTLE
        assert not cmd_c1.engine_lit
    finally:
        mission.close()


def test_cbf_braking_floor_smooth_and_chatter_free() -> None:
    """Tsiolkovsky CBF braking floor is continuous and eliminates PD throttle chatter."""
    from recovery.guidance.control.ignition import compute_braking_floor_accel

    # 1. Continuity & monotonicity across a_req / a_brake_cap in [0.5, 1.2].
    h_agl = 1200.0
    h_gate = 12.0
    v_gate = 5.0
    g = 9.80665
    avail = NEW_SHEPARD_VTVL.avail_thrust
    mass = 70000.0
    dry_mass = NEW_SHEPARD_VTVL.dry_mass
    ve = NEW_SHEPARD_VTVL.isp * G0
    u_hi = 0.90
    tilt_deg = 12.0
    tau_cbf = 0.85

    a_brk_inst = u_hi * avail / mass * math.cos(math.radians(tilt_deg)) - g
    vals: list[float] = []
    for ratio in np.linspace(0.5, 1.2, 1401):
        a_req = float(ratio) * a_brk_inst
        v_dn = math.sqrt(v_gate * v_gate + 2.0 * a_req * (h_agl - h_gate))
        out = compute_braking_floor_accel(
            h_agl=h_agl,
            vz=-v_dn,
            mass=mass,
            dry_mass=dry_mass,
            available_thrust=avail,
            exhaust_velocity=ve,
            gravity=g,
            h_gate=h_gate,
            v_gate=v_gate,
            u_hi_plan=u_hi,
            plan_max_tilt_deg=tilt_deg,
            tau_cbf=tau_cbf,
        )
        assert out is not None
        vals.append(out)
    diffs = np.diff(vals)
    assert float(np.min(diffs)) > 0.0, "CBF braking floor must increase monotonically with |vz|"
    assert float(np.max(diffs)) < 0.2, (
        f"unexpected discontinuity in CBF floor: max diff={np.max(diffs):.3f}"
    )
    assert float(np.max(np.abs(np.diff(diffs)))) < 0.01, (
        f"unexpected kink in CBF floor: max d2={np.max(np.abs(np.diff(diffs))):.4f}"
    )

    def _replay_pd(
        veh: VehicleSpec,
        pos0: list[float],
        vel0: list[float],
        mass0: float,
        *,
        freeze_replan: bool,
    ) -> tuple[str, float, float, int, float]:
        cfg = GrasshopperConfig(
            mode=HopMode.COAST_RELIGHT,
            hop_altitude=10000.0,
            divert_xy=(0.0, 0.0),
            propulsion=PropulsionConstraints(
                min_throttle=veh.min_throttle, max_throttle=veh.max_throttle, max_restarts=1
            ),
            envelope=FlightEnvelope(max_tilt_deg=15.0, plan_tilt_margin_deg=2.5),
            vessel_length=veh.vessel_length,
        )
        m = GrasshopperMission(veh.body, veh.drag, config=cfg)
        try:
            pad_st = _make_state(
                veh,
                0.0,
                np.array([0.0, 0.0, veh.pad_z]),
                np.zeros(3),
                veh.mass,
                np.array([0.0, 0.0, 1.0]),
                0.0,
            )
            m.start(pad_st)
            m.wait_planners_idle()
            assert m.derived is not None

            pos = np.array(pos0, dtype=float)
            vel = np.array(vel0, dtype=float)
            cur_mass = float(mass0)
            nose = np.array([0.0, 0.0, 1.0], dtype=float)
            thr = 0.45
            dt = 0.02
            ut = 100.0
            from recovery.guidance.modes import LandingStage

            st0 = _make_state(veh, ut, pos, vel, cur_mass, nose, thr)
            assert m.landing is not None
            assert m.landing.planner is not None
            m.landing.refresh_for_mass(st0, h_agl=float(pos[2]) - veh.pad_z)
            m._phase = HopPhase.POWERED_DESCENT  # noqa: SLF001
            m.landing.enter(LandingStage.POWERED_DESCENT, st0)
            m._guard.reset(  # noqa: SLF001
                initial_nose=(0.0, 0.0, 1.0), initial_throttle=thr, engine_lit=True
            )
            m.landing.planner.refresh(
                st0,
                target=m.gate_target,
                available_thrust=veh.avail_thrust,
                use_warm_start=False,
            )
            m.wait_planners_idle()
            if freeze_replan:
                m.landing.replan_enabled = False

            att_lag = m.derived.tuning.capabilities.tau_att
            center = np.asarray(veh.body.body_center, dtype=float)
            omega = np.asarray(veh.body.omega, dtype=float)
            thr_q = [thr, thr]
            tc: list[float] = []
            for _ in range(3000):
                st = _make_state(
                    veh,
                    ut,
                    pos,
                    vel,
                    cur_mass,
                    nose,
                    thr_q[0],
                    surface_altitude=max(float(pos[2]), 0.0),
                )
                cmd = m.step(st, dt=dt)
                m.wait_planners_idle()
                if cmd.phase == HopPhase.POWERED_DESCENT:
                    tc.append(cmd.throttle)
                thr_q.append(cmd.throttle)
                thr_eff = thr_q.pop(0)
                cn = np.asarray(cmd.nose, dtype=float)
                nose = nose + (dt / max(att_lag, dt)) * (cn - nose)
                nose /= float(np.linalg.norm(nose))
                d = pos - center
                dist = float(np.linalg.norm(d))
                g_vec = -veh.body.mu * d / (dist**3)
                rot = -2.0 * np.cross(omega, vel) - np.cross(omega, np.cross(omega, d))
                drag_a = np.zeros(3, dtype=float)
                if veh.drag is not None and veh.drag.cd_area is not None:
                    rho = float(
                        np.interp(
                            max(dist - veh.drag.sea_level_radius, 0.0),
                            veh.drag.density_alts,
                            veh.drag.density_vals,
                        )
                    )
                    drag_a = (
                        -0.5
                        * rho
                        * veh.drag.cd_area
                        * float(np.linalg.norm(vel))
                        * vel
                        / cur_mass
                    )
                acc = g_vec + rot + drag_a + (thr_eff * veh.avail_thrust / cur_mass) * nose
                pos = pos + dt * vel + 0.5 * dt * dt * acc
                vel = vel + dt * acc
                cur_mass = max(
                    cur_mass - (thr_eff * veh.avail_thrust / (veh.isp * G0)) * dt,
                    veh.dry_mass,
                )
                ut += dt
                if pos[2] <= veh.pad_z:
                    pos[2] = veh.pad_z
                    if vel[2] < 0.0:
                        break
                if cmd.done:
                    break

            swings = 0
            dir_ = 0
            cur_v = tc[0]
            for v in tc[1:]:
                if dir_ == 0:
                    if v > cur_v + 0.05:
                        dir_ = 1
                        cur_v = v
                    elif v < cur_v - 0.05:
                        dir_ = -1
                        cur_v = v
                elif dir_ == 1:
                    if v > cur_v:
                        cur_v = v
                    elif v < cur_v - 0.05:
                        swings += 1
                        dir_ = -1
                        cur_v = v
                else:
                    if v < cur_v:
                        cur_v = v
                    elif v > cur_v + 0.05:
                        swings += 1
                        dir_ = 1
                        cur_v = v
            tv = sum(abs(tc[i] - tc[i - 1]) for i in range(1, len(tc)))
            return (
                m.phase.value,
                math.hypot(float(pos[0]), float(pos[1])),
                float(vel[2]),
                swings,
                tv,
            )
        finally:
            m.close()

    # 2. 10 km NEW_SHEPARD_VTVL live relight state replay (2-tick throttle delay).
    phase_ns, miss_ns, vz_ns, sw_ns, tv_ns = _replay_pd(
        NEW_SHEPARD_VTVL,
        [171.4, -243.1, 6044.2],
        [-9.39, 7.86, -270.0],
        72545.8,
        freeze_replan=False,
    )
    assert phase_ns == HopPhase.TERMINAL_TOUCHDOWN.value
    assert miss_ns < 1.0
    assert abs(vz_ns) < 2.0
    assert sw_ns <= 2, f"expected <= 2 swings >0.05, got {sw_ns}"
    assert tv_ns < 2.0, f"expected TV < 2.0, got {tv_ns:.3f}"

    # 3. Stale/frozen-plan emergency descent (VTVL_GRIDFIN).
    phase_gf, miss_gf, vz_gf, sw_gf, tv_gf = _replay_pd(
        VTVL_GRIDFIN,
        [0.0, 0.0, 1506.79],
        [0.0, 0.0, -170.0],
        20500.0,
        freeze_replan=True,
    )
    assert phase_gf == HopPhase.TERMINAL_TOUCHDOWN.value
    assert miss_gf < 1.0
    assert abs(vz_gf) < 2.0
    assert sw_gf <= 2, f"expected <= 2 swings >0.05 on stale plan, got {sw_gf}"
    assert tv_gf < 1.5, f"expected TV < 1.5 on stale plan, got {tv_gf:.3f}"
