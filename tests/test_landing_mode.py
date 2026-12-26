"""Unit tests for reusable adaptive tuning and VerticalLandingMode.

Deliberately imports ZERO symbols from ``recovery.missions`` to prove that
future orbital RTLS and RTRS (recovery-ship) missions can reuse the full
vertical-landing autopilot without any Grasshopper dependencies.
"""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from recovery.guidance import (
    FlightEnvelope,
    LandingStage,
    LandingTuningConfig,
    ModeStatus,
    PdgSolution,
    Plan,
    PropulsionConstraints,
    VehicleCapabilities,
    VerticalLandingConfig,
    VerticalLandingMode,
    compute_center_engine_terminal_flare,
    derive_landing_tuning,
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
    ut: float = 0.0,
    pos: tuple[float, float, float] = (0.0, 0.0, 20.8),
    vel: tuple[float, float, float] = (0.0, 0.0, 0.0),
    mass: float = 88822.8,
    dry_mass: float = 20133.1,
    avail: float = 2_024_572.5,
    isp: float = 334.0,
    direction: tuple[float, float, float] = (0.0, 0.0, 1.0),
    throttle: float = 0.0,
    surf_alt: float | None = None,
    landed: bool = False,
    rw: float = 30000.0,
    eng: float = 2.62e6,
    moi_perp: float = 9.17e6,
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
        surface_altitude=pos[2] if surf_alt is None else surf_alt,
        mass=mass,
        dry_mass=dry_mass,
        thrust=throttle * avail,
        available_thrust=avail,
        max_thrust=avail,
        max_vacuum_thrust=avail * 1.06,
        specific_impulse=isp,
        max_acceleration=avail / mass,
        throttle=throttle,
        situation=Situation.LANDED if landed else Situation.FLYING,
        loaded=True,
        packed=False,
        landed=landed,
        atmosphere_density=1.225,
        atmosphere_depth=80000.0,
        frame=None,
        direction=Vector3(*direction),
        available_reaction_wheel_torque=TorquePair(
            Vector3(-rw, -rw * 0.25, -rw), Vector3(rw, rw * 0.25, rw)
        ),
        available_engine_torque=TorquePair(
            Vector3(-eng, 0.0, -eng), Vector3(eng, 0.0, eng)
        ),
        moment_of_inertia=Vector3(moi_perp, moi_perp * 0.2, moi_perp),
    )


class _StubPlanner:
    def __init__(self, sol: PdgSolution | None = None) -> None:
        self._sol = sol
        self.last_error: str | None = None
        self.refresh_calls = 0

    @property
    def is_busy(self) -> bool:
        return False

    @property
    def solve_count(self) -> int:
        return self.refresh_calls

    def reset(self) -> None:
        pass

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def refresh(self, *args: object, **kwargs: object) -> None:
        del args, kwargs
        self.refresh_calls += 1

    def wait_idle(self, timeout: float = 5.0) -> bool:
        del timeout
        return True

    def latest_plan(self) -> Plan | None:
        return None if self._sol is None else self._sol.plan

    def latest_solution(self) -> PdgSolution | None:
        return self._sol


def test_derive_landing_tuning_unbounded_gate_and_center_flare() -> None:
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1)
    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0, touchdown_speed=0.8)

    orbital_cfg = LandingTuningConfig(
        propulsion=prop,
        envelope=env,
        vessel_length=41.31,
        center_thrust_fraction=1.0 / 3.0,
    )
    booster = _state()
    unbounded = derive_landing_tuning(
        BODY, booster, orbital_cfg, pad_z=20.8, h_ref_for_mass=10000.0, max_h_gate=None
    )
    capped = derive_landing_tuning(
        BODY, booster, orbital_cfg, pad_z=20.8, h_ref_for_mass=10000.0, max_h_gate=4.0
    )
    assert unbounded.h_gate > 4.0
    assert capped.h_gate == pytest.approx(4.0)
    assert unbounded.terminal_entry_tilt_deg < 3.5

    agile_cfg = LandingTuningConfig(propulsion=prop, envelope=env, vessel_length=11.4)
    agile = _state(
        pos=(0.0, 0.0, 6.68),
        mass=28148.0,
        dry_mass=3040.7,
        avail=432289.0,
        isp=307.5,
        rw=1000.0,
        eng=3.4e5,
        moi_perp=1.73e5,
    )
    agile_tuning = derive_landing_tuning(BODY, agile, agile_cfg, pad_z=6.68, max_h_gate=None)
    assert agile_tuning.terminal_entry_tilt_deg == pytest.approx(5.0, abs=1e-6)

    caps_light = VehicleCapabilities.from_state(
        BODY,
        replace(booster, mass=50000.0, available_thrust=2_024_572.5 / 3.0),
        prop,
        env,
    )
    flare = compute_center_engine_terminal_flare(
        caps_light, prop, env, mass=50000.0, center_thrust=2_024_572.5 / 3.0
    )
    assert flare is not None
    assert flare[0] > 0.0
    assert flare[1] > 0.0
    assert (
        compute_center_engine_terminal_flare(
            caps_light, prop, env, mass=120000.0, center_thrust=2_024_572.5 / 3.0
        )
        is None
    )


def test_landing_mode_coast_relight_abort_and_tier1_switch() -> None:
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1)
    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0)
    cfg = VerticalLandingConfig(
        tuning=LandingTuningConfig(
            propulsion=prop,
            envelope=env,
            vessel_length=41.31,
            center_thrust_fraction=1.0 / 3.0,
        )
    )
    stub = _StubPlanner()
    with VerticalLandingMode(BODY, DRAG, config=cfg, descent_planner=stub) as mode:
        init = _state(mass=88822.8, pos=(0.0, 0.0, 20.8), vel=(0.0, 0.0, 0.0))
        mode.initialize(init, pad_position=(0.0, 0.0, 20.8), standing_height=20.8)

        # High-speed descending light booster switches to center engine in coast.
        light_up = _state(
            ut=10.0, pos=(0.0, 0.0, 3000.0), vel=(0.0, 0.0, 80.0), mass=48000.0
        )
        mode.enter(LandingStage.COAST, light_up)
        cmd_up = mode.step(light_up)
        assert cmd_up.status == ModeStatus.RUNNING
        assert cmd_up.brakes is False
        assert not cmd_up.center_engine_only

        light_dn = _state(
            ut=12.0, pos=(0.0, 0.0, 3000.0), vel=(0.0, 0.0, -40.0), mass=48000.0
        )
        cmd_dn = mode.step(light_dn)
        assert cmd_dn.brakes is True
        assert cmd_dn.center_engine_only is True
        assert cmd_dn.nose[2] > 0.8

        # Attitude divergence near emergency floor with allow_relight=False -> ABORT.
        low_div = _state(
            ut=13.0,
            pos=(0.0, 0.0, 120.0),
            vel=(0.0, 0.0, -110.0),
            mass=48000.0,
            direction=(math.sin(math.radians(15.5)), 0.0, math.cos(math.radians(15.5))),
        )
        cmd_abort = mode.step(low_div, allow_relight=False)
        assert cmd_abort.status == ModeStatus.ABORT
        assert cmd_abort.reason == "max_restarts_exceeded"
        assert not cmd_abort.engine_lit


def test_landing_mode_descent_funnel_cbf_terminal_and_settle() -> None:
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1)
    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0, touchdown_speed=0.8)
    pad_z = 20.8
    low_thrust = 0.45 * 2_024_572.5
    desc_plan = Plan(
        t0_ut=100.0,
        times=np.array([0.0, 0.5], dtype=float),
        positions=np.array([[0.0, 0.0, pad_z + 18.0], [0.0, 0.0, pad_z + 12.0]], dtype=float),
        velocities=np.array([[0.0, 0.0, -14.0], [0.0, 0.0, -12.0]], dtype=float),
        thrusts=np.array([[0.0, 0.0, low_thrust], [0.0, 0.0, low_thrust]], dtype=float),
        masses=np.array([60000.0, 59500.0], dtype=float),
    )
    stub = _StubPlanner(
        PdgSolution(
            plan=desc_plan,
            tf=0.5,
            fuel_used=500.0,
            solve_time_ms=5.0,
            solver_name="STUB",
            slack_violation=0.0,
        )
    )
    cfg = VerticalLandingConfig(
        tuning=LandingTuningConfig(
            propulsion=prop,
            envelope=env,
            vessel_length=41.31,
            center_thrust_fraction=1.0 / 3.0,
        ),
        use_terminal_funnel=True,
        settle_duration=0.5,
    )
    with VerticalLandingMode(BODY, DRAG, config=cfg, descent_planner=stub) as mode:
        init = _state(mass=88822.8, pos=(0.0, 0.0, pad_z))
        mode.initialize(init, pad_position=(0.0, 0.0, pad_z), standing_height=pad_z)
        mode.replan_enabled = False

        # Powered descent inside 2*tau_att upright funnel clamps tilt limit.
        st_pd = _state(
            ut=100.2,
            pos=(5.0, 0.0, pad_z + 15.0),
            vel=(-2.5, 0.0, -13.0),
            mass=59800.0,
            throttle=0.45,
        )
        mode.enter(LandingStage.POWERED_DESCENT, st_pd, active_plan=desc_plan)
        cmd_pd = mode.step(st_pd)
        assert cmd_pd.tilt_limit_deg is not None
        assert cmd_pd.tilt_limit_deg <= env.terminal_max_tilt_deg + 0.05
        assert stub.refresh_calls == 0

        # Terminal touchdown -> Tier-3 switchdown -> CoM shift -> debounced settle -> complete.
        st_td = _state(
            ut=160.0,
            pos=(0.5, 0.0, pad_z + 4.5),
            vel=(0.3, 0.0, -1.0),
            mass=60400.0,
            throttle=0.40,
            surf_alt=pad_z + 4.5,
        )
        mode.enter(LandingStage.TERMINAL_TOUCHDOWN, st_td)
        cmd_td = mode.step(st_td, prev_throttle=0.40)
        assert cmd_td.engine_lit
        assert cmd_td.center_engine_only

        # Actual 1-engine telemetry keeps derived authority consistent without double-scaling.
        f_c = 1.0 / 3.0
        tq = st_td.available_engine_torque
        tuning_after_switch = mode.tuning
        assert tuning_after_switch is not None
        st_1eng = replace(
            st_td,
            ut=160.2,
            available_thrust=st_td.available_thrust * f_c,
            max_thrust=st_td.max_thrust * f_c,
            available_engine_torque=TorquePair(
                Vector3(tq.negative.x * f_c, tq.negative.y * f_c, tq.negative.z * f_c),
                Vector3(tq.positive.x * f_c, tq.positive.y * f_c, tq.positive.z * f_c),
            ),
        )
        tuning_refreshed = mode.refresh_for_mass(st_1eng, h_agl=4.3)
        assert tuning_refreshed.capabilities.alpha_att_powered == pytest.approx(
            tuning_after_switch.capabilities.alpha_att_powered, rel=1e-2
        )

        # Contact debounce -> SETTLE -> COMPLETE.
        st_c0 = replace(
            st_1eng,
            ut=165.0,
            position=Vector3(0.2, 0.0, pad_z),
            velocity=Vector3(0.0, 0.0, -0.1),
            surface_altitude=pad_z,
            landed=True,
        )
        assert mode.step(st_c0).stage == LandingStage.TERMINAL_TOUCHDOWN.value
        cmd_settle = mode.step(replace(st_c0, ut=165.25))
        assert cmd_settle.stage == LandingStage.SETTLE.value
        assert not cmd_settle.engine_lit
        cmd_done = mode.step(replace(st_c0, ut=165.8))
        assert cmd_done.status == ModeStatus.COMPLETE
        assert cmd_done.stage == LandingStage.COMPLETE.value


def test_rtrs_offset_and_moving_recovery_ship_targeting() -> None:
    """RTRS recovery-ship workflow supports offset/moving deck & unbounded h_gate."""
    prop = PropulsionConstraints(min_throttle=0.40, max_throttle=0.95, max_restarts=1)
    env = FlightEnvelope(max_tilt_deg=15.0, terminal_max_tilt_deg=2.0, touchdown_speed=0.8)
    cfg = VerticalLandingConfig(
        tuning=LandingTuningConfig(propulsion=prop, envelope=env, vessel_length=41.31),
        use_terminal_funnel=True,
        max_h_gate=None,
    )
    stub = _StubPlanner()
    ship_pos = (3200.0, -1450.0, 14.5)
    ship_vel = (4.0, 1.5, 0.0)
    with VerticalLandingMode(BODY, DRAG, config=cfg, descent_planner=stub) as mode:
        init = _state(mass=55000.0, pos=(3200.0, -1450.0, 5000.0), vel=(0.0, 0.0, -120.0))
        tuning = mode.initialize(
            init,
            pad_position=ship_pos,
            pad_velocity=ship_vel,
            standing_height=14.5,
        )
        assert mode.landing_target.position == pytest.approx(ship_pos)
        assert mode.gate_target.position == pytest.approx(
            (ship_pos[0], ship_pos[1], ship_pos[2] + tuning.h_gate)
        )
        assert mode.gate_target.velocity == pytest.approx(
            (ship_vel[0], ship_vel[1], ship_vel[2] - tuning.v_gate)
        )

        # Updating moving ship pose shifts both targets consistently.
        new_ship_pos = (3250.0, -1430.0, 15.0)
        mode.update_pad_target(new_ship_pos, pad_velocity=(3.0, 1.0, 0.0))
        assert mode.landing_target.position == pytest.approx(new_ship_pos)
        assert mode.gate_target.position[:2] == pytest.approx(new_ship_pos[:2])

        # High above the offset deck, coast holds retrograde without spurious lateral relight.
        vel_coast = (0.0, 0.0, -80.0)
        st_high = _state(
            ut=50.0,
            pos=(new_ship_pos[0] + 10.0, new_ship_pos[1], 3000.0),
            vel=vel_coast,
            mass=55000.0,
        )
        mode.enter(LandingStage.COAST, st_high)
        cmd_high = mode.step(st_high)
        assert cmd_high.stage == LandingStage.COAST.value
        assert not cmd_high.engine_lit
        assert tilt_angle_deg(cmd_high.nose) < 1.0

        # Terminal touchdown tracks relative to the offset ship deck, not world origin.
        st_deck = _state(
            ut=90.0,
            pos=(new_ship_pos[0] + 5.0, new_ship_pos[1], new_ship_pos[2] + tuning.h_gate),
            vel=(0.0, 0.0, -tuning.v_gate),
            mass=55000.0,
            surf_alt=new_ship_pos[2] + tuning.h_gate,
        )
        mode.enter(LandingStage.TERMINAL_TOUCHDOWN, st_deck)
        cmd_deck = mode.step(st_deck)
        assert cmd_deck.desired_position == pytest.approx(new_ship_pos)
        assert cmd_deck.active_plan is None
        # Positive +5 m x-error relative to deck commands negative -x tilt back onto deck.
        assert cmd_deck.nose[0] < 0.0

        # Settle and complete stages also clear active_plan on emitted commands.
        mode.enter(LandingStage.SETTLE, st_deck)
        cmd_settle = mode.step(st_deck)
        assert cmd_settle.active_plan is None
        st_complete = replace(st_deck, ut=90.0 + cfg.settle_duration + 0.1)
        cmd_done = mode.step(st_complete)
        assert cmd_done.status == ModeStatus.COMPLETE
        assert cmd_done.active_plan is None
