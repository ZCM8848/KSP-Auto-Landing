"""Simultaneous multi-booster VTVL hop orchestrator powered by FleetRunner.

Connects to a running KSP + kRPC server through a single
:class:`recovery.ConnectionManager`, shares one priority-scheduled
:class:`recovery.guidance.PdgSolveService`, and delegates synchronized thread
launch, pause-frame skipping, game-time timeouts, physics-bubble lifecycle,
scoped profiling, and fault isolation to :class:`recovery.FleetRunner`.

Usage::

    python scripts/vtvl_multi_hop.py \\
        --booster VTVL-A=lz1 \\
        --booster VTVL-B=lz2 \\
        --mode coast_relight --altitude 6000
"""

from __future__ import annotations

import argparse
import math
import threading
import time
from contextlib import ExitStack
from dataclasses import dataclass

import numpy as np

from recovery import (
    AsyncDebugDrawer,
    BoosterResult,
    BoosterTask,
    BoosterTickEvent,
    ConnectionManager,
    FleetRunner,
    FlightState,
    VesselHandle,
)
from recovery.data.targets import (
    LAUNCHPAD_JNSQ,
    LAUNCHPAD_STOCK,
    LZ1_JNSQ,
    LZ1_STOCK,
    LZ2_JNSQ,
    LZ2_STOCK,
    LZ3_JNSQ,
    LZ3_STOCK,
    VAB_A_JNSQ,
    VAB_B_JNSQ,
)
from recovery.guidance import (
    FlightEnvelope,
    PdgSolveService,
    PropulsionConstraints,
    VehicleCapabilities,
    tilt_angle_deg,
)
from recovery.missions import (
    GrasshopperConfig,
    GrasshopperMission,
    HopMode,
    HopPhase,
    MissionCommand,
)

_TARGET_CHOICES = ("pad", "launchpad", "lz1", "lz2", "lz3", "vab", "vab_a", "vab_b")
_MIN_PHYSICS_RANGE_M = 25_000.0
_DEBUG_PALETTE: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.0, 1.0, 0.3), (0.2, 0.8, 1.0)),  # green plan / cyan trail
    ((1.0, 0.55, 0.0), (1.0, 0.85, 0.2)),  # orange plan / yellow trail
    ((0.8, 0.3, 1.0), (1.0, 0.4, 0.8)),  # violet plan / pink trail
    ((0.2, 0.6, 1.0), (0.7, 0.9, 1.0)),  # blue plan / ice trail
)

_PRINT_LOCK = threading.Lock()


def _log(prefix: str, msg: str) -> None:
    with _PRINT_LOCK:
        print(f"{prefix} {msg}", flush=True)


def _wait_for_snapshot(booster: VesselHandle, *, timeout: float = 10.0) -> FlightState:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        err = booster.telemetry_error
        if err is not None:
            raise RuntimeError(f"telemetry failed while waiting for snapshot: {err}")
        snap = booster.snapshot()
        if snap is not None:
            return snap
        time.sleep(0.02)
    raise RuntimeError(f"no telemetry snapshot received within {timeout:.1f} s")


def _wait_for_unpacked(booster: VesselHandle, *, timeout: float = 5.0) -> FlightState:
    """Wait until *booster* is loaded and unpacked after expanding ``physics_range``."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        err = booster.telemetry_error
        if err is not None:
            raise RuntimeError(f"telemetry failed while waiting for unpack: {err}")
        snap = booster.snapshot()
        if snap is not None and snap.loaded and not snap.packed:
            return snap
        time.sleep(0.05)
    raise RuntimeError(f"booster {booster.name!r} stayed packed after {timeout:.1f} s")


def _horizontal_up_ref(state: FlightState) -> tuple[float, float, float]:
    """Project the vessel dorsal axis onto the target horizontal plane."""
    dorsal = np.array([-state.bottom_axis.x, -state.bottom_axis.y, 0.0], dtype=float)
    norm = float(np.linalg.norm(dorsal))
    if norm < 1e-6:
        return (1.0, 0.0, 0.0)
    unit = dorsal / norm
    return (float(unit[0]), float(unit[1]), 0.0)


def _resolve_target_preset(
    target_name: str,
    *,
    pad_lat: float,
    pad_lon: float,
    equatorial_radius: float,
) -> tuple[float, float]:
    if target_name == "pad":
        return pad_lat, pad_lon
    is_jnsq = equatorial_radius > 1_000_000.0
    site_map = (
        {
            "launchpad": LAUNCHPAD_JNSQ,
            "lz1": LZ1_JNSQ,
            "lz2": LZ2_JNSQ,
            "lz3": LZ3_JNSQ,
            "vab": VAB_A_JNSQ,
            "vab_a": VAB_A_JNSQ,
            "vab_b": VAB_B_JNSQ,
        }
        if is_jnsq
        else {
            "launchpad": LAUNCHPAD_STOCK,
            "lz1": LZ1_STOCK,
            "lz2": LZ2_STOCK,
            "lz3": LZ3_STOCK,
            "vab": LAUNCHPAD_STOCK,
            "vab_a": LAUNCHPAD_STOCK,
            "vab_b": LAUNCHPAD_STOCK,
        }
    )
    site = site_map[target_name]
    return site.lat, site.lon


def _parse_booster_spec(raw: str) -> tuple[str, str]:
    vessel_name, sep, target_name = raw.partition("=")
    vessel_name = vessel_name.strip()
    target_name = target_name.strip().lower()
    if not sep or not vessel_name:
        raise argparse.ArgumentTypeError(
            f"invalid --booster {raw!r}; expected VESSEL=TARGET"
        )
    if target_name not in _TARGET_CHOICES:
        choices = ", ".join(_TARGET_CHOICES)
        raise argparse.ArgumentTypeError(
            f"unknown target {target_name!r} for {vessel_name!r}; choose from {choices}"
        )
    return vessel_name, target_name


@dataclass(slots=True)
class _BoosterStats:
    vessel_name: str
    target_name: str
    initial_parts: int
    final_parts: int
    final_phase: str = HopPhase.PRELAUNCH.value
    final_situation: str = "unknown"
    duration_s: float = 0.0
    peak_agl: float = 0.0
    max_divert: float = 0.0
    fuel_burned: float = 0.0
    restarts_used: int = 0
    td_miss: float = float("nan")
    td_vz: float = float("nan")
    td_vh: float = float("nan")
    td_tilt: float = float("nan")
    min_cmd_thr: float = 1.0
    max_cmd_thr: float = 0.0
    min_meas_thr: float = 1.0
    max_meas_thr: float = 0.0
    cmd_thr_violations: int = 0
    cmd_tilt_violations: int = 0
    body_tilt_violations: int = 0
    max_cmd_tilt: float = 0.0
    max_body_tilt: float = 0.0
    max_ang_rate: float = 0.0
    error: str | None = None
    _lit_since_ut: float | None = None
    _td_recorded: bool = False

    def record_tick(
        self,
        *,
        state: FlightState,
        cmd: MissionCommand,
        h_agl: float,
        divert: float,
        vh: float,
        body_tilt: float,
        ang_rate: float,
        now_ut: float,
        prop: PropulsionConstraints,
        env: FlightEnvelope,
    ) -> None:
        self.peak_agl = max(self.peak_agl, h_agl)
        self.max_divert = max(self.max_divert, divert)
        self.max_cmd_tilt = max(self.max_cmd_tilt, cmd.guarded.tilt_deg)
        self.max_body_tilt = max(self.max_body_tilt, body_tilt)
        self.max_ang_rate = max(self.max_ang_rate, ang_rate)

        if cmd.guarded.tilt_deg > env.max_tilt_deg + 1e-6:
            self.cmd_tilt_violations += 1
        if body_tilt > env.max_tilt_deg:
            self.body_tilt_violations += 1

        if cmd.engine_lit:
            self.min_cmd_thr = min(self.min_cmd_thr, cmd.throttle)
            self.max_cmd_thr = max(self.max_cmd_thr, cmd.throttle)
            if (
                cmd.throttle < prop.min_throttle - 1e-6
                or cmd.throttle > prop.max_throttle + 1e-6
            ):
                self.cmd_thr_violations += 1
            if self._lit_since_ut is None:
                self._lit_since_ut = now_ut
            elif now_ut - self._lit_since_ut > (0.5 / prop.max_throttle_rate):
                self.min_meas_thr = min(self.min_meas_thr, float(state.throttle))
                self.max_meas_thr = max(self.max_meas_thr, float(state.throttle))
        else:
            self._lit_since_ut = None

        if not self._td_recorded and cmd.phase == HopPhase.SETTLE:
            self._td_recorded = True
            self.td_miss = divert
            self.td_vz = float(state.velocity.z)
            self.td_vh = vh
            self.td_tilt = body_tilt

    def finalize_from_result(
        self,
        *,
        result: BoosterResult,
        mission: GrasshopperMission,
        handle: VesselHandle,
        initial_mass: float,
    ) -> None:
        self.final_phase = result.final_phase
        self.duration_s = result.duration_s
        self.restarts_used = mission.restarts_used
        if result.error is not None:
            self.error = f"{type(result.error).__name__}: {result.error}"
        if result.final_state is not None:
            self.final_situation = result.final_state.situation.value
            self.fuel_burned = max(initial_mass - float(result.final_state.mass), 0.0)
        try:
            self.final_parts = handle.part_count()
        except Exception:  # noqa: BLE001 - best-effort diagnostics
            pass

    def print_report(self, *, cfg: GrasshopperConfig) -> None:
        prop = cfg.propulsion
        env = cfg.envelope
        header = (
            f"\n========== COMPLIANCE REPORT: {self.vessel_name} -> "
            f"{self.target_name} =========="
        )
        print(header)
        print(f"Final phase        : {self.final_phase}")
        print(f"Final situation    : {self.final_situation}")
        print(f"Parts intact       : {self.final_parts} / {self.initial_parts}")
        print(f"Flight duration    : {self.duration_s:.2f} s")
        print(f"Peak AGL           : {self.peak_agl:.2f} m (target {cfg.hop_altitude:.1f} m)")
        print(f"Max divert         : {self.max_divert:.2f} m")
        print(f"Propellant burned  : {self.fuel_burned:.1f} kg")
        print(f"Restarts used      : {self.restarts_used} / {prop.max_restarts}")
        if self.error is not None:
            print(f"Error              : {self.error}")
        print("--- Touchdown ---")
        print(f"Horizontal miss    : {self.td_miss:.3f} m")
        print(f"Vertical speed     : {self.td_vz:.3f} m/s (target {-env.touchdown_speed:.2f} m/s)")
        print(f"Horizontal speed   : {self.td_vh:.3f} m/s")
        print(f"Touchdown tilt     : {self.td_tilt:.3f} deg")
        print("--- Constraints ---")
        print(
            f"Cmd throttle (lit) : [{self.min_cmd_thr:.4f}, {self.max_cmd_thr:.4f}] "
            f"vs [{prop.min_throttle:.2f}, {prop.max_throttle:.2f}] "
            f"(violations={self.cmd_thr_violations})"
        )
        print(f"Meas throttle(stdy): [{self.min_meas_thr:.4f}, {self.max_meas_thr:.4f}]")
        print(
            f"Max cmd tilt       : {self.max_cmd_tilt:.2f} deg "
            f"(limit {env.max_tilt_deg:.1f} deg, violations={self.cmd_tilt_violations})"
        )
        print(
            f"Max body tilt meas : {self.max_body_tilt:.2f} deg "
            f"(limit {env.max_tilt_deg:.1f} deg, violations={self.body_tilt_violations})"
        )
        print(f"Max angular rate   : {self.max_ang_rate:.2f} deg/s")
        print("=" * 64)


class _BoosterObserver:
    """Per-booster telemetry logger and compliance recorder for ``FleetRunner``."""

    def __init__(
        self,
        *,
        vessel_name: str,
        target_name: str,
        handle: VesselHandle,
        mission: GrasshopperMission,
        initial_mass: float,
        prop: PropulsionConstraints,
        env: FlightEnvelope,
        stats: _BoosterStats,
    ) -> None:
        self._prefix = f"[{vessel_name}]"
        self._target_name = target_name
        self._handle = handle
        self._mission = mission
        self._initial_mass = initial_mass
        self._prop = prop
        self._env = env
        self._stats = stats
        self._pad_z = float(mission.landing_target.position[2])
        self._last_log_wall = -1.0
        self._last_phase: str | None = None
        self._last_brakes: bool | None = False

    def on_tick(self, event: BoosterTickEvent) -> None:
        cmd = event.command
        if not isinstance(cmd, MissionCommand):
            return
        s = event.state
        now_wall = time.monotonic()
        now_ut = float(s.ut)
        if cmd.brakes is not None and cmd.brakes != self._last_brakes:
            state_label = "DEPLOYED" if cmd.brakes else "STOWED"
            _log(f"{self._prefix}[{event.t_game:5.1f}s]", f"Aero brakes/grid fins -> {state_label}")
            self._last_brakes = cmd.brakes

        h_agl = float(s.position.z) - self._pad_z
        divert = math.hypot(float(s.position.x), float(s.position.y))
        vh = math.hypot(float(s.velocity.x), float(s.velocity.y))
        body_tilt = tilt_angle_deg(s.direction)
        ang_rate = math.degrees(
            math.sqrt(
                s.angular_velocity.x**2
                + s.angular_velocity.y**2
                + s.angular_velocity.z**2
            )
        )
        plan_tgo = (
            float("nan")
            if cmd.active_plan is None
            else max(
                cmd.active_plan.duration - max(now_ut - cmd.active_plan.t0_ut, 0.0),
                0.0,
            )
        )
        self._stats.record_tick(
            state=s,
            cmd=cmd,
            h_agl=h_agl,
            divert=divert,
            vh=vh,
            body_tilt=body_tilt,
            ang_rate=ang_rate,
            now_ut=now_ut,
            prop=self._prop,
            env=self._env,
        )
        phase_name = str(cmd.phase)
        if phase_name != self._last_phase or now_wall - self._last_log_wall >= 1.0:
            tgo_s = f"{plan_tgo:4.1f}s" if math.isfinite(plan_tgo) else "   - "
            err_suffix = f" ERR={cmd.solver_error}" if cmd.solver_error else ""
            _log(
                f"{self._prefix}[{event.t_game:5.1f}s]",
                f"{phase_name:18s} "
                f"h={h_agl:6.1f}m xy=({s.position.x:6.1f},{s.position.y:6.1f}) "
                f"vz={s.velocity.z:6.1f} vh={vh:5.1f} "
                f"thr={cmd.throttle:.2f}/{s.throttle:.2f} "
                f"tilt={cmd.guarded.tilt_deg:4.1f}/{body_tilt:4.1f}deg "
                f"tgo={tgo_s}{err_suffix}",
            )
            self._last_phase = phase_name
            self._last_log_wall = now_wall

    def on_complete(self, result: BoosterResult) -> None:
        self._stats.finalize_from_result(
            result=result,
            mission=self._mission,
            handle=self._handle,
            initial_mass=self._initial_mass,
        )
        if result.error is not None:
            _log(self._prefix, f"FAULT: {self._stats.error}")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Execute simultaneous multi-booster VTVL hops in KSP."
    )
    parser.add_argument(
        "--booster",
        action="append",
        required=True,
        type=_parse_booster_spec,
        metavar="VESSEL=TARGET",
        help=f"Repeatable booster assignment (targets: {', '.join(_TARGET_CHOICES)})",
    )
    parser.add_argument("--altitude", type=float, default=6000.0, help="Hop apex AGL (m)")
    parser.add_argument(
        "--mode",
        choices=("coast_relight", "continuous"),
        default="coast_relight",
        help="Propulsion profile (default: coast_relight)",
    )
    parser.add_argument(
        "--min-throttle", type=float, default=0.40, help="Lower throttle limit (0..1)"
    )
    parser.add_argument(
        "--max-throttle", type=float, default=0.95, help="Upper throttle limit (0..1)"
    )
    parser.add_argument(
        "--max-tilt", type=float, default=15.0, help="Hard max body tilt from vertical (deg)"
    )
    parser.add_argument(
        "--hover-time", type=float, default=3.0, help="Hover hold at divert apex (s)"
    )
    parser.add_argument("--hz", type=float, default=50.0, help="Control-loop rate (Hz)")
    parser.add_argument(
        "--max-flight-s",
        type=float,
        default=None,
        help="Optional safety timeout (s game time); auto-derived if omitted",
    )
    parser.add_argument(
        "--no-debug", action="store_true", help="Disable in-game debug trajectory drawing"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    assignments: list[tuple[str, str]] = args.booster
    seen_vessels: set[str] = set()
    for vessel_name, _ in assignments:
        if vessel_name in seen_vessels:
            raise ValueError(f"duplicate booster vessel name {vessel_name!r}")
        seen_vessels.add(vessel_name)

    prop = PropulsionConstraints(min_throttle=args.min_throttle, max_throttle=args.max_throttle)
    env = FlightEnvelope(max_tilt_deg=args.max_tilt)
    base_cfg = GrasshopperConfig(
        mode=HopMode(args.mode),
        hop_altitude=args.altitude,
        divert_xy=(0.0, 0.0),
        hover_duration=args.hover_time,
        propulsion=prop,
        envelope=env,
    )

    records: list[tuple[_BoosterStats, GrasshopperConfig]] = []
    results: dict[str, BoosterResult] = {}

    with (
        ExitStack() as stack,
        ConnectionManager(address="127.0.0.1", telemetry_hz=args.hz) as km,
        PdgSolveService(workers=1, name="pdg-fleet") as svc,
        FleetRunner() as runner,
    ):
        try:
            raw_entries: list[tuple[str, str, str, VesselHandle, float, float, float]] = []
            for idx, (vessel_name, target_name) in enumerate(assignments):
                booster_id = f"b{idx}"
                handle = km.add_booster(
                    booster_id, vessel_name, control_hz=args.hz, telemetry_hz=args.hz
                )
                pad_lat, pad_lon = handle.surface_coordinates()
                body_info = handle.body_info()
                t_lat, t_lon = _resolve_target_preset(
                    target_name,
                    pad_lat=pad_lat,
                    pad_lon=pad_lon,
                    equatorial_radius=body_info.equatorial_radius,
                )
                km.register_target(booster_id, lon=t_lon, lat=t_lat)
                raw_entries.append(
                    (
                        booster_id,
                        vessel_name,
                        target_name,
                        handle,
                        t_lat,
                        t_lon,
                        body_info.atmosphere_depth,
                    )
                )

            km.start()

            init_snaps: dict[str, FlightState] = {}
            max_init_range = 0.0
            for booster_id, vessel_name, target_name, handle, t_lat, t_lon, _ in raw_entries:
                s0 = _wait_for_snapshot(handle)
                init_snaps[booster_id] = s0
                r0 = math.hypot(float(s0.position.x), float(s0.position.y))
                max_init_range = max(max_init_range, r0)
                _log(
                    f"[{vessel_name}]",
                    f"Connected -> {target_name} ({t_lat:.6f}, {t_lon:.6f}), "
                    f"range={r0:.1f} m, mass={s0.mass:.1f} kg, "
                    f"loaded={s0.loaded}, packed={s0.packed}",
                )

            max_span = max_init_range + 2.0 * args.altitude
            bubble_radius = max(_MIN_PHYSICS_RANGE_M, 2.0 * max_span)
            for booster_id, _, _, handle, _, _, _ in raw_entries:
                runner.physics_guard.register(booster_id, handle, bubble_radius)
            print(
                f"Set physics_range={bubble_radius:.0f} m on {len(raw_entries)} boosters",
                flush=True,
            )
            for booster_id, _, _, handle, _, _, _ in raw_entries:
                init_snaps[booster_id] = _wait_for_unpacked(handle)

            if not args.no_debug:
                km.enable_debug()

            missions: list[tuple[VesselHandle, GrasshopperMission, str, str]] = []
            for idx, (booster_id, vessel_name, target_name, handle, _, _, atmo_depth) in enumerate(
                raw_entries
            ):
                s0 = init_snaps[booster_id]
                frame = km.frame(booster_id, "target")
                up_ref = _horizontal_up_ref(s0)
                initial_parts = handle.part_count()
                initial_mass = float(s0.mass)

                handle.controls.apply(
                    throttle=0.0,
                    target_direction=(0.0, 0.0, 1.0),
                    up=up_ref,
                    roll_angle=0.0,
                    reference_frame=frame,
                    rcs=True,
                    legs=True,
                    brakes=False,
                )
                vessel_length = handle.sample_vessel_length(float(s0.surface_altitude))
                s_armed = handle.arm_engines()
                powered_torque = handle.sample_powered_pitch_torque()
                _log(
                    f"[{vessel_name}]",
                    f"Armed: avail={s_armed.available_thrust:.0f} N, "
                    f"Isp={s_armed.specific_impulse:.1f} s, len={vessel_length}, "
                    f"torque={powered_torque}",
                )

                body_ref = handle.body_spec
                g_ref = max(body_ref.surface_gravity, 0.1)
                caps_init = VehicleCapabilities.from_state(
                    body_ref,
                    s_armed,
                    prop,
                    env,
                    throttle_margin=base_cfg.throttle_margin,
                    powered_pitch_torque_nm=powered_torque,
                )
                a_up_est = max(0.80 * caps_init.a_brake_plan, 0.25 * g_ref)
                dh_coast_est = base_cfg.hop_altitude * a_up_est / (g_ref + a_up_est)
                v_meco_est = math.sqrt(2.0 * g_ref * dh_coast_est)
                beta_ref_alt = min(
                    max(0.5 * base_cfg.hop_altitude, 100.0),
                    0.25 * atmo_depth if atmo_depth > 0.0 else 5000.0,
                )
                beta_ref_speed = min(max(0.75 * v_meco_est, 30.0), 250.0)
                body_spec, drag_spec = handle.sample_predictor_specs(
                    mass=float(s_armed.mass),
                    beta_ref_altitude=beta_ref_alt,
                    beta_ref_speed=beta_ref_speed,
                )
                handle.controls.target_smoothing_time = caps_init.autopilot_smoothing_s
                if hasattr(handle.controls.auto_pilot, "pitch_yaw_attenuation_angle"):
                    handle.controls.pitch_yaw_attenuation_angle = (
                        caps_init.autopilot_attenuation_deg
                    )

                cfg = GrasshopperConfig(
                    mode=base_cfg.mode,
                    hop_altitude=base_cfg.hop_altitude,
                    divert_xy=(0.0, 0.0),
                    hover_duration=base_cfg.hover_duration,
                    propulsion=prop,
                    envelope=env,
                    vessel_length=vessel_length,
                    autopilot_smoothing_s=caps_init.autopilot_smoothing_s,
                    powered_pitch_torque_nm=powered_torque,
                )
                max_flight_s = (
                    float(args.max_flight_s)
                    if args.max_flight_s is not None
                    else max(
                        120.0,
                        6.0
                        * math.sqrt(2.0 * cfg.hop_altitude / max(body_spec.surface_gravity, 0.5))
                        + cfg.hover_duration
                        + 60.0,
                    )
                )

                drawer: AsyncDebugDrawer | None = None
                if not args.no_debug:
                    plan_color, trail_color = _DEBUG_PALETTE[idx % len(_DEBUG_PALETTE)]
                    drawer = stack.enter_context(
                        AsyncDebugDrawer(
                            handle.debug,
                            plan_color=plan_color,
                            trail_color=trail_color,
                        )
                    )
                mission = stack.enter_context(
                    GrasshopperMission(
                        body_spec,
                        drag_spec,
                        config=cfg,
                        solve_service=svc,
                        booster_id=booster_id,
                    )
                )
                mission.start(s_armed, plan_ascent=False)
                _log(f"[{vessel_name}]", "Warming up OpenSCvx PDG solvers...")
                mission.warmup()

                stats = _BoosterStats(
                    vessel_name=vessel_name,
                    target_name=target_name,
                    initial_parts=initial_parts,
                    final_parts=initial_parts,
                    final_situation=s_armed.situation.value,
                )
                observer = _BoosterObserver(
                    vessel_name=vessel_name,
                    target_name=target_name,
                    handle=handle,
                    mission=mission,
                    initial_mass=initial_mass,
                    prop=prop,
                    env=env,
                    stats=stats,
                )
                records.append((stats, cfg))
                missions.append((handle, mission, vessel_name, target_name))
                runner.add(
                    BoosterTask(
                        booster_id=booster_id,
                        label=vessel_name,
                        handle=handle,
                        mission=mission,
                        reference_frame=frame,
                        up_ref=up_ref,
                        control_hz=args.hz,
                        max_flight_s=max_flight_s,
                        drawer=drawer,
                        on_tick=observer.on_tick,
                        on_complete=observer.on_complete,
                    )
                )

            for handle, mission, _, _ in missions:
                s_fresh = _wait_for_snapshot(handle)
                mission.refresh_ascent(s_fresh)
            if not svc.wait_idle(timeout=20.0):
                raise RuntimeError("timed out waiting for initial fleet PDG solves")

            for _, _, vessel_name, target_name in missions:
                _log(
                    f"[{vessel_name}]",
                    f"GO -> {target_name} "
                    f"({base_cfg.mode.value}, alt={base_cfg.hop_altitude:.0f} m)",
                )
            results = runner.run_all()
        finally:
            try:
                km.abort_all()
            except Exception as exc:  # noqa: BLE001
                print(f"Warning: km.abort_all() failed: {exc}", flush=True)

    all_ok = bool(records) and len(results) == len(records)
    for stats, cfg in records:
        stats.print_report(cfg=cfg)
        if stats.error is not None or stats.final_phase != HopPhase.COMPLETE.value:
            all_ok = False
    for res in results.values():
        if not res.ok:
            all_ok = False
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
