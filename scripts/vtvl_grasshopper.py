"""Live VTVL Grasshopper hop demo driven by OpenSCvx PDG MPC and CommandGuard.

Connects to a running KSP + kRPC server through :class:`recovery.ConnectionManager`,
arms the active engine(s) safely at zero throttle, and executes a complete
constraint-compliant VTVL hop (vertical takeoff → lateral divert → apex hover
→ powered descent → soft vertical touchdown) using
:class:`recovery.missions.GrasshopperMission`.

Usage::

    python scripts/vtvl_grasshopper.py
    python scripts/vtvl_grasshopper.py --altitude 350 --divert-x 100 --log hop.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from contextlib import nullcontext
from dataclasses import dataclass
from pathlib import Path
from typing import Any, TextIO

import numpy as np

from recovery import AsyncDebugDrawer, ConnectionManager, FlightState, FramePacer, VesselHandle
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

_CSV_COLUMNS = [
    "t",
    "ut",
    "phase",
    "x",
    "y",
    "z",
    "h_agl",
    "vx",
    "vy",
    "vz",
    "mass",
    "thr_cmd",
    "thr_meas",
    "tilt_cmd_deg",
    "tilt_meas_deg",
    "ang_rate_deg_s",
    "engine_lit",
    "legs",
    "brakes",
    "center_engine_only",
    "plan_tgo",
    "tilt_clamped",
    "thr_clamped",
    "slew_limited",
    "solver_error",
]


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


def _horizontal_up_ref(state: FlightState) -> tuple[float, float, float]:
    """Project the vessel dorsal axis onto the target horizontal plane.

    Keeping ``up`` horizontal avoids the zenith gimbal-lock roll flip when the
    rocket nose points straight up (+z).
    """
    dorsal = np.array([-state.bottom_axis.x, -state.bottom_axis.y, 0.0], dtype=float)
    norm = float(np.linalg.norm(dorsal))
    if norm < 1e-6:
        return (1.0, 0.0, 0.0)
    unit = dorsal / norm
    return (float(unit[0]), float(unit[1]), 0.0)


def _resolve_target_site(
    args: argparse.Namespace,
    *,
    pad_lat: float,
    pad_lon: float,
    equatorial_radius: float,
) -> tuple[float, float, str]:
    custom_target = args.target_lat is not None and args.target_lon is not None
    if custom_target:
        return float(args.target_lat), float(args.target_lon), "custom"
    if args.target == "pad":
        return pad_lat, pad_lon, "pad"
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
    site = site_map[args.target]
    return site.lat, site.lon, str(args.target)


@dataclass(slots=True)
class _FlightStats:
    initial_parts: int
    final_parts: int
    final_situation: str
    duration_s: float = 0.0
    peak_agl: float = 0.0
    max_divert: float = 0.0
    fuel_burned: float = 0.0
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

    def finalize(
        self,
        *,
        duration_s: float,
        initial_mass: float,
        state: FlightState,
        final_parts: int,
    ) -> None:
        self.duration_s = duration_s
        self.fuel_burned = max(initial_mass - float(state.mass), 0.0)
        self.final_situation = state.situation.value
        self.final_parts = final_parts

    def print_report(self, *, mission: GrasshopperMission, cfg: GrasshopperConfig) -> None:
        prop = cfg.propulsion
        env = cfg.envelope
        print("\n================ POST-FLIGHT COMPLIANCE REPORT ================")
        print(f"Final phase        : {mission.phase.value}")
        print(f"Final situation    : {self.final_situation}")
        print(f"Parts intact       : {self.final_parts} / {self.initial_parts}")
        print(f"Flight duration    : {self.duration_s:.2f} s")
        print(f"Peak AGL           : {self.peak_agl:.2f} m (target {cfg.hop_altitude:.1f} m)")
        print(
            f"Max divert         : {self.max_divert:.2f} m "
            f"(target {math.hypot(*cfg.divert_xy):.1f} m)"
        )
        print(f"Propellant burned  : {self.fuel_burned:.1f} kg")
        print(f"Restarts used      : {mission.restarts_used} / {prop.max_restarts}")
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
        print(
            f"Meas throttle(stdy): [{self.min_meas_thr:.4f}, {self.max_meas_thr:.4f}]"
        )
        print(
            f"Max cmd tilt       : {self.max_cmd_tilt:.2f} deg "
            f"(limit {env.max_tilt_deg:.1f} deg, violations={self.cmd_tilt_violations})"
        )
        print(
            f"Max body tilt meas : {self.max_body_tilt:.2f} deg "
            f"(limit {env.max_tilt_deg:.1f} deg, violations={self.body_tilt_violations})"
        )
        print(f"Max angular rate   : {self.max_ang_rate:.2f} deg/s")
        print("===============================================================\n")


class _FlightCsvLogger:
    """Context-managed CSV flight telemetry writer."""

    def __init__(self, path: Path | None) -> None:
        self._path = path
        self._file: TextIO | None = None
        self._writer: Any = None

    def __enter__(self) -> _FlightCsvLogger:
        if self._path is not None:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            self._file = self._path.open("w", newline="", encoding="utf-8")
            self._writer = csv.writer(self._file)
            self._writer.writerow(_CSV_COLUMNS)
        return self

    def __exit__(self, *_: object) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
            self._writer = None

    def write(
        self,
        *,
        t_elapsed: float,
        state: FlightState,
        cmd: MissionCommand,
        h_agl: float,
        body_tilt: float,
        ang_rate: float,
        plan_tgo: float,
    ) -> None:
        if self._writer is None:
            return
        self._writer.writerow(
            [
                f"{t_elapsed:.3f}",
                f"{state.ut:.3f}",
                cmd.phase.value,
                f"{state.position.x:.3f}",
                f"{state.position.y:.3f}",
                f"{state.position.z:.3f}",
                f"{h_agl:.3f}",
                f"{state.velocity.x:.3f}",
                f"{state.velocity.y:.3f}",
                f"{state.velocity.z:.3f}",
                f"{state.mass:.2f}",
                f"{cmd.throttle:.4f}",
                f"{state.throttle:.4f}",
                f"{cmd.guarded.tilt_deg:.3f}",
                f"{body_tilt:.3f}",
                f"{ang_rate:.3f}",
                int(cmd.engine_lit),
                -1 if cmd.legs is None else int(cmd.legs),
                -1 if cmd.brakes is None else int(cmd.brakes),
                int(cmd.center_engine_only),
                f"{plan_tgo:.2f}" if math.isfinite(plan_tgo) else "",
                int(cmd.guarded.tilt_clamped),
                int(cmd.guarded.throttle_clamped),
                int(cmd.guarded.slew_limited),
                cmd.solver_error or "",
            ]
        )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Execute a constraint-compliant VTVL Grasshopper hop in KSP."
    )
    parser.add_argument("--vessel", default="VTVL", help="Target vessel name (default: VTVL)")
    parser.add_argument("--altitude", type=float, default=350.0, help="Hop apex AGL (m)")
    parser.add_argument(
        "--target",
        choices=("pad", "launchpad", "lz1", "lz2", "lz3", "vab", "vab_a", "vab_b"),
        default="pad",
        help="Landing target preset (default: pad = launch location)",
    )
    parser.add_argument("--target-lat", type=float, default=None, help="Custom target lat (deg)")
    parser.add_argument("--target-lon", type=float, default=None, help="Custom target lon (deg)")
    parser.add_argument(
        "--divert-x",
        type=float,
        default=None,
        help="Divert target X (m); defaults to 100 for --target pad, 0 for remote LZ",
    )
    parser.add_argument("--divert-y", type=float, default=0.0, help="Divert target Y (m)")
    parser.add_argument(
        "--mode",
        choices=("continuous", "coast_relight"),
        default="continuous",
        help="Propulsion profile (default: continuous)",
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
        help="Optional safety timeout (s); auto-derived from hop kinematics if omitted",
    )
    parser.add_argument(
        "--center-engine-ag",
        type=int,
        default=None,
        help="Optional action group toggling outer engines to leave center engine only (e.g. 1)",
    )
    parser.add_argument(
        "--no-debug", action="store_true", help="Disable in-game debug trajectory drawing"
    )
    parser.add_argument(
        "--log", type=Path, default=None, help="Optional CSV telemetry output path"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    if (args.target_lat is None) != (args.target_lon is None):
        raise ValueError("must supply both --target-lat and --target-lon together")
    custom_target = args.target_lat is not None and args.target_lon is not None
    is_remote_target = custom_target or args.target != "pad"
    divert_x = (
        float(args.divert_x)
        if args.divert_x is not None
        else (0.0 if is_remote_target else 100.0)
    )
    prop = PropulsionConstraints(min_throttle=args.min_throttle, max_throttle=args.max_throttle)
    env = FlightEnvelope(max_tilt_deg=args.max_tilt)
    base_cfg = GrasshopperConfig(
        mode=HopMode(args.mode),
        hop_altitude=args.altitude,
        divert_xy=(divert_x, args.divert_y),
        hover_duration=args.hover_time,
        propulsion=prop,
        envelope=env,
    )

    with (
        _FlightCsvLogger(args.log) as csv_log,
        ConnectionManager(address="127.0.0.1", telemetry_hz=args.hz) as km,
    ):
        b = km.add_booster("vtvl", args.vessel, control_hz=args.hz, telemetry_hz=args.hz)
        pad_lat, pad_lon = b.surface_coordinates()
        body_info = b.body_info()
        target_lat, target_lon, target_label = _resolve_target_site(
            args,
            pad_lat=pad_lat,
            pad_lon=pad_lon,
            equatorial_radius=body_info.equatorial_radius,
        )
        km.register_target("vtvl", lon=target_lon, lat=target_lat)
        km.start()

        s0 = _wait_for_snapshot(b)
        frame = km.frame("vtvl", "target")
        up_ref = _horizontal_up_ref(s0)
        initial_parts = b.part_count()
        initial_mass = float(s0.mass)
        init_range = math.hypot(float(s0.position.x), float(s0.position.y))

        b.controls.apply(
            throttle=0.0,
            target_direction=(0.0, 0.0, 1.0),
            up=up_ref,
            roll_angle=0.0,
            reference_frame=frame,
            rcs=True,
            legs=True,
            brakes=False,
        )

        vessel_length = b.sample_vessel_length(float(s0.surface_altitude))
        print(
            f"Connected to {args.vessel!r} at lat={pad_lat:.6f}, lon={pad_lon:.6f} -> "
            f"target={target_label} ({target_lat:.6f}, {target_lon:.6f}), "
            f"range={init_range:.1f} m, "
            f"mass={initial_mass:.1f} kg, len={vessel_length}, "
            f"up_ref={tuple(round(c, 3) for c in up_ref)}"
        )
        s_armed = b.arm_engines()
        powered_torque = b.sample_powered_pitch_torque()
        print(
            f"Engine armed safely: avail_thrust={s_armed.available_thrust:.0f} N, "
            f"Isp={s_armed.specific_impulse:.1f} s, "
            f"TWR_sl={s_armed.available_thrust / (s_armed.mass * 9.80665):.3f}, "
            f"est_torque={powered_torque}"
        )
        center_frac: float | None = None
        ag_center_state: bool | None = None
        if args.center_engine_ag is not None:
            center_frac, ag_center_state = b.probe_center_engine_action_group(
                int(args.center_engine_ag), float(s_armed.available_thrust)
            )
            if center_frac is not None:
                print(
                    f"AG{args.center_engine_ag} probe: center_thrust_fraction="
                    f"{center_frac:.4f} (active_state={ag_center_state})"
                )
            else:
                print(
                    f"Warning: AG{args.center_engine_ag} probe did not isolate a subset of "
                    "engines; ignoring --center-engine-ag"
                )
            s_armed = _wait_for_snapshot(b)
            b.controls.apply(
                throttle=0.0,
                target_direction=(0.0, 0.0, 1.0),
                up=up_ref,
                roll_angle=0.0,
                reference_frame=frame,
                rcs=True,
                legs=True,
                brakes=False,
            )

        body_ref = b.body_spec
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
        atmo_depth = body_info.atmosphere_depth
        beta_ref_alt = min(
            max(0.5 * base_cfg.hop_altitude, 100.0),
            0.25 * atmo_depth if atmo_depth > 0.0 else 5000.0,
        )
        beta_ref_speed = min(max(0.75 * v_meco_est, 30.0), 250.0)
        body_spec, drag_spec = b.sample_predictor_specs(
            mass=float(s_armed.mass),
            beta_ref_altitude=beta_ref_alt,
            beta_ref_speed=beta_ref_speed,
        )
        b.controls.target_smoothing_time = caps_init.autopilot_smoothing_s
        if hasattr(b.controls.auto_pilot, "pitch_yaw_attenuation_angle"):
            b.controls.pitch_yaw_attenuation_angle = caps_init.autopilot_attenuation_deg
        cfg = GrasshopperConfig(
            mode=base_cfg.mode,
            hop_altitude=base_cfg.hop_altitude,
            divert_xy=base_cfg.divert_xy,
            hover_duration=base_cfg.hover_duration,
            propulsion=prop,
            envelope=env,
            vessel_length=vessel_length,
            autopilot_smoothing_s=caps_init.autopilot_smoothing_s,
            powered_pitch_torque_nm=powered_torque,
            center_thrust_fraction=center_frac,
        )
        max_flight_s = (
            float(args.max_flight_s)
            if args.max_flight_s is not None
            else max(
                120.0,
                6.0 * math.sqrt(2.0 * cfg.hop_altitude / max(body_spec.surface_gravity, 0.5))
                + cfg.hover_duration
                + 60.0,
            )
        )
        print(
            f"Sampled specs: body={body_info.name}, "
            f"g0={body_spec.surface_gravity:.4f} m/s^2, "
            f"beta={drag_spec.ballistic_coefficient:.1f} kg/m^2, "
            f"cd_area={drag_spec.cd_area}"
        )

        debug_cm: Any = nullcontext(None)
        if not args.no_debug:
            km.enable_debug()
            debug_cm = AsyncDebugDrawer(b.debug)

        with (
            debug_cm as drawer,
            GrasshopperMission(body_spec, drag_spec, config=cfg) as mission,
        ):
            mission.start(s_armed, plan_ascent=False)
            derived = mission.derived
            if derived is None:
                raise RuntimeError("mission did not initialize derived parameters")
            t = derived.tuning
            dcaps = t.capabilities
            print(
                f"Adaptive params: TWR=[{dcaps.twr_min:.2f}, {dcaps.twr_max:.2f}] "
                f"can_hover={dcaps.can_hover} alpha_pow={dcaps.alpha_att_powered:.2f} "
                f"alpha_cst={dcaps.alpha_att_coast:.4f} rad/s^2 "
                f"slew_lim={dcaps.cmd_max_angular_rate_deg_s:.1f}deg/s "
                f"t_smooth={dcaps.autopilot_smoothing_s:.3f}s "
                f"atten={dcaps.autopilot_attenuation_deg:.2f}deg "
                f"tau_att={dcaps.tau_att:.3f}s "
                f"tilt_cmd/plan={t.cmd_max_tilt_deg:.1f}/{t.plan_max_tilt_deg:.1f}deg "
                f"pad_clear={derived.pad_clear_height:.1f}m@{derived.pad_clear_throttle:.2f} "
                f"gate={t.h_gate:.1f}m/{t.v_gate:.2f}m/s "
                f"a_term={t.a_term:.2f}m/s^2 flare={t.h_flare:.1f}m "
                f"meco={derived.meco_h_agl:.1f}m timeout={max_flight_s:.0f}s"
            )
            print("Warming up OpenSCvx PDG solvers...", flush=True)
            mission.warmup()
            s_launch = _wait_for_snapshot(b)
            mission.refresh_ascent(s_launch)
            mission.wait_planners_idle(timeout=10.0)

            pad_z = float(mission.landing_target.position[2])
            pacer = FramePacer(hz=args.hz)
            t0_ut = float(s_launch.ut)
            last_step_ut: float | None = None
            last_log_wall = -1.0
            last_plan_draw_wall = -1.0
            last_trail_wall = -1.0
            last_phase: HopPhase | None = None
            last_brakes: bool | None = False
            last_center_only = False
            stats = _FlightStats(
                initial_parts=initial_parts,
                final_parts=initial_parts,
                final_situation=s_launch.situation.value,
            )

            print(
                f"\nLaunching {cfg.mode.value} hop: "
                f"alt={cfg.hop_altitude:.0f} m, divert=({cfg.divert_xy[0]:.0f}, "
                f"{cfg.divert_xy[1]:.0f}) m, throttle=[{prop.min_throttle:.2f}, "
                f"{prop.max_throttle:.2f}], max_tilt={env.max_tilt_deg:.1f} deg"
            )
            try:
                while True:
                    pacer.tick()
                    now_wall = time.monotonic()
                    tel_err = b.telemetry_error
                    if tel_err is not None:
                        raise RuntimeError(f"telemetry error: {tel_err}")
                    s = b.snapshot()
                    if s is None:
                        continue
                    now_ut = float(s.ut)
                    if last_step_ut is not None and now_ut <= last_step_ut:
                        continue
                    last_step_ut = now_ut
                    t_game = max(now_ut - t0_ut, 0.0)
                    if t_game > max_flight_s:
                        raise RuntimeError(
                            f"safety timeout exceeded ({max_flight_s:.0f} s game time) "
                            f"in phase {mission.phase.value}"
                        )

                    cmd = mission.step(s)
                    if (
                        cmd.center_engine_only != last_center_only
                        and args.center_engine_ag is not None
                        and ag_center_state is not None
                    ):
                        target_ag_state = (
                            ag_center_state
                            if cmd.center_engine_only
                            else (not ag_center_state)
                        )
                        b.controls.set_action_group(int(args.center_engine_ag), target_ag_state)
                        eng_label = (
                            f"CENTER ENGINE ONLY (AG{args.center_engine_ag})"
                            if cmd.center_engine_only
                            else "ALL ENGINES"
                        )
                        print(f"[{t_game:5.1f}s] Engine mode -> {eng_label}", flush=True)
                        last_center_only = cmd.center_engine_only
                    b.controls.apply(
                        throttle=cmd.throttle,
                        target_direction=cmd.nose,
                        up=up_ref,
                        roll_angle=0.0,
                        reference_frame=frame,
                        rcs=cmd.rcs,
                        legs=cmd.legs,
                        brakes=cmd.brakes,
                    )
                    if cmd.brakes is not None and cmd.brakes != last_brakes:
                        state_label = "DEPLOYED" if cmd.brakes else "STOWED"
                        print(
                            f"[{t_game:5.1f}s] Aero brakes/grid fins -> {state_label}",
                            flush=True,
                        )
                        last_brakes = cmd.brakes

                    h_agl = float(s.position.z) - pad_z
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

                    stats.record_tick(
                        state=s,
                        cmd=cmd,
                        h_agl=h_agl,
                        divert=divert,
                        vh=vh,
                        body_tilt=body_tilt,
                        ang_rate=ang_rate,
                        now_ut=now_ut,
                        prop=prop,
                        env=env,
                    )
                    csv_log.write(
                        t_elapsed=t_game,
                        state=s,
                        cmd=cmd,
                        h_agl=h_agl,
                        body_tilt=body_tilt,
                        ang_rate=ang_rate,
                        plan_tgo=plan_tgo,
                    )

                    if cmd.phase != last_phase or now_wall - last_log_wall >= 1.0:
                        tgo_s = f"{plan_tgo:4.1f}s" if math.isfinite(plan_tgo) else "   - "
                        print(
                            f"[{t_game:5.1f}s] {cmd.phase.value:18s} "
                            f"h={h_agl:6.1f}m xy=({s.position.x:5.1f},{s.position.y:5.1f}) "
                            f"vz={s.velocity.z:5.1f} vh={vh:4.1f} "
                            f"thr={cmd.throttle:.2f}/{s.throttle:.2f} "
                            f"tilt={cmd.guarded.tilt_deg:4.1f}/{body_tilt:4.1f}deg "
                            f"tgo={tgo_s}"
                            + (f" ERR={cmd.solver_error}" if cmd.solver_error else ""),
                            flush=True,
                        )
                        last_phase = cmd.phase
                        last_log_wall = now_wall

                    if drawer is not None and now_wall - last_plan_draw_wall >= 0.5:
                        if cmd.active_plan is not None:
                            drawer.submit_plan(cmd.active_plan.positions)
                        last_plan_draw_wall = now_wall
                    if drawer is not None and now_wall - last_trail_wall >= 0.5:
                        drawer.submit_trail(
                            (float(s.position.x), float(s.position.y), float(s.position.z))
                        )
                        last_trail_wall = now_wall

                    if cmd.done:
                        stats.finalize(
                            duration_s=t_game,
                            initial_mass=initial_mass,
                            state=s,
                            final_parts=b.part_count(),
                        )
                        break
            finally:
                km.abort_all()

            stats.print_report(mission=mission, cfg=cfg)
            return 0 if mission.phase == HopPhase.COMPLETE else 1


if __name__ == "__main__":
    raise SystemExit(main())
