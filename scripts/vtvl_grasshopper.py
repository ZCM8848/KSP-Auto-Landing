"""Live VTVL Grasshopper hop demo driven by G-FOLD MPC and CommandGuard.

Connects to a running KSP + kRPC server through :class:`recovery.ConnectionManager`,
arms the active engine(s) safely at zero throttle, and executes a complete
constraint-compliant VTVL hop (vertical takeoff → lateral divert → apex hover
→ powered descent → soft vertical touchdown) using
:class:`recovery.guidance.GrasshopperMission`.

Usage::

    python scripts/vtvl_grasshopper.py
    python scripts/vtvl_grasshopper.py --altitude 350 --divert-x 100 --log hop.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

from recovery import ConnectionManager, FlightState, FramePacer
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
)
from recovery.guidance import (
    FlightEnvelope,
    GrasshopperConfig,
    GrasshopperMission,
    HopMode,
    HopPhase,
    PropulsionConstraints,
    VehicleCapabilities,
    tilt_angle_deg,
)


def _wait_for_snapshot(
    booster: Any, *, timeout: float = 10.0
) -> FlightState:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        err = booster.telemetry_error
        if err is not None:
            raise RuntimeError(f"telemetry failed while waiting for snapshot: {err}")
        snap = booster.snapshot()
        if snap is not None:
            return snap  # type: ignore[no-any-return]
        time.sleep(0.02)
    raise RuntimeError(f"no telemetry snapshot received within {timeout:.1f} s")


class _AsyncDebugDrawer:
    """Non-blocking background drawer so debug RPCs never stall the 50 Hz loop."""

    def __init__(self, debug_proxy: Any) -> None:
        self._debug = debug_proxy
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._plan_pts: np.ndarray | None = None
        self._plan_dirty = False
        self._trail_queue: list[tuple[float, float, float]] = []
        self._last_trail_pt: tuple[float, float, float] | None = None
        self._thread = threading.Thread(
            target=self._run, name="vtvl-debug-draw", daemon=True
        )

    def start(self) -> None:
        self._debug.reference_frame(frame_name="target", length=15.0)
        self._thread.start()

    def submit_plan(self, positions: np.ndarray) -> None:
        # Downsample plan to <= 12 points to keep drawing lightweight.
        n = positions.shape[0]
        if n > 12:
            idx = np.linspace(0, n - 1, 12, dtype=int)
            pts = np.array(positions[idx], dtype=float)
        else:
            pts = np.array(positions, dtype=float)
        with self._lock:
            self._plan_pts = pts
            self._plan_dirty = True

    def submit_trail(self, point: tuple[float, float, float]) -> None:
        with self._lock:
            self._trail_queue.append(point)

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.5)

    def _run(self) -> None:
        while not self._stop.is_set():
            plan_pts: np.ndarray | None = None
            trail_pts: list[tuple[float, float, float]] = []
            with self._lock:
                if self._plan_dirty and self._plan_pts is not None:
                    plan_pts = self._plan_pts
                    self._plan_dirty = False
                if self._trail_queue:
                    trail_pts = self._trail_queue
                    self._trail_queue = []
            try:
                if plan_pts is not None and len(plan_pts) >= 2:
                    self._debug.trajectory(
                        plan_pts,
                        name="gfold_plan",
                        frame_name="target",
                        color=(0.0, 1.0, 0.3),
                        thickness=0.35,
                    )
                for pt in trail_pts:
                    if self._last_trail_pt is not None:
                        self._debug.line(
                            self._last_trail_pt,
                            pt,
                            frame_name="target",
                            color=(0.2, 0.8, 1.0),
                            thickness=0.25,
                        )
                    self._last_trail_pt = pt
            except Exception:
                return
            time.sleep(0.1)


def _horizontal_up_ref(state: FlightState) -> tuple[float, float, float]:
    """Project the vessel dorsal axis onto the target horizontal plane.

    Keeping ``up`` horizontal avoids the zenith gimbal-lock roll flip when the
    rocket nose points straight up (+z).
    """
    dorsal = np.array(
        [-state.bottom_axis.x, -state.bottom_axis.y, 0.0], dtype=float
    )
    norm = float(np.linalg.norm(dorsal))
    if norm < 1e-6:
        return (1.0, 0.0, 0.0)
    unit = dorsal / norm
    return (float(unit[0]), float(unit[1]), 0.0)


def _arm_engines_safely(booster: Any, *, timeout: float = 5.0) -> FlightState:
    """Activate all fuelled engines at zero throttle and wait for thrust to settle."""
    booster.controls.apply(throttle=0.0)
    engines = list(booster.raw.parts.engines)
    if not engines:
        raise RuntimeError("vessel has no engine parts")
    fuelled = [e for e in engines if bool(getattr(e, "has_fuel", True))]
    if not fuelled:
        fuelled = engines
    for eng in fuelled:
        if not eng.active:
            eng.active = True
    deadline = time.monotonic() + timeout
    prev_thrust = -1.0
    stable_since: float | None = None
    while time.monotonic() < deadline:
        now = time.monotonic()
        all_active = all(bool(e.active) for e in fuelled)
        expected = sum(
            float(e.available_thrust if e.available_thrust > 0.0 else e.max_thrust)
            for e in fuelled
        )
        snap = booster.snapshot()
        if (
            all_active
            and expected > 0.0
            and snap is not None
            and snap.specific_impulse > 0.0
            and snap.available_thrust >= 0.98 * expected
        ):
            cur_thrust = float(snap.available_thrust)
            if (
                prev_thrust > 0.0
                and abs(cur_thrust - prev_thrust) <= 0.01 * max(cur_thrust, 1.0)
            ):
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 0.10:
                    return snap  # type: ignore[no-any-return]
            else:
                stable_since = None
            prev_thrust = cur_thrust
        else:
            stable_since = None
            prev_thrust = -1.0
        time.sleep(0.02)
    raise RuntimeError(
        "engine arming timed out waiting for all fuelled engines to settle"
    )


def _probe_center_engine_ag(
    booster: Any, ag: int, full_thrust: float
) -> tuple[float | None, bool | None]:
    """Probe an action group on the pad (throttle=0) to detect center-engine ratio."""
    engines = list(booster.raw.parts.engines)
    fuelled = [e for e in engines if bool(getattr(e, "has_fuel", True))] or engines
    n_total = len(fuelled)
    if n_total < 2 or full_thrust <= 0.0:
        return None, None

    ag_init = bool(booster.controls.get_action_group(ag))
    ag_center_state = not ag_init
    frac: float | None = None
    try:
        booster.controls.set_action_group(ag, ag_center_state)
        deadline = time.monotonic() + 0.5
        prev_thr = -1.0
        stable_since: float | None = None
        while time.monotonic() < deadline:
            now = time.monotonic()
            active = [e for e in fuelled if bool(e.active)]
            if 0 < len(active) < n_total:
                t_center = sum(
                    float(e.available_thrust if e.available_thrust > 0.0 else e.max_thrust)
                    for e in active
                )
                if t_center <= 0.0:
                    snap = booster.snapshot()
                    if snap is not None:
                        t_center = float(snap.available_thrust)
                if (
                    t_center > 0.0
                    and prev_thr > 0.0
                    and abs(t_center - prev_thr) <= 0.01 * t_center
                ):
                    if stable_since is None:
                        stable_since = now
                    if now - stable_since >= 0.10:
                        cand = t_center / full_thrust
                        if 0.05 < cand < 0.95:
                            frac = cand
                        break
                else:
                    stable_since = None
                prev_thr = t_center
            else:
                stable_since = None
                prev_thr = -1.0
            time.sleep(0.02)
    finally:
        booster.controls.set_action_group(ag, ag_init)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            if all(bool(e.active) for e in fuelled):
                break
            time.sleep(0.02)
        if not all(bool(e.active) for e in fuelled):
            for eng in fuelled:
                if not eng.active:
                    eng.active = True
        _arm_engines_safely(booster)

    if frac is None:
        print(
            f"Warning: AG{ag} probe did not isolate a subset of engines "
            f"(total={n_total}); ignoring --center-engine-ag"
        )
        return None, None
    return frac, ag_center_state


def _sample_vessel_length(booster: Any, surface_altitude: float) -> float | None:
    """Compute physical standing height immune to engine plume/FX bounding boxes."""
    try:
        frame = booster.raw.reference_frame
        max_y = max(float(p.bounding_box(frame)[1][1]) for p in booster.raw.parts.all)
        length = max_y + float(surface_altitude)
        return length if (math.isfinite(length) and length > 0.5) else None
    except Exception:
        return None


def _sample_powered_pitch_torque(booster: Any) -> float | None:
    """Estimate pitch/yaw control torque (N·m) from engine gimbal + reaction wheels."""
    try:
        frame = booster.raw.reference_frame
        total = 0.0
        for eng in booster.raw.parts.engines:
            if getattr(eng, "gimballed", False):
                g_deg = float(getattr(eng, "gimbal_range", 0.0))
                if g_deg > 0.0:
                    thrust = float(
                        eng.available_thrust
                        if eng.available_thrust > 0.0
                        else eng.max_thrust
                    )
                    lever = abs(float(eng.part.position(frame)[1]))
                    total += thrust * math.sin(math.radians(g_deg)) * lever
        rw = booster.raw.available_reaction_wheel_torque
        rw_pitch = max(abs(float(rw[0][0])), abs(float(rw[1][0])))
        rw_yaw = max(abs(float(rw[0][2])), abs(float(rw[1][2])))
        total += min(rw_pitch, rw_yaw)
        return total if (math.isfinite(total) and total > 0.0) else None
    except Exception:
        return None


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Execute a constraint-compliant VTVL Grasshopper hop in KSP."
    )
    parser.add_argument("--vessel", default="VTVL", help="Target vessel name (default: VTVL)")
    parser.add_argument("--altitude", type=float, default=350.0, help="Hop apex AGL (m)")
    parser.add_argument(
        "--target",
        choices=("pad", "launchpad", "lz1", "lz2", "lz3", "vab"),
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


def _print_report(
    *,
    mission: GrasshopperMission,
    cfg: GrasshopperConfig,
    stats: dict[str, Any],
) -> None:
    prop = cfg.propulsion
    env = cfg.envelope
    print("\n================ POST-FLIGHT COMPLIANCE REPORT ================")
    print(f"Final phase        : {mission.phase.value}")
    print(f"Final situation    : {stats['final_situation']}")
    print(f"Parts intact       : {stats['final_parts']} / {stats['initial_parts']}")
    print(f"Flight duration    : {stats['duration_s']:.2f} s")
    print(f"Peak AGL           : {stats['peak_agl']:.2f} m (target {cfg.hop_altitude:.1f} m)")
    print(
        f"Max divert         : {stats['max_divert']:.2f} m "
        f"(target {math.hypot(*cfg.divert_xy):.1f} m)"
    )
    print(f"Propellant burned  : {stats['fuel_burned']:.1f} kg")
    print(f"Restarts used      : {mission.restarts_used} / {prop.max_restarts}")
    print("--- Touchdown ---")
    print(f"Horizontal miss    : {stats['td_miss']:.3f} m")
    print(f"Vertical speed     : {stats['td_vz']:.3f} m/s (target {-env.touchdown_speed:.2f} m/s)")
    print(f"Horizontal speed   : {stats['td_vh']:.3f} m/s")
    print(f"Touchdown tilt     : {stats['td_tilt']:.3f} deg")
    print("--- Constraints ---")
    print(
        f"Cmd throttle (lit) : [{stats['min_cmd_thr']:.4f}, {stats['max_cmd_thr']:.4f}] "
        f"vs [{prop.min_throttle:.2f}, {prop.max_throttle:.2f}] "
        f"(violations={stats['cmd_thr_violations']})"
    )
    print(
        f"Meas throttle(stdy): [{stats['min_meas_thr']:.4f}, {stats['max_meas_thr']:.4f}]"
    )
    print(
        f"Max cmd tilt       : {stats['max_cmd_tilt']:.2f} deg "
        f"(limit {env.max_tilt_deg:.1f} deg, violations={stats['cmd_tilt_violations']})"
    )
    print(
        f"Max body tilt meas : {stats['max_body_tilt']:.2f} deg "
        f"(limit {env.max_tilt_deg:.1f} deg, violations={stats['body_tilt_violations']})"
    )
    print(f"Max angular rate   : {stats['max_ang_rate']:.2f} deg/s")
    print("===============================================================\n")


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
    prop = PropulsionConstraints(
        min_throttle=args.min_throttle,
        max_throttle=args.max_throttle,
    )
    env = FlightEnvelope(max_tilt_deg=args.max_tilt)
    base_cfg = GrasshopperConfig(
        mode=HopMode(args.mode),
        hop_altitude=args.altitude,
        divert_xy=(divert_x, args.divert_y),
        hover_duration=args.hover_time,
        propulsion=prop,
        envelope=env,
    )

    csv_file: Any = None
    csv_writer: Any = None
    if args.log is not None:
        args.log.parent.mkdir(parents=True, exist_ok=True)
        csv_file = args.log.open("w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            [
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
        )

    mission: GrasshopperMission | None = None
    try:
        with ConnectionManager(address="127.0.0.1", telemetry_hz=args.hz) as km:
            b = km.add_booster("vtvl", args.vessel, control_hz=args.hz, telemetry_hz=args.hz)
            surface_flight = b.raw.flight(b.raw.surface_reference_frame)
            pad_lat = float(surface_flight.latitude)
            pad_lon = float(surface_flight.longitude)
            is_jnsq = float(b.raw.orbit.body.equatorial_radius) > 1_000_000.0
            if custom_target:
                target_lat = float(args.target_lat)
                target_lon = float(args.target_lon)
                target_label = "custom"
            elif args.target == "pad":
                target_lat, target_lon = pad_lat, pad_lon
                target_label = "pad"
            else:
                site_map = (
                    {
                        "launchpad": LAUNCHPAD_JNSQ,
                        "lz1": LZ1_JNSQ,
                        "lz2": LZ2_JNSQ,
                        "lz3": LZ3_JNSQ,
                        "vab": VAB_A_JNSQ,
                    }
                    if is_jnsq
                    else {
                        "launchpad": LAUNCHPAD_STOCK,
                        "lz1": LZ1_STOCK,
                        "lz2": LZ2_STOCK,
                        "lz3": LZ3_STOCK,
                        "vab": LAUNCHPAD_STOCK,
                    }
                )
                site = site_map[args.target]
                target_lat, target_lon = site.lat, site.lon
                target_label = args.target
            km.register_target("vtvl", lon=target_lon, lat=target_lat)
            km.start()

            s0 = _wait_for_snapshot(b)
            frame = km.frame("vtvl", "target")
            up_ref = _horizontal_up_ref(s0)
            initial_parts = len(b.raw.parts.all)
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

            vessel_length = _sample_vessel_length(b, float(s0.surface_altitude))
            print(
                f"Connected to {args.vessel!r} at lat={pad_lat:.6f}, lon={pad_lon:.6f} -> "
                f"target={target_label} ({target_lat:.6f}, {target_lon:.6f}), "
                f"range={init_range:.1f} m, "
                f"mass={initial_mass:.1f} kg, len={vessel_length}, "
                f"up_ref={tuple(round(c, 3) for c in up_ref)}"
            )
            s_armed = _arm_engines_safely(b)
            powered_torque = _sample_powered_pitch_torque(b)
            print(
                f"Engine armed safely: avail_thrust={s_armed.available_thrust:.0f} N, "
                f"Isp={s_armed.specific_impulse:.1f} s, "
                f"TWR_sl={s_armed.available_thrust / (s_armed.mass * 9.80665):.3f}, "
                f"est_torque={powered_torque}"
            )
            center_frac: float | None = None
            ag_center_state: bool | None = None
            if args.center_engine_ag is not None:
                center_frac, ag_center_state = _probe_center_engine_ag(
                    b, int(args.center_engine_ag), float(s_armed.available_thrust)
                )
                if center_frac is not None:
                    print(
                        f"AG{args.center_engine_ag} probe: center_thrust_fraction="
                        f"{center_frac:.4f} (active_state={ag_center_state})"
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
            atmo_depth = float(b.raw.orbit.body.atmosphere_depth)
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
                    6.0
                    * math.sqrt(
                        2.0 * cfg.hop_altitude / max(body_spec.surface_gravity, 0.5)
                    )
                    + cfg.hover_duration
                    + 60.0,
                )
            )
            print(
                f"Sampled specs: body={b.raw.orbit.body.name}, "
                f"g0={body_spec.surface_gravity:.4f} m/s^2, "
                f"beta={drag_spec.ballistic_coefficient:.1f} kg/m^2, "
                f"cd_area={drag_spec.cd_area}"
            )

            debug_enabled = not args.no_debug
            drawer: _AsyncDebugDrawer | None = None
            if debug_enabled:
                km.enable_debug()
                drawer = _AsyncDebugDrawer(b.debug)
                drawer.start()

            mission = GrasshopperMission(body_spec, drag_spec, config=cfg)
            mission.start(s_armed)
            derived = mission.derived
            assert derived is not None
            dcaps = derived.capabilities
            print(
                f"Adaptive params: TWR=[{dcaps.twr_min:.2f}, {dcaps.twr_max:.2f}] "
                f"can_hover={dcaps.can_hover} alpha_pow={dcaps.alpha_att_powered:.2f} "
                f"alpha_cst={dcaps.alpha_att_coast:.4f} rad/s^2 "
                f"slew_lim={dcaps.cmd_max_angular_rate_deg_s:.1f}deg/s "
                f"t_smooth={dcaps.autopilot_smoothing_s:.3f}s "
                f"atten={dcaps.autopilot_attenuation_deg:.2f}deg "
                f"tau_att={dcaps.tau_att:.3f}s "
                f"tilt_cmd/plan={derived.cmd_max_tilt_deg:.1f}/{derived.plan_max_tilt_deg:.1f}deg "
                f"pad_clear={derived.pad_clear_height:.1f}m@{derived.pad_clear_throttle:.2f} "
                f"gate={derived.h_gate:.1f}m/{derived.v_gate:.2f}m/s "
                f"a_term={derived.a_term:.2f}m/s^2 flare={derived.h_flare:.1f}m "
                f"meco={derived.meco_h_agl:.1f}m timeout={max_flight_s:.0f}s"
            )
            # Give the background ascent solver a brief head start before liftoff.
            deadline = time.monotonic() + 1.0
            while (
                mission._ascent.latest_plan() is None  # noqa: SLF001
                and time.monotonic() < deadline
            ):
                time.sleep(0.01)

            pad_z = float(mission.landing_target.position[2])
            pacer = FramePacer(hz=args.hz)
            t0_wall = time.monotonic()
            last_log_wall = -1.0
            last_plan_draw_wall = -1.0
            last_trail_wall = -1.0
            last_phase: HopPhase | None = None
            last_brakes: bool | None = False
            last_center_only = False

            stats: dict[str, Any] = {
                "initial_parts": initial_parts,
                "final_parts": initial_parts,
                "final_situation": s_armed.situation.value,
                "duration_s": 0.0,
                "peak_agl": 0.0,
                "max_divert": 0.0,
                "fuel_burned": 0.0,
                "td_miss": float("nan"),
                "td_vz": float("nan"),
                "td_vh": float("nan"),
                "td_tilt": float("nan"),
                "min_cmd_thr": 1.0,
                "max_cmd_thr": 0.0,
                "min_meas_thr": 1.0,
                "max_meas_thr": 0.0,
                "cmd_thr_violations": 0,
                "cmd_tilt_violations": 0,
                "body_tilt_violations": 0,
                "max_cmd_tilt": 0.0,
                "max_body_tilt": 0.0,
                "max_ang_rate": 0.0,
            }
            lit_since_wall: float | None = None
            td_recorded = False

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
                    t_elapsed = now_wall - t0_wall
                    if t_elapsed > max_flight_s:
                        raise RuntimeError(
                            f"safety timeout exceeded ({max_flight_s:.0f} s) "
                            f"in phase {mission.phase.value}"
                        )
                    tel_err = b.telemetry_error
                    if tel_err is not None:
                        raise RuntimeError(f"telemetry error: {tel_err}")
                    s = b.snapshot()
                    if s is None:
                        continue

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
                        b.controls.set_action_group(
                            int(args.center_engine_ag), target_ag_state
                        )
                        eng_label = (
                            f"CENTER ENGINE ONLY (AG{args.center_engine_ag})"
                            if cmd.center_engine_only
                            else "ALL ENGINES"
                        )
                        print(
                            f"[{t_elapsed:5.1f}s] Engine mode -> {eng_label}",
                            flush=True,
                        )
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
                            f"[{t_elapsed:5.1f}s] Aero brakes/grid fins -> {state_label}",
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
                        else cmd.active_plan.duration - max(s.ut - cmd.active_plan.t0_ut, 0.0)
                    )

                    stats["peak_agl"] = max(stats["peak_agl"], h_agl)
                    stats["max_divert"] = max(stats["max_divert"], divert)
                    stats["max_cmd_tilt"] = max(stats["max_cmd_tilt"], cmd.guarded.tilt_deg)
                    stats["max_body_tilt"] = max(stats["max_body_tilt"], body_tilt)
                    stats["max_ang_rate"] = max(stats["max_ang_rate"], ang_rate)

                    if cmd.guarded.tilt_deg > env.max_tilt_deg + 1e-6:
                        stats["cmd_tilt_violations"] += 1
                    if body_tilt > env.max_tilt_deg:
                        stats["body_tilt_violations"] += 1

                    if cmd.engine_lit:
                        stats["min_cmd_thr"] = min(stats["min_cmd_thr"], cmd.throttle)
                        stats["max_cmd_thr"] = max(stats["max_cmd_thr"], cmd.throttle)
                        if (
                            cmd.throttle < prop.min_throttle - 1e-6
                            or cmd.throttle > prop.max_throttle + 1e-6
                        ):
                            stats["cmd_thr_violations"] += 1
                        if lit_since_wall is None:
                            lit_since_wall = now_wall
                        elif now_wall - lit_since_wall > (0.5 / prop.max_throttle_rate):
                            stats["min_meas_thr"] = min(stats["min_meas_thr"], float(s.throttle))
                            stats["max_meas_thr"] = max(stats["max_meas_thr"], float(s.throttle))
                    else:
                        lit_since_wall = None

                    if (
                        not td_recorded
                        and cmd.phase == HopPhase.SETTLE
                    ):
                        td_recorded = True
                        stats["td_miss"] = divert
                        stats["td_vz"] = float(s.velocity.z)
                        stats["td_vh"] = vh
                        stats["td_tilt"] = body_tilt

                    if csv_writer is not None:
                        csv_writer.writerow(
                            [
                                f"{t_elapsed:.3f}",
                                f"{s.ut:.3f}",
                                cmd.phase.value,
                                f"{s.position.x:.3f}",
                                f"{s.position.y:.3f}",
                                f"{s.position.z:.3f}",
                                f"{h_agl:.3f}",
                                f"{s.velocity.x:.3f}",
                                f"{s.velocity.y:.3f}",
                                f"{s.velocity.z:.3f}",
                                f"{s.mass:.2f}",
                                f"{cmd.throttle:.4f}",
                                f"{s.throttle:.4f}",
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

                    if cmd.phase != last_phase or now_wall - last_log_wall >= 1.0:
                        tgo_s = f"{plan_tgo:4.1f}s" if math.isfinite(plan_tgo) else "   - "
                        print(
                            f"[{t_elapsed:5.1f}s] {cmd.phase.value:18s} "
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
                        stats["duration_s"] = t_elapsed
                        stats["fuel_burned"] = max(initial_mass - float(s.mass), 0.0)
                        stats["final_situation"] = s.situation.value
                        stats["final_parts"] = len(b.raw.parts.all)
                        break
            finally:
                if drawer is not None:
                    drawer.stop()
                if mission is not None:
                    mission.close()
                km.abort_all()

        _print_report(mission=mission, cfg=cfg, stats=stats)
        return 0 if mission.phase == HopPhase.COMPLETE else 1
    finally:
        if csv_file is not None:
            csv_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
