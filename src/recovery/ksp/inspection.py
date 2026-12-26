"""One-shot KSP vessel hardware inspection and engine-arming routines.

Keeps all direct ``vessel.parts`` / ``vessel.orbit.body`` / ``vessel.flight``
probing inside the KSP isolation layer so entrypoint scripts never need to
reach through ``VesselHandle.raw``.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from ..types import FlightState
from .control import VesselControls


@dataclass(frozen=True, slots=True)
class BodyInfo:
    """Lightweight planetary metadata sampled once from kRPC."""

    name: str
    equatorial_radius: float
    atmosphere_depth: float


def sample_body_info(vessel: Any) -> BodyInfo:
    """Return basic name/radius/atmosphere metadata for the vessel's body."""
    body = vessel.orbit.body
    return BodyInfo(
        name=str(body.name),
        equatorial_radius=float(body.equatorial_radius),
        atmosphere_depth=float(body.atmosphere_depth),
    )


def sample_surface_coordinates(vessel: Any) -> tuple[float, float]:
    """Return ``(latitude_deg, longitude_deg)`` in the vessel surface frame."""
    flight = vessel.flight(vessel.surface_reference_frame)
    return float(flight.latitude), float(flight.longitude)


def sample_part_count(vessel: Any) -> int:
    """Return the current total part count on the vessel."""
    return len(vessel.parts.all)


def arm_engines(
    vessel: Any,
    controls: VesselControls,
    snapshot_fn: Callable[[], FlightState | None],
    *,
    timeout: float = 5.0,
) -> FlightState:
    """Activate all fuelled engines at zero throttle and wait for thrust to settle."""
    controls.apply(throttle=0.0)
    engines = list(vessel.parts.engines)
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
        snap = snapshot_fn()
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
                    return snap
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


def probe_center_engine_action_group(
    vessel: Any,
    controls: VesselControls,
    snapshot_fn: Callable[[], FlightState | None],
    ag: int,
    full_thrust: float,
) -> tuple[float | None, bool | None]:
    """Probe an action group on the pad (throttle=0) to detect center-engine ratio."""
    engines = list(vessel.parts.engines)
    fuelled = [e for e in engines if bool(getattr(e, "has_fuel", True))] or engines
    n_total = len(fuelled)
    if n_total < 2 or full_thrust <= 0.0:
        return None, None

    ag_init = bool(controls.get_action_group(ag))
    ag_center_state = not ag_init
    frac: float | None = None
    try:
        controls.set_action_group(ag, ag_center_state)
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
                    snap = snapshot_fn()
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
        controls.set_action_group(ag, ag_init)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            if all(bool(e.active) for e in fuelled):
                break
            time.sleep(0.02)
        if not all(bool(e.active) for e in fuelled):
            for eng in fuelled:
                if not eng.active:
                    eng.active = True
        arm_engines(vessel, controls, snapshot_fn)

    if frac is None:
        return None, None
    return frac, ag_center_state


def sample_vessel_length(vessel: Any, surface_altitude: float) -> float | None:
    """Compute physical standing height immune to engine plume/FX bounding boxes."""
    try:
        frame = vessel.reference_frame
        max_y = max(float(p.bounding_box(frame)[1][1]) for p in vessel.parts.all)
        length = max_y + float(surface_altitude)
        return length if (math.isfinite(length) and length > 0.5) else None
    except Exception:
        return None


def sample_powered_pitch_torque(vessel: Any) -> float | None:
    """Estimate pitch/yaw control torque (N·m) from engine gimbal + reaction wheels."""
    try:
        frame = vessel.reference_frame
        total = 0.0
        for eng in vessel.parts.engines:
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
        rw = vessel.available_reaction_wheel_torque
        rw_pitch = max(abs(float(rw[0][0])), abs(float(rw[1][0])))
        rw_yaw = max(abs(float(rw[0][2])), abs(float(rw[1][2])))
        total += min(rw_pitch, rw_yaw)
        return total if (math.isfinite(total) and total > 0.0) else None
    except Exception:
        return None
