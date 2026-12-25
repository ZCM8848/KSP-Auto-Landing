"""Numba-accelerated ballistic propagation helpers for VTVL guidance.

All functions are pure (NumPy + Numba only, zero kRPC imports) and share the
same gravity, Coriolis, centrifugal, and isotropic atmospheric drag model used
by the trajectory planners.
"""

from __future__ import annotations

import numpy as np

from ..specs import BodySpec, DragSpec
from ._numba import (
    _ballistic_accel_jit,
    predict_ballistic_apogee_jit,
    predict_hoverslam_ignition_jit,
    propagate_ballistic_jit,
)

_EMPTY_F64 = np.empty(0, dtype=np.float64)


def _unpack_drag(
    body: BodySpec, drag: DragSpec | None
) -> tuple[np.ndarray, np.ndarray, float, float]:
    if (
        drag is None
        or drag.cd_area is None
        or drag.cd_area <= 0.0
        or len(drag.density_alts) == 0
    ):
        return _EMPTY_F64, _EMPTY_F64, float(body.body_radius), 0.0
    alts = np.ascontiguousarray(drag.density_alts, dtype=np.float64)
    dens = np.ascontiguousarray(drag.density_vals, dtype=np.float64)
    return alts, dens, float(drag.sea_level_radius), float(drag.cd_area)


def density_at(drag: DragSpec | None, position: np.ndarray) -> float:
    """Evaluate atmospheric density (kg/m³) at *position* in the target frame."""
    if drag is None or drag.cd_area is None or drag.cd_area <= 0.0:
        return 0.0
    center = np.asarray(drag.body_center, dtype=np.float64)
    alt = float(np.linalg.norm(np.asarray(position, dtype=np.float64) - center)) - float(
        drag.sea_level_radius
    )
    alts = drag.density_alts
    vals = drag.density_vals
    if len(alts) == 0 or alt > float(alts[-1]):
        return 0.0
    if alt <= float(alts[0]):
        return float(vals[0])
    return float(np.interp(alt, alts, vals))


def ballistic_accel(
    body: BodySpec,
    drag: DragSpec | None,
    r: np.ndarray,
    v: np.ndarray,
    mass: float,
) -> np.ndarray:
    """Instantaneous unpowered acceleration (gravity + rotation + drag)."""
    r_arr = np.asarray(r, dtype=np.float64)
    v_arr = np.asarray(v, dtype=np.float64)
    center = np.ascontiguousarray(body.body_center, dtype=np.float64)
    omega = np.ascontiguousarray(body.omega, dtype=np.float64)
    alts, dens, sea_r, cd_area = _unpack_drag(body, drag)
    ax, ay, az = _ballistic_accel_jit(
        float(r_arr[0]),
        float(r_arr[1]),
        float(r_arr[2]),
        float(v_arr[0]),
        float(v_arr[1]),
        float(v_arr[2]),
        max(float(mass), 1.0),
        float(body.mu),
        omega,
        center,
        alts,
        dens,
        sea_r,
        cd_area,
    )
    return np.array([ax, ay, az], dtype=float)


def propagate_ballistic_for(
    body: BodySpec,
    drag: DragSpec | None,
    r0: np.ndarray,
    v0: np.ndarray,
    mass: float,
    duration: float,
    *,
    dt: float = 0.05,
) -> tuple[np.ndarray, np.ndarray]:
    """Propagate an unpowered ballistic state forward by *duration* seconds (RK4)."""
    r_arr = np.ascontiguousarray(r0, dtype=np.float64)
    v_arr = np.ascontiguousarray(v0, dtype=np.float64)
    rem = float(duration)
    if rem <= 0.0:
        return r_arr.copy(), v_arr.copy()
    center = np.ascontiguousarray(body.body_center, dtype=np.float64)
    omega = np.ascontiguousarray(body.omega, dtype=np.float64)
    alts, dens, sea_r, cd_area = _unpack_drag(body, drag)
    r_out, v_out = propagate_ballistic_jit(
        r_arr,
        v_arr,
        max(float(mass), 1.0),
        rem,
        max(float(dt), 1e-3),
        float(body.mu),
        omega,
        center,
        alts,
        dens,
        sea_r,
        cd_area,
    )
    return np.asarray(r_out, dtype=float), np.asarray(v_out, dtype=float)


def predict_ballistic_apogee(
    body: BodySpec,
    drag: DragSpec | None,
    r0: np.ndarray,
    v0: np.ndarray,
    mass: float,
    pad_z: float,
    *,
    dt: float = 0.1,
    max_time: float = 180.0,
) -> tuple[float, np.ndarray, float]:
    """Predict ``(apogee_agl, apogee_xy, t_to_apogee)`` from an unpowered state."""
    r_arr = np.ascontiguousarray(r0, dtype=np.float64)
    v_arr = np.ascontiguousarray(v0, dtype=np.float64)
    center = np.ascontiguousarray(body.body_center, dtype=np.float64)
    omega = np.ascontiguousarray(body.omega, dtype=np.float64)
    alts, dens, sea_r, cd_area = _unpack_drag(body, drag)
    agl, ax, ay, t_ap = predict_ballistic_apogee_jit(
        r_arr,
        v_arr,
        max(float(mass), 1.0),
        float(pad_z),
        max(float(dt), 1e-2),
        float(max_time),
        float(body.mu),
        omega,
        center,
        alts,
        dens,
        sea_r,
        cd_area,
    )
    return float(agl), np.array([float(ax), float(ay)], dtype=float), float(t_ap)


def predict_hoverslam_ignition(
    body: BodySpec,
    drag: DragSpec | None,
    r0: np.ndarray,
    v0: np.ndarray,
    mass: float,
    *,
    pad_z: float,
    h_gate: float,
    v_gate: float,
    a_nom_brake: float,
    dt: float = 0.1,
    max_time: float = 120.0,
) -> tuple[float, np.ndarray, np.ndarray] | None:
    """Propagate ballistically to find the first hoverslam ignition crossing."""
    r_arr = np.ascontiguousarray(r0, dtype=np.float64)
    v_arr = np.ascontiguousarray(v0, dtype=np.float64)
    center = np.ascontiguousarray(body.body_center, dtype=np.float64)
    omega = np.ascontiguousarray(body.omega, dtype=np.float64)
    alts, dens, sea_r, cd_area = _unpack_drag(body, drag)
    found, t_ig, r_ig, v_ig = predict_hoverslam_ignition_jit(
        r_arr,
        v_arr,
        max(float(mass), 1.0),
        float(pad_z),
        float(h_gate),
        float(v_gate),
        float(a_nom_brake),
        max(float(dt), 1e-2),
        float(max_time),
        float(body.mu),
        omega,
        center,
        alts,
        dens,
        sea_r,
        cd_area,
    )
    if not found:
        return None
    return float(t_ig), np.asarray(r_ig, dtype=float), np.asarray(v_ig, dtype=float)
