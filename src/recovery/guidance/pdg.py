"""Unified nondimensionalized 3-DOF powered-descent guidance (OpenSCvx backend).

Builds a single TWR- and velocity-invariant, fully-parameterized 3-DOF OCP
template cached by structural shape so arbitrary vehicles, planets, and flight
horizons share compiled XLA/CVXPY subproblems with zero vehicle-specific magic
numbers:

* **Nondimensionalization**:
  - ``g_ref = max(body.surface_gravity, 0.05)``
  - ``L_ref = max(||r0 - rf||, |r0_z - rf_z|, ||v0||^2 / (2 * g_ref), 10.0)``
  - ``T_ref = sqrt(L_ref / g_ref)``, ``V_ref = L_ref / T_ref``, ``M_ref = m0``
  - Control ``u_tilde = T / T_max_plan`` lies in the unit ball
    ``[-1, -1, 0] .. [1, 1, 1]`` with runtime parameters ``twr_max_nd``,
    ``u_ratio_min``, and ``alpha_u_nd``.
* **Parameterized constraints**:
  All runtime-varying constraints (thrust bounds, per-node tilt cone
  ``cos_tilt_nodes``, optional glide-slope cone, optional cross-node slew-rate
  limit) are expressed as JAX nodal/cross-node constraints with explicit
  ``lam_vb > 0`` so ``solve_jax(parameters=...)`` always propagates live
  updates (never ``.convex()`` with runtime ``ox.Parameter``s).
* **Thread safety**:
  Each compiled template owns a dedicated ``threading.Lock`` guarding
  ``solve_jax(...)`` because ``CVXPyPTRSolver`` updates internal parameter
  buffers during solves.

``jax`` and ``openscvx`` are imported lazily inside solver methods, so
importing this module never requires optional dependencies to be installed.
"""

from __future__ import annotations

import logging
import math
import queue
import threading
import time
from dataclasses import dataclass
from typing import Any, Protocol

import numpy as np
from scipy.interpolate import PchipInterpolator

from ..specs import BodySpec, DragSpec
from ..types import FlightState
from .constraints import FlightEnvelope, PropulsionConstraints
from .plan import Plan, TerminalTarget

logger = logging.getLogger(__name__)

#: Standard gravity (m/s^2) for Isp -> mass-flow conversion.
G0 = 9.80665

_XP_NORM = np.linspace(0.0, 1.0, 17)
_N_RHO_SEG = len(_XP_NORM) - 1
_EPS_NORM = 1e-12
_GRAVITY_FLOOR = 0.05
_LENGTH_FLOOR = 10.0
_TIME_ND_MIN = 0.05
_TIME_ND_MAX = 20.0
_MASS_ND_MIN = 0.01


@dataclass(frozen=True)
class PdgConfig:
    """Policy and numerical parameters for the unified OpenSCvx 3-DOF PDG solver."""

    n_nodes: int = 21
    """Number of transcription nodes over the horizon."""

    propulsion: PropulsionConstraints = PropulsionConstraints()
    """Throttle floor/ceiling and restart limits."""

    envelope: FlightEnvelope = FlightEnvelope()
    """Tilt cone, terminal upright limit, glide-slope, and slew-rate limits."""

    throttle_margin: float = 0.02
    """Margin inset from ``[min_throttle, max_throttle]`` for feedback headroom."""

    enforce_glide_slope: bool = True
    """Whether to enforce the interior glide-slope approach cone."""

    terminal_upright_nodes: int = 3
    """Minimum trailing nodes constrained to ``envelope.terminal_max_tilt_deg``."""

    terminal_hold_s: float = 0.0
    """Optional trailing duration (s) held inside ``envelope.terminal_max_tilt_deg``."""

    enforce_slew_rate: bool = True
    """Whether to enforce the affine-chord cross-node thrust-axis slew-rate constraint."""

    backend: str = "qoco"
    """OpenSCvx convex subproblem backend (``'qoco'`` or ``'clarabel'``)."""

    ode_solver: str = "Tsit5"
    """OpenSCvx continuous discretizer ODE solver."""

    save_compiled: bool = True
    """Cache compiled JAX discretizers across processes."""

    lam_cost: float = 0.2
    """Penalized-trust-region objective weight."""

    lam_vc: float = 15.0
    """Virtual-control penalty weight."""

    lam_vb: float = 50.0
    """Nodal/cross-node constraint violation penalty weight."""

    lam_prox: float = 0.05
    """Proximal (trust-region) weight."""

    ep_tr: float = 1e-4
    """Trust-region convergence tolerance."""

    ep_vc: float = 1e-5
    """Virtual-control convergence tolerance."""

    ep_vb: float = 1e-4
    """Constraint violation convergence tolerance."""

    max_iters: int = 30
    """Maximum SCP iterations per solve."""

    max_pos_error_m: float = 2.0
    """Hard terminal position tolerance (m) for accepting a solution."""

    max_vel_error_mps: float = 2.0
    """Hard terminal velocity tolerance (m/s) for accepting a solution."""

    max_throttle_violation: float = 0.05
    """Hard normalized throttle band violation tolerance for accepting a solution."""

    max_tilt_violation_deg: float = 2.0
    """Hard tilt cone violation tolerance (deg) for accepting a solution."""

    def __post_init__(self) -> None:
        if self.n_nodes < 5:
            raise ValueError(f"n_nodes must be >= 5, got {self.n_nodes}")
        if self.throttle_margin < 0.0:
            raise ValueError(f"throttle_margin must be >= 0, got {self.throttle_margin}")
        if self.terminal_upright_nodes < 0:
            raise ValueError(
                f"terminal_upright_nodes must be >= 0, got {self.terminal_upright_nodes}"
            )
        if self.terminal_hold_s < 0.0:
            raise ValueError(f"terminal_hold_s must be >= 0, got {self.terminal_hold_s}")
        if self.max_iters < 1:
            raise ValueError(f"max_iters must be >= 1, got {self.max_iters}")
        if self.backend.lower() not in {"qoco", "clarabel"}:
            raise ValueError(f"unsupported backend {self.backend!r}")


@dataclass(frozen=True)
class PdgSolution:
    """Result of one OpenSCvx 3-DOF PDG solve."""

    plan: Plan
    tf: float
    fuel_used: float
    solve_time_ms: float
    solver_name: str
    converged: bool = True
    slack_violation: float = 0.0
    slew_violation: float = 0.0


class PdgPlannerProtocol(Protocol):
    """Solver-agnostic asynchronous planner interface consumed by missions."""

    def start(self) -> None: ...

    def stop(self) -> None: ...

    def reset(self) -> None: ...

    def refresh(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        use_warm_start: bool = True,
    ) -> None: ...

    def latest_plan(self) -> Plan | None: ...

    def latest_solution(self) -> PdgSolution | None: ...

    @property
    def last_error(self) -> str | None: ...

    @property
    def is_busy(self) -> bool: ...

    @property
    def solve_count(self) -> int: ...


_TemplateKey = tuple[
    int,
    bool,
    bool,
    str,
    str,
    bool,
    float,
    float,
    float,
    float,
    float,
    float,
    float,
    int,
]


@dataclass
class _TemplateEntry:
    problem: Any
    slices: dict[str, slice]
    default_x_init: np.ndarray
    default_x_term: np.ndarray
    default_x_guess: np.ndarray
    default_u_guess: np.ndarray
    time_dilation_slice: slice | None
    lock: threading.Lock


_CACHE_LOCK = threading.Lock()
_TEMPLATE_CACHE: dict[_TemplateKey, _TemplateEntry] = {}


def _smooth_norm(ox: Any, expr: Any, eps: float = _EPS_NORM) -> Any:
    return ox.Sqrt(ox.Sum(expr * expr) + eps)


def _cross_ox(ox: Any, a: Any, b: Any) -> Any:
    return ox.Concat(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _fit_rho_coeffs(drag: DragSpec | None) -> tuple[float, np.ndarray]:
    """Fit PCHIP spline coefficients for rho(h_norm) over h_norm in [0, 1]."""
    if (
        drag is None
        or drag.cd_area is None
        or drag.cd_area <= 0.0
        or len(drag.density_alts) < 2
    ):
        return 0.0, np.zeros((4, _N_RHO_SEG), dtype=np.float64)
    h_top = float(drag.density_alts[-1])
    if h_top <= 0.0:
        return 0.0, np.zeros((4, _N_RHO_SEG), dtype=np.float64)
    alts_q = _XP_NORM * h_top
    rho_q = np.interp(alts_q, drag.density_alts, drag.density_vals, right=0.0)
    cs = PchipInterpolator(_XP_NORM, rho_q)
    return h_top, np.asarray(cs.c[::-1].copy(), dtype=np.float64)


def _build_nondim_problem(config: PdgConfig) -> Any:
    """Build a single TWR-normalized, fully-parameterized 3-DOF PDG OCP."""
    import openscvx as ox

    n_nodes = config.n_nodes
    pos = ox.State("position", shape=(3,))
    pos.min = np.array([-4.0, -4.0, -2.0])
    pos.max = np.array([4.0, 4.0, 4.0])
    pos.scaling_min = np.array([-1.5, -1.5, -1.0])
    pos.scaling_max = np.array([1.5, 1.5, 1.5])
    pos.initial = np.array([0.0, 0.0, 1.0])
    pos.final = np.array([0.0, 0.0, 0.0])

    vel = ox.State("velocity", shape=(3,))
    vel.min = np.array([-6.0, -6.0, -6.0])
    vel.max = np.array([6.0, 6.0, 6.0])
    vel.scaling_min = np.array([-2.0, -2.0, -2.0])
    vel.scaling_max = np.array([2.0, 2.0, 2.0])
    vel.initial = np.array([0.0, 0.0, 0.0])
    vel.final = np.array([0.0, 0.0, 0.0])

    mass = ox.State("mass", shape=(1,))
    mass.min = np.array([_MASS_ND_MIN])
    mass.max = np.array([1.05])
    mass.scaling_min = np.array([0.2])
    mass.scaling_max = np.array([1.0])
    mass.initial = np.array([1.0])
    mass.final = [ox.Maximize(0.8)]

    thrust = ox.Control("thrust", shape=(3,), parameterization="FOH")
    thrust.min = np.array([-1.0, -1.0, 0.0])
    thrust.max = np.array([1.0, 1.0, 1.0])
    thrust.scaling_min = np.array([-1.0, -1.0, 0.0])
    thrust.scaling_max = np.array([1.0, 1.0, 1.0])
    thrust.guess = np.tile(np.array([0.0, 0.0, 0.6]), (n_nodes, 1))

    time_var = ox.Time(
        initial=0.0,
        final=ox.Free(2.0),
        min=0.0,
        max=_TIME_ND_MAX,
        time_dilation_min=_TIME_ND_MIN,
        time_dilation_max=_TIME_ND_MAX,
        uniform_time_grid=True,
    )

    # Runtime parameters
    c_nd = ox.Parameter("c_nd", shape=(3,), value=np.array([0.0, 0.0, -1000.0]))
    mu_nd = ox.Parameter("mu_nd", value=1.0e6)
    omega_nd = ox.Parameter("omega_nd", shape=(3,), value=np.zeros(3))
    sea_r_nd = ox.Parameter("sea_r_nd", value=1000.0)
    inv_h_top_nd = ox.Parameter("inv_h_top_nd", value=0.0)
    drag_k_nd = ox.Parameter("drag_k_nd", value=0.0)
    rho_coeffs = ox.Parameter(
        "rho_coeffs", shape=(4, _N_RHO_SEG), value=np.zeros((4, _N_RHO_SEG))
    )
    twr_max_nd = ox.Parameter("twr_max_nd", value=1.5)
    u_ratio_min = ox.Parameter("u_ratio_min", value=0.45)
    alpha_u_nd = ox.Parameter("alpha_u_nd", value=0.02)
    m_dry_nd = ox.Parameter("m_dry_nd", value=0.2)
    cos_tilt_nodes = ox.Parameter(
        "cos_tilt_nodes",
        shape=(n_nodes,),
        value=np.full(n_nodes, math.cos(math.radians(12.5))),
    )
    accel_bias_nd = ox.Parameter("accel_bias_nd", shape=(3,), value=np.zeros(3))
    slew_rate_nd = ox.Parameter("slew_rate_nd", value=100.0)
    tan_gs = ox.Parameter("tan_gs", value=math.tan(math.radians(45.0)))
    floor_z_nd = ox.Parameter("floor_z_nd", value=-0.01)

    # Dynamics (u_tilde = T / T_max_plan in unit ball)
    d = pos - c_nd
    radius = ox.linalg.Norm(d)
    gravity = -mu_nd * d / (radius**3)
    rotation = -2.0 * _cross_ox(ox, omega_nd, vel) - _cross_ox(
        ox, omega_nd, _cross_ox(ox, omega_nd, d)
    )
    alt_nd = radius - sea_r_nd
    h_norm = ox.Min(ox.Max(alt_nd * inv_h_top_nd, 0.0), 1.0)
    rho = ox.Max(ox.Cinterp(h_norm, _XP_NORM, coeffs=rho_coeffs), 0.0)
    speed = _smooth_norm(ox, vel, 1e-8)
    drag_accel = -drag_k_nd * rho * speed * vel / mass[0]

    u_norm = _smooth_norm(ox, thrust, 1e-10)
    dynamics = {
        "position": vel,
        "velocity": (
            twr_max_nd * thrust / mass[0] + gravity + rotation + drag_accel + accel_bias_nd
        ),
        "mass": -alpha_u_nd * u_norm,
    }

    all_nodes = list(range(n_nodes))
    constraints: list[Any] = [
        ox.ctcs(m_dry_nd <= mass[0], idx=0),
        ox.ctcs(floor_z_nd <= pos[2], idx=0),
        (u_norm <= 1.0).at(all_nodes),
        (u_ratio_min <= u_norm).at(all_nodes),
    ]
    for k in range(n_nodes):
        constraints.append((cos_tilt_nodes[k] * u_norm <= thrust[2]).at([k]))
    if config.enforce_slew_rate:
        for k in range(1, n_nodes):
            du_xy = thrust.at(k)[:2] - thrust.at(k - 1)[:2]
            dtk = time_var.at(k) - time_var.at(k - 1)
            uz_mid = 0.5 * (thrust.at(k)[2] + thrust.at(k - 1)[2])
            constraints.append(
                _smooth_norm(ox, du_xy, 1e-6) <= uz_mid * slew_rate_nd * dtk
            )
    if config.enforce_glide_slope:
        constraints.append(
            (_smooth_norm(ox, pos[:2], 1e-10) <= tan_gs * pos[2]).at(
                list(range(1, n_nodes - 1))
            )
        )

    cvx_name = "QOCO" if config.backend.lower() == "qoco" else "CLARABEL"
    solver = ox.CVXPyPTRSolver(cvx_solver=cvx_name)
    problem = ox.Problem(
        dynamics=dynamics,
        states=[pos, vel, mass],
        controls=[thrust],
        time=time_var,
        constraints=constraints,
        N=n_nodes,
        algorithm={
            "autotuner": ox.ConstantProximalWeight(),
            "lam_cost": config.lam_cost,
            "lam_vc": config.lam_vc,
            "lam_vb": config.lam_vb,
            "lam_prox": config.lam_prox,
            "ep_tr": config.ep_tr,
            "ep_vc": config.ep_vc,
            "ep_vb": config.ep_vb,
            "k_max": config.max_iters,
        },
        discretizer={"ode_solver": config.ode_solver},
        solver=solver,
        float_dtype="float64",
    )
    problem.settings.dev.printing = False
    problem.settings.sim.save_compiled = config.save_compiled
    return problem


def _template_key(config: PdgConfig) -> _TemplateKey:
    return (
        config.n_nodes,
        config.enforce_glide_slope,
        config.enforce_slew_rate,
        config.backend.lower(),
        config.ode_solver,
        config.save_compiled,
        config.lam_cost,
        config.lam_vc,
        config.lam_vb,
        config.lam_prox,
        config.ep_tr,
        config.ep_vc,
        config.ep_vb,
        config.max_iters,
    )


def _get_template(config: PdgConfig) -> _TemplateEntry:
    key = _template_key(config)
    with _CACHE_LOCK:
        entry = _TEMPLATE_CACHE.get(key)
        if entry is not None:
            return entry
        prob = _build_nondim_problem(config)
        prob.initialize()
        default_state = prob._default_state()
        td_slice = getattr(prob.settings.sim, "time_dilation_slice", None)
        entry = _TemplateEntry(
            problem=prob,
            slices=dict(prob.slices),
            default_x_init=np.asarray(default_state.x_init_pin, dtype=np.float64).copy(),
            default_x_term=np.asarray(default_state.x_term_pin, dtype=np.float64).copy(),
            default_x_guess=np.asarray(default_state.x, dtype=np.float64).copy(),
            default_u_guess=np.asarray(default_state.u, dtype=np.float64).copy(),
            time_dilation_slice=td_slice,
            lock=threading.Lock(),
        )
        _TEMPLATE_CACHE[key] = entry
        return entry


def _estimate_tf_guess(
    body: BodySpec,
    r0: np.ndarray,
    v0: np.ndarray,
    m0: float,
    rf: np.ndarray,
    vf: np.ndarray,
    avail_thrust: float,
    u_min_plan: float,
    u_max_plan: float,
    plan_tilt_deg: float,
    enforce_glide_slope: bool,
) -> float:
    """Estimate a physically grounded time-of-flight initial guess (s)."""
    g = max(float(body.surface_gravity), _GRAVITY_FLOOR)
    cos_p = math.cos(math.radians(plan_tilt_deg))
    sin_p = math.sin(math.radians(plan_tilt_deg))
    a_up_max = max(u_max_plan * avail_thrust / max(m0, 1.0) * cos_p - g, 0.2 * g)
    a_min0 = u_min_plan * avail_thrust / max(m0, 1.0)
    a_lat_max = max(u_max_plan * avail_thrust / max(m0, 1.0) * sin_p, 0.1 * g)

    dz = float(rf[2] - r0[2])
    dvz = float(vf[2] - v0[2])
    dxy = float(np.linalg.norm(rf[:2] - r0[:2]))
    dvxy = float(np.linalg.norm(vf[:2] - v0[:2]))
    t_lat = (
        max(dvxy / a_lat_max, math.sqrt(2.0 * dxy / a_lat_max))
        if (dxy > 0.0 or dvxy > 0.0)
        else 0.0
    )

    if enforce_glide_slope and dz < 0.0:
        h_drop = -dz
        v_dn = max(-float(v0[2]), 0.0)
        if a_min0 * cos_p >= g:
            # Hoverslam: exact kinematic midpoint between full-thrust lower bound
            # and constant-deceleration drop time.
            dvz_pos = max(dvz, 0.0)
            a_net_min = max(a_min0 * cos_p - g, 0.15 * g)
            t_lo = max(dvz_pos / a_up_max, 0.5)
            t_hi = max(t_lo + 0.5, dvz_pos / a_net_min)
            t_kin = 2.0 * h_drop / max(-(float(v0[2]) + float(vf[2])), 1.0)
            return float(np.clip(0.5 * (t_lo + min(t_kin, t_hi)), t_lo, t_hi))
        t_brake = max(dvz, 0.0) / a_up_max
        t_fall = (math.sqrt(v_dn * v_dn + 2.0 * g * h_drop) - v_dn) / g
        return max(t_brake, t_fall, t_lat, 2.0) * 1.15

    h_rise = max(dz, 0.0)
    v_up = max(float(v0[2]), 0.0)
    if a_min0 * cos_p > g:
        a_min_net = a_min0 * cos_p - g
        t_lo = (
            max((-v_up + math.sqrt(v_up * v_up + 2.0 * a_up_max * h_rise)) / a_up_max, 0.5)
            if h_rise > 0.0
            else 0.5
        )
        t_hi = (
            max((-v_up + math.sqrt(v_up * v_up + 2.0 * a_min_net * h_rise)) / a_min_net, t_lo + 0.5)
            if h_rise > 0.0
            else t_lo + 2.0
        )
        if float(vf[2]) > float(v0[2]):
            t_hi = min(t_hi, max((float(vf[2]) - float(v0[2])) / a_min_net, t_lo + 0.5))
        return float(np.clip(max(0.5 * (t_lo + t_hi), t_lat), t_lo, 0.95 * t_hi))
    t_rise = (
        (-v_up + math.sqrt(v_up * v_up + 2.0 * a_up_max * h_rise)) / a_up_max
        if h_rise > 0.0
        else 2.0
    )
    return max(t_rise, t_lat, 2.0) * 1.20


def _validate_solution(
    sol: PdgSolution,
    target: TerminalTarget,
    *,
    avail_thrust: float,
    config: PdgConfig,
) -> str | None:
    """Return a rejection reason string if *sol* violates hard bounds, else ``None``."""
    plan = sol.plan
    if not (
        np.all(np.isfinite(plan.times))
        and np.all(np.isfinite(plan.positions))
        and np.all(np.isfinite(plan.velocities))
        and np.all(np.isfinite(plan.masses))
        and np.all(np.isfinite(plan.thrusts))
    ):
        return "non-finite iterate"

    u_min_p, u_max_p = config.propulsion.planning_bounds(config.throttle_margin)
    thr_mag = np.linalg.norm(plan.thrusts, axis=1)
    thr_frac = thr_mag / max(avail_thrust, 1e-6)
    thr_viol = max(
        0.0,
        float(np.max(u_min_p - thr_frac)),
        float(np.max(thr_frac - u_max_p)),
    )
    tilts = np.degrees(
        np.arccos(np.clip(plan.thrusts[:, 2] / np.maximum(thr_mag, 1e-9), -1.0, 1.0))
    )
    tilt_viol = max(0.0, float(np.max(tilts - config.envelope.plan_max_tilt_deg)))
    rf = np.asarray(target.position, dtype=float)
    vf = np.asarray(target.velocity, dtype=float)
    pos_err = float(np.linalg.norm(plan.positions[-1] - rf))
    vel_err = float(np.linalg.norm(plan.velocities[-1] - vf))

    if pos_err > config.max_pos_error_m:
        return f"pos_err={pos_err:.2f}m"
    if vel_err > config.max_vel_error_mps:
        return f"vel_err={vel_err:.2f}m/s"
    if thr_viol > config.max_throttle_violation:
        return f"thr_viol={thr_viol:.3f}"
    if tilt_viol > config.max_tilt_violation_deg:
        return f"tilt_viol={tilt_viol:.2f}deg"
    return None


class PdgSolver:
    """Thread-safe, nondimensionalized OpenSCvx 3-DOF PDG solver."""

    def __init__(
        self,
        body: BodySpec,
        drag: DragSpec | None,
        *,
        config: PdgConfig | None = None,
    ) -> None:
        self._body = body
        self._drag = drag
        self._config = config if config is not None else PdgConfig()
        self._h_top, self._rho_coeffs = _fit_rho_coeffs(drag)

    @property
    def config(self) -> PdgConfig:
        return self._config

    def _ensure_compiled(self) -> _TemplateEntry:
        return _get_template(self._config)

    def solve(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        previous: Plan | None = None,
        max_iters: int | None = None,
    ) -> PdgSolution:
        """Solve the free-final-time 3-DOF PDG problem from *state* to *target*."""
        import jax
        import jax.numpy as jnp

        cfg = self._config
        entry = self._ensure_compiled()
        prob = entry.problem
        sl = entry.slices
        n_nodes = cfg.n_nodes

        r0 = np.asarray(state.position, dtype=np.float64)
        v0 = np.asarray(state.velocity, dtype=np.float64)
        m0 = max(float(state.mass), 1.0)
        rf = np.asarray(target.position, dtype=np.float64)
        vf = np.asarray(target.velocity, dtype=np.float64)
        avail = float(
            available_thrust
            if available_thrust is not None
            else (state.available_thrust if state.available_thrust > 0.0 else state.max_thrust)
        )
        isp_val = float(isp if isp is not None else state.specific_impulse)
        dry_val = float(dry_mass if dry_mass is not None else state.dry_mass)

        u_min_plan, u_max_plan = cfg.propulsion.planning_bounds(cfg.throttle_margin)
        plan_tilt_deg = cfg.envelope.plan_max_tilt_deg
        term_tilt_deg = cfg.envelope.terminal_max_tilt_deg

        # TWR- & velocity-invariant nondimensional scales
        g_ref = max(float(self._body.surface_gravity), _GRAVITY_FLOOR)
        l_ref = max(
            float(np.linalg.norm(r0 - rf)),
            abs(float(r0[2] - rf[2])),
            float(np.dot(v0, v0)) / (2.0 * g_ref),
            _LENGTH_FLOOR,
        )
        t_ref = math.sqrt(l_ref / g_ref)
        v_ref = l_ref / t_ref
        m_ref = m0
        t_max_plan = max(u_max_plan * avail, 1e-6)

        r0_nd = (r0 - rf) / l_ref
        v0_nd = v0 / v_ref
        vf_nd = vf / v_ref
        c_nd = (np.asarray(self._body.body_center, dtype=np.float64) - rf) / l_ref
        mu_nd = float(self._body.mu) / (g_ref * l_ref * l_ref)
        omega_nd = np.asarray(self._body.omega, dtype=np.float64) * t_ref

        if (
            self._drag is not None
            and self._h_top > 0.0
            and self._drag.cd_area is not None
            and self._drag.cd_area > 0.0
        ):
            sea_r_nd = float(self._drag.sea_level_radius) / l_ref
            inv_h_top_nd = l_ref / self._h_top
            drag_k_nd = 0.5 * float(self._drag.cd_area) * l_ref / m_ref
        else:
            sea_r_nd = float(self._body.body_radius) / l_ref
            inv_h_top_nd = 0.0
            drag_k_nd = 0.0

        twr_max_nd = t_max_plan / (m_ref * g_ref)
        u_ratio_min = u_min_plan / max(u_max_plan, 1e-6)
        alpha_u_nd = t_max_plan * t_ref / (m_ref * max(isp_val * G0, 1.0))
        m_dry_nd = max(dry_val / m_ref, _MASS_ND_MIN)
        floor_z_nd = min(float(r0_nd[2]), 0.0) - (0.25 / l_ref)

        if tf_hint is not None and math.isfinite(tf_hint) and tf_hint > 0.5:
            tf_guess_s = float(tf_hint)
        elif previous is not None and previous.duration > 0.5:
            elapsed = max(0.0, float(state.ut) - float(previous.t0_ut))
            tf_guess_s = max(previous.duration - elapsed, 0.5)
        else:
            tf_guess_s = _estimate_tf_guess(
                self._body,
                r0,
                v0,
                m0,
                rf,
                vf,
                avail,
                u_min_plan,
                u_max_plan,
                plan_tilt_deg,
                cfg.enforce_glide_slope,
            )
        tf_nd = float(np.clip(tf_guess_s / t_ref, _TIME_ND_MIN + 0.01, _TIME_ND_MAX - 0.5))
        tf_guess_eff_s = tf_nd * t_ref

        k_term = int(cfg.terminal_upright_nodes)
        if cfg.terminal_hold_s > 0.0 and tf_guess_eff_s > 0.5:
            dt_nom = tf_guess_eff_s / max(n_nodes - 1, 1)
            k_term = max(k_term, int(math.ceil(cfg.terminal_hold_s / max(dt_nom, 1e-3))) + 1)
        k_term = max(0, min(k_term, n_nodes - 2))
        cos_tilt_nodes = np.full(
            n_nodes, math.cos(math.radians(plan_tilt_deg)), dtype=np.float64
        )
        if k_term > 0:
            cos_tilt_nodes[n_nodes - k_term :] = math.cos(math.radians(term_tilt_deg))

        a_bias_nd = (
            np.asarray(accel_bias, dtype=np.float64) / g_ref
            if accel_bias is not None
            else np.zeros(3, dtype=np.float64)
        )
        slew_rate_nd = math.radians(cfg.envelope.max_angular_rate_deg_s) * t_ref

        params: dict[str, Any] = {
            "c_nd": c_nd,
            "mu_nd": np.float64(mu_nd),
            "omega_nd": omega_nd,
            "sea_r_nd": np.float64(sea_r_nd),
            "inv_h_top_nd": np.float64(inv_h_top_nd),
            "drag_k_nd": np.float64(drag_k_nd),
            "rho_coeffs": self._rho_coeffs,
            "twr_max_nd": np.float64(twr_max_nd),
            "u_ratio_min": np.float64(u_ratio_min),
            "alpha_u_nd": np.float64(alpha_u_nd),
            "m_dry_nd": np.float64(m_dry_nd),
            "cos_tilt_nodes": cos_tilt_nodes,
            "accel_bias_nd": a_bias_nd,
            "slew_rate_nd": np.float64(slew_rate_nd),
            "tan_gs": np.float64(math.tan(math.radians(cfg.envelope.glide_slope_deg))),
            "floor_z_nd": np.float64(floor_z_nd),
        }

        x_init = entry.default_x_init.copy()
        x_init[sl["position"]] = r0_nd
        x_init[sl["velocity"]] = v0_nd
        x_init[sl["mass"]] = 1.0
        if "time" in sl:
            x_init[sl["time"]] = 0.0

        x_term = entry.default_x_term.copy()
        x_term[sl["position"]] = np.zeros(3, dtype=np.float64)
        x_term[sl["velocity"]] = vf_nd

        x_guess = entry.default_x_guess.copy()
        u_guess = entry.default_u_guess.copy()
        if previous is not None and previous.duration > 0.5:
            elapsed = max(0.0, float(state.ut) - float(previous.t0_ut))
            rem = max(previous.duration - elapsed, 0.5)
            tf_nd = float(np.clip(rem / t_ref, _TIME_ND_MIN + 0.01, _TIME_ND_MAX - 0.5))
            ts = np.linspace(elapsed, elapsed + rem, n_nodes)
            pos_g = np.empty((n_nodes, 3), dtype=np.float64)
            vel_g = np.empty((n_nodes, 3), dtype=np.float64)
            mass_g = np.empty((n_nodes, 1), dtype=np.float64)
            thr_g = np.empty((n_nodes, 3), dtype=np.float64)
            for k, t_val in enumerate(ts):
                pk, vk, mk = previous.state_at(float(t_val))
                pos_g[k] = (pk - rf) / l_ref
                vel_g[k] = vk / v_ref
                mass_g[k, 0] = np.clip(mk / m_ref, m_dry_nd, 1.0)
                thr_g[k] = previous.thrust_at(float(t_val)) / t_max_plan
            pos_g[0] = r0_nd
            vel_g[0] = v0_nd
            mass_g[0, 0] = 1.0
        else:
            # Dynamically consistent cubic-Hermite initial trajectory
            s = np.linspace(0.0, 1.0, n_nodes)[:, None]
            s2 = s * s
            s3 = s2 * s
            h00 = 2.0 * s3 - 3.0 * s2 + 1.0
            h10 = s3 - 2.0 * s2 + s
            h11 = s3 - s2
            pos_g = h00 * r0_nd + h10 * (v0_nd * tf_nd) + h11 * (vf_nd * tf_nd)
            dh00 = 6.0 * s2 - 6.0 * s
            dh10 = 3.0 * s2 - 4.0 * s + 1.0
            dh11 = 3.0 * s2 - 2.0 * s
            vel_g = (dh00 * r0_nd + dh10 * (v0_nd * tf_nd) + dh11 * (vf_nd * tf_nd)) / max(
                tf_nd, 1e-6
            )
            g0_nd = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            a_avg = (vf_nd - v0_nd) / max(tf_nd, 1e-6) - g0_nd
            az = max(float(a_avg[2]), 1e-3)
            h_vec = a_avg[:2]
            h_n = float(np.linalg.norm(h_vec))
            h_cap = az * math.tan(math.radians(plan_tilt_deg))
            if h_n > h_cap and h_n > 1e-9:
                h_vec = h_vec * (h_cap / h_n)
            a_cone = np.array([h_vec[0], h_vec[1], az], dtype=np.float64)
            u_raw = a_cone / max(twr_max_nd, 1e-6)
            u_mag_raw = float(np.linalg.norm(u_raw))
            u_mag_g = float(np.clip(u_mag_raw, u_ratio_min, 1.0))
            u_dir = u_raw / max(u_mag_raw, 1e-9)
            thr_avg = u_mag_g * u_dir
            t_nd_arr = np.linspace(0.0, tf_nd, n_nodes)
            mass_g = np.maximum(1.0 - alpha_u_nd * u_mag_g * t_nd_arr, m_dry_nd)[:, None]
            thr_g = np.tile(thr_avg, (n_nodes, 1))

        x_guess[:, sl["position"]] = pos_g
        x_guess[:, sl["velocity"]] = vel_g
        x_guess[:, sl["mass"]] = mass_g
        if "time" in sl:
            x_guess[:, sl["time"]] = np.linspace(0.0, tf_nd, n_nodes)[:, None]
        u_guess[:, sl["thrust"]] = thr_g
        if "time_dilation" in sl:
            u_guess[:, sl["time_dilation"]] = tf_nd
        elif entry.time_dilation_slice is not None:
            u_guess[:, entry.time_dilation_slice] = tf_nd

        k_cap = cfg.max_iters if max_iters is None else int(max_iters)
        active_params = {k: v for k, v in params.items() if k in prob.parameters}

        t0 = time.perf_counter()
        with entry.lock:
            res = prob.solve_jax(
                x_initial=jnp.asarray(x_init),
                x_final=jnp.asarray(x_term),
                parameters=active_params,
                x_guess=jnp.asarray(x_guess),
                u_guess=jnp.asarray(u_guess),
                max_iters=k_cap,
            )
            block_until_ready: Any = jax.block_until_ready
            block_until_ready(res.X[-1])
        solve_ms = (time.perf_counter() - t0) * 1000.0

        converged = bool(np.asarray(res.converged).item())
        pos_sol = np.asarray(res.nodes["position"], dtype=float) * l_ref + rf
        vel_sol = np.asarray(res.nodes["velocity"], dtype=float) * v_ref
        mass_sol = np.asarray(res.nodes["mass"], dtype=float).reshape(-1) * m_ref
        thr_sol = np.asarray(res.nodes["thrust"], dtype=float) * t_max_plan
        t_sol = np.asarray(res.nodes["time"], dtype=float).reshape(-1) * t_ref
        t_sol = np.maximum.accumulate(t_sol - t_sol[0])
        tf_s = float(t_sol[-1])

        gs_viol = 0.0
        if cfg.enforce_glide_slope and len(t_sol) >= 3:
            lat = np.linalg.norm(pos_sol[1:-1, :2] - rf[:2], axis=1)
            h_above = pos_sol[1:-1, 2] - rf[2]
            gs_viol = max(
                0.0,
                float(np.max(lat - math.tan(math.radians(cfg.envelope.glide_slope_deg)) * h_above)),
            )

        slew_viol = 0.0
        if len(t_sol) >= 2:
            norms = np.linalg.norm(thr_sol, axis=1, keepdims=True)
            hats = thr_sol / np.maximum(norms, 1e-9)
            dots = np.clip(np.sum(hats[:-1] * hats[1:], axis=1), -1.0, 1.0)
            dts = np.maximum(np.diff(t_sol), 1e-6)
            rates = np.degrees(np.arccos(dots)) / dts
            slew_viol = max(0.0, float(np.max(rates - cfg.envelope.max_angular_rate_deg_s)))

        plan = Plan(
            t0_ut=float(state.ut),
            times=t_sol,
            positions=pos_sol,
            velocities=vel_sol,
            masses=mass_sol,
            thrusts=thr_sol,
            iterations=k_cap,
            cost=float(m0 - mass_sol[-1]),
            converged=converged,
        )
        sol = PdgSolution(
            plan=plan,
            tf=tf_s,
            fuel_used=float(m0 - mass_sol[-1]),
            solve_time_ms=solve_ms,
            solver_name=f"OpenSCvx-{cfg.backend.upper()}",
            converged=converged,
            slack_violation=gs_viol,
            slew_violation=slew_viol,
        )
        reject = _validate_solution(sol, target, avail_thrust=avail, config=cfg)
        if reject is not None:
            raise RuntimeError(f"PDG infeasible ({reject})")
        return sol


@dataclass
class _RefreshRequest:
    state: FlightState
    target: TerminalTarget
    available_thrust: float | None
    isp: float | None
    dry_mass: float | None
    tf_hint: float | None
    accel_bias: np.ndarray | None
    use_warm_start: bool


class PdgPlanner:
    """Asynchronous background MPC planner wrapping :class:`PdgSolver`."""

    def __init__(self, solver: PdgSolver, *, name: str = "pdg-worker") -> None:
        self._solver = solver
        self._name = name
        self._lock = threading.Lock()
        self._queue: queue.Queue[_RefreshRequest | None] = queue.Queue()
        self._pending: _RefreshRequest | None = None
        self._solving = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: PdgSolution | None = None
        self._last_error: str | None = None
        self._solve_count = 0
        self._fail_count = 0

    def __enter__(self) -> PdgPlanner:
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()

    @property
    def solver(self) -> PdgSolver:
        return self._solver

    @property
    def last_error(self) -> str | None:
        with self._lock:
            return self._last_error

    @property
    def solve_count(self) -> int:
        with self._lock:
            return self._solve_count

    @property
    def fail_count(self) -> int:
        with self._lock:
            return self._fail_count

    @property
    def is_busy(self) -> bool:
        with self._lock:
            return self._pending is not None or self._solving

    def start(self) -> None:
        """Start the background solver thread (idempotent)."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name=self._name, daemon=True)
            self._thread.start()

    def stop(self) -> None:
        """Stop the background solver thread cleanly."""
        self._stop.set()
        self._queue.put(None)
        with self._lock:
            thread = self._thread
            self._thread = None
        if thread is not None:
            thread.join(timeout=2.0)

    def reset(self) -> None:
        """Discard any pending request, cached solution, and error status."""
        with self._lock:
            self._pending = None
            self._latest = None
            self._last_error = None

    def refresh(
        self,
        state: FlightState,
        *,
        target: TerminalTarget,
        available_thrust: float | None = None,
        isp: float | None = None,
        dry_mass: float | None = None,
        tf_hint: float | None = None,
        accel_bias: np.ndarray | None = None,
        use_warm_start: bool = True,
    ) -> None:
        """Queue a latest-wins replanning request (non-blocking)."""
        req = _RefreshRequest(
            state=state,
            target=target,
            available_thrust=available_thrust,
            isp=isp,
            dry_mass=dry_mass,
            tf_hint=tf_hint,
            accel_bias=None if accel_bias is None else np.asarray(accel_bias, dtype=float).copy(),
            use_warm_start=use_warm_start,
        )
        with self._lock:
            had_pending = self._pending is not None
            self._pending = req
        if not had_pending:
            self._queue.put(req)

    def wait_idle(self, timeout: float = 5.0) -> bool:
        """Block until the worker has no pending or active solve."""
        deadline = time.monotonic() + float(timeout)
        while self.is_busy and time.monotonic() < deadline:
            time.sleep(0.002)
        return not self.is_busy

    def latest_solution(self) -> PdgSolution | None:
        with self._lock:
            return self._latest

    def latest_plan(self) -> Plan | None:
        with self._lock:
            return None if self._latest is None else self._latest.plan

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                item = self._queue.get(timeout=0.05)
            except queue.Empty:
                continue
            if item is None or self._stop.is_set():
                continue
            with self._lock:
                req = self._pending
                self._pending = None
                prev = None if self._latest is None else self._latest.plan
                if req is not None:
                    self._solving = True
            if req is None:
                continue

            use_prev = prev if req.use_warm_start else None
            sol: PdgSolution | None = None
            err_msg: str | None = None
            for attempt in range(2):
                try:
                    sol = self._solver.solve(
                        req.state,
                        target=req.target,
                        available_thrust=req.available_thrust,
                        isp=req.isp,
                        dry_mass=req.dry_mass,
                        tf_hint=req.tf_hint,
                        accel_bias=req.accel_bias,
                        previous=use_prev if attempt == 0 else None,
                    )
                    err_msg = None
                    break
                except Exception as exc:  # noqa: BLE001
                    err_msg = f"{type(exc).__name__}: {exc}"
                    sol = None
                    if use_prev is None or attempt == 1:
                        break

            with self._lock:
                if sol is not None:
                    self._latest = sol
                    self._last_error = None if sol.converged else "SCvx not converged"
                    self._solve_count += 1
                else:
                    self._last_error = err_msg or "PDG solve failed"
                    self._fail_count += 1
                self._solving = False
