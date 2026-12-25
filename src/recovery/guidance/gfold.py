"""Lossless-convexification G-FOLD trajectory solver (CVXPY backend).

Implements the Açıkmeşe & Ploen (2007) log-mass lossless convexification SOCP
with rotating-planet dynamics, optional aerodynamic drag linearization,
throttle annulus ``[min_throttle, max_throttle]``, thrust-pointing cone,
terminal upright alignment, glide-slope cone (with exact-penalty slack), and
throttle-rate/smoothness conditioning.

The fixed-horizon SOCP is formulated in strictly DPP-compliant parameterized
form so CVXPY compiles the canonical problem once per solver instance and
solves subsequent horizons in milliseconds.

``cvxpy`` is imported lazily so importing :mod:`recovery.guidance` never
requires it unless :class:`GfoldSolver` or :class:`GfoldPlanner` is used.
"""

from __future__ import annotations

import logging
import math
import queue
import threading
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from ..specs import BodySpec, DragSpec
from ..types import FlightState
from .constraints import FlightEnvelope, PropulsionConstraints
from .plan import Plan, TerminalTarget

logger = logging.getLogger(__name__)

#: Standard gravity (m/s²): Isp → mass-flow conversion constant.
G0 = 9.80665

_MIN_MASS = 1.0
_EPS = 1e-9


@dataclass(frozen=True)
class GfoldConfig:
    """Configuration for :class:`GfoldSolver`.

    Vehicle scales (mass, thrust, Isp, drag area) and planetary constants come
    from :class:`~recovery.specs.BodySpec` / :class:`~recovery.specs.DragSpec`
    and telemetry; these fields hold only mission-policy and solver choices.
    """

    n_steps: int = 30
    """Number of discretization intervals (``n_steps + 1`` nodes)."""

    propulsion: PropulsionConstraints = field(default_factory=PropulsionConstraints)
    """Engine throttle floor/ceiling and slew-rate limits."""

    envelope: FlightEnvelope = field(default_factory=FlightEnvelope)
    """Tilt, glide-slope, angular-rate, and speed limits."""

    throttle_margin: float = 0.02
    """Safety inset applied to ``[min_throttle, max_throttle]`` for planning."""

    enforce_glide_slope: bool = True
    """Enforce the upward approach cone above the terminal target.

    Enabled for powered descent/landing; disable for ascent-to-apex hops where
    the target lies above the initial state.
    """

    terminal_upright_nodes: int = 3
    """Number of trailing intervals constrained to ``terminal_max_tilt_deg``."""

    terminal_hold_s: float = 0.0
    """Optional upright hold duration (s) before terminal handoff."""

    glide_slope_slack_weight: float = 1.0e3
    """Exact-penalty weight on glide-slope cone slack (prevents infeasibility)."""

    smoothness_weight: float = 1.0e-5
    """Quadratic regularization on ``Δu`` to suppress chatter without loosening
    the lossless SOCP gap."""

    enforce_slew_rate: bool = True
    """Enforce a soft convex thrust-axis angular-rate limit across nodes."""

    slew_slack_weight: float = 1.0
    """Penalty weight on thrust-axis slew-rate slack (prevents infeasibility)."""

    solvers: tuple[str, ...] = ("CLARABEL", "ECOS", "QOCO")
    """Ordered CVXPY solver preference (first installed solver that succeeds)."""

    tf_grid_points: int = 11
    """Coarse grid probes for cold-start flight-time search."""

    tf_golden_iters: int = 7
    """Golden-section refinement steps for cold-start flight-time search."""

    warm_tf_iters: int = 4
    """Golden-section refinement steps around a warm-start ``tf_hint``."""

    warm_tf_span: float = 0.25
    """Relative half-width around ``tf_hint`` for warm-start search."""

    min_tf: float = 1.0
    """Absolute lower bound on flight time (s)."""

    max_tf: float = 240.0
    """Absolute upper bound on flight time (s)."""

    drag_passes: int = 2
    """Fixed-point refinement passes updating log-mass linearization and drag."""

    floor_margin: float = 0.25
    """Allowed downward excursion below ``min(r0_z, rf_z)`` (m) for numerical slack."""

    def __post_init__(self) -> None:
        if self.n_steps < 4:
            raise ValueError(f"n_steps must be >= 4, got {self.n_steps}")
        if not 0.0 <= self.throttle_margin < 0.25:
            raise ValueError(
                f"throttle_margin must be in [0, 0.25), got {self.throttle_margin}"
            )
        if self.terminal_upright_nodes < 0 or self.terminal_upright_nodes > self.n_steps:
            raise ValueError(
                f"terminal_upright_nodes must be in [0, {self.n_steps}], "
                f"got {self.terminal_upright_nodes}"
            )
        if self.min_tf <= 0.0 or self.max_tf <= self.min_tf:
            raise ValueError(
                f"require 0 < min_tf < max_tf, got {self.min_tf}..{self.max_tf}"
            )
        if self.drag_passes < 1:
            raise ValueError(f"drag_passes must be >= 1, got {self.drag_passes}")
        if self.slew_slack_weight < 0.0:
            raise ValueError(
                f"slew_slack_weight must be >= 0, got {self.slew_slack_weight}"
            )
        if self.terminal_hold_s < 0.0:
            raise ValueError(
                f"terminal_hold_s must be >= 0, got {self.terminal_hold_s}"
            )
        if not self.solvers:
            raise ValueError("solvers must not be empty")


@dataclass(frozen=True)
class GfoldSolution:
    """Result returned by :meth:`GfoldSolver.solve` / :meth:`GfoldSolver.solve_fixed_tf`."""

    plan: Plan
    """Immutable trajectory plan ready for tracking."""

    tf: float
    """Optimal flight time (s)."""

    fuel_used: float
    """Predicted propellant consumed over the horizon (kg)."""

    lossless_gap: float
    """Maximum relative relaxation gap ``max((σ - ||u||) / max(σ, eps))``."""

    solve_time_ms: float
    """Total wall-clock solve time (ms)."""

    solver_name: str
    """Name of the CVXPY conic solver that produced this solution."""

    slack_violation: float
    """Glide-slope cone slack used (m); 0.0 means strictly inside the cone."""

    slew_violation: float = 0.0
    """Sum of thrust-axis angular-rate slack used (m/s^2); 0.0 means strictly feasible."""


def _skew(omega: np.ndarray) -> np.ndarray:
    ox, oy, oz = float(omega[0]), float(omega[1]), float(omega[2])
    return np.array(
        [
            [0.0, -oz, oy],
            [oz, 0.0, -ox],
            [-oy, ox, 0.0],
        ],
        dtype=float,
    )


def _gravity_at(body: BodySpec, position: np.ndarray) -> np.ndarray:
    center = np.asarray(body.body_center, dtype=float)
    d = position - center
    r = float(np.linalg.norm(d))
    out: np.ndarray = -float(body.mu) * d / max(r * r * r, 1.0)
    return out


class _CompiledSocp:
    """DPP-compiled fixed-horizon G-FOLD SOCP problem (reused across solves)."""

    def __init__(self, *, body: BodySpec, config: GfoldConfig) -> None:
        import cvxpy as _cp

        cp: Any = _cp
        self._cp: Any = cp
        self._config = config
        n = config.n_steps
        self._n = n
        self._body = body
        self._center = np.asarray(body.body_center, dtype=float)
        self._omega = np.asarray(body.omega, dtype=float)
        self._omega_skew = _skew(self._omega)
        self._centrifugal_const = self._omega_skew @ (self._omega_skew @ self._center)

        # Decision variables
        self.r = cp.Variable((n + 1, 3), name="r")
        self.v = cp.Variable((n + 1, 3), name="v")
        self.z = cp.Variable(n + 1, name="z")
        self.dz = cp.Variable(n + 1, name="dz")
        self.u = cp.Variable((n + 1, 3), name="u")
        self.sigma = cp.Variable(n + 1, nonneg=True, name="sigma")
        self.s_gs = cp.Variable(nonneg=True, name="s_gs")
        self.s_slew = cp.Variable(n, nonneg=True, name="s_slew")

        # Parameters (every term multiplying a Variable is linear in Parameters)
        self.dt = cp.Parameter(nonneg=True, name="dt")
        self.half_dt = cp.Parameter(nonneg=True, name="half_dt")
        self.half_dt_alpha = cp.Parameter(nonneg=True, name="half_dt_alpha")
        self.r0 = cp.Parameter(3, name="r0")
        self.v0 = cp.Parameter(3, name="v0")
        self.z_init = cp.Parameter(name="z_init")
        self.z_dry = cp.Parameter(name="z_dry")
        self.rf = cp.Parameter(3, name="rf")
        self.vf = cp.Parameter(3, name="vf")
        self.z0_ref = cp.Parameter(n + 1, name="z0_ref")
        self.mu1 = cp.Parameter(n + 1, nonneg=True, name="mu1")
        self.sqrt_mu1 = cp.Parameter(n + 1, nonneg=True, name="sqrt_mu1")
        self.lower_const = cp.Parameter(n + 1, name="lower_const")
        self.mu2 = cp.Parameter(n + 1, nonneg=True, name="mu2")
        self.upper_const = cp.Parameter(n + 1, name="upper_const")
        self.dt_a_ext = cp.Parameter((n + 1, 3), name="dt_a_ext")
        self.floor_z = cp.Parameter(name="floor_z")
        self.sigma_step_max = cp.Parameter(nonneg=True, name="sigma_step_max")
        self.tan_dtheta_step = cp.Parameter(nonneg=True, name="tan_dtheta_step")
        self.cos_tilt_max = cp.Parameter(n + 1, nonneg=True, name="cos_tilt_max")

        constraints: list[Any] = [
            self.r[0] == self.r0,
            self.v[0] == self.v0,
            self.z[0] == self.z_init,
            self.r[n] == self.rf,
            self.v[n] == self.vf,
            self.dz == self.z - self.z0_ref,
            self.z >= self.z_dry,
            self.z <= self.z_init,
            self.r[:, 2] >= self.floor_z,
        ]
        if config.envelope.max_descent_speed is not None:
            constraints.append(self.v[:, 2] >= -float(config.envelope.max_descent_speed))
        if config.envelope.max_ascent_speed is not None:
            constraints.append(self.v[:, 2] <= float(config.envelope.max_ascent_speed))

        # Precompute linear Coriolis & centrifugal matrices (constants from BodySpec)
        # a_rot(r, v) = -2 ω × v - ω × (ω × (r - center))
        #             = (-2 S) v + (-S^2) r + (S^2 center)
        c_cor = -2.0 * self._omega_skew  # (3, 3)
        c_cen = -(self._omega_skew @ self._omega_skew)  # (3, 3)

        # Trapezoidal integration dynamics over tau-free dt parameter
        # r[k+1] - r[k] = 0.5*dt * (v[k] + v[k+1])
        constraints.append(
            self.r[1:] - self.r[:-1] == self.half_dt * (self.v[:-1] + self.v[1:])
        )
        # v[k+1] - v[k] = 0.5*dt*(u[k]+u[k+1]+a_rot[k]+a_rot[k+1])
        #                 + 0.5*(dt_a_ext[k]+dt_a_ext[k+1])
        a_rot_sum = (self.v[:-1] + self.v[1:]) @ c_cor.T + (
            self.r[:-1] + self.r[1:]
        ) @ c_cen.T
        constraints.append(
            self.v[1:] - self.v[:-1]
            == self.half_dt * (self.u[:-1] + self.u[1:] + a_rot_sum)
            + 0.5 * (self.dt_a_ext[:-1] + self.dt_a_ext[1:])
        )
        # Log-mass depletion
        constraints.append(
            self.z[1:] - self.z[:-1]
            == -self.half_dt_alpha * (self.sigma[:-1] + self.sigma[1:])
        )

        # Lossless convexification SOCP cone and linearized mass bounds
        # Note: mu1[k] * (1 - (z - z0) + 0.5*(z - z0)^2)
        #     = lower_const[k] - mu1[k]*z[k] + 0.5*(sqrt_mu1[k]*dz[k])^2
        constraints.append(cp.norm(self.u, axis=1) <= self.sigma)
        constraints.append(
            self.lower_const
            - cp.multiply(self.mu1, self.z)
            + 0.5 * cp.square(cp.multiply(self.sqrt_mu1, self.dz))
            <= self.sigma
        )
        constraints.append(
            self.sigma <= self.upper_const - cp.multiply(self.mu2, self.z)
        )

        # Thrust-rate smoothing constraint (conservative bound on |Δσ|)
        constraints.append(self.sigma[1:] - self.sigma[:-1] <= self.sigma_step_max)
        constraints.append(self.sigma[:-1] - self.sigma[1:] <= self.sigma_step_max)

        # Pointing cone: per-node cosine ceiling (supports slew-paced stand-up funnel)
        constraints.append(self.u[:, 2] >= cp.multiply(self.cos_tilt_max, self.sigma))

        # Approach glide-slope cone (exact-penalty slack keeps solver robust)
        if config.enforce_glide_slope and n >= 2:
            tan_gs = math.tan(math.radians(config.envelope.glide_slope_deg))
            lat_diff = self.r[1:n, :2] - cp.reshape(self.rf[:2], (1, 2), order="C")
            height = self.r[1:n, 2] - self.rf[2]
            constraints.append(
                cp.norm(lat_diff, axis=1) <= tan_gs * height + self.s_gs
            )

        # Soft convex thrust-axis slew-rate constraint coupled strictly to u
        # (never sigma) so lossless convexification stays exact.
        g_ref = max(float(body.surface_gravity), 1.0)
        obj_expr = -self.z[n] + float(config.glide_slope_slack_weight) * self.s_gs
        if config.enforce_slew_rate:
            avg_uz = 0.5 * (self.u[:-1, 2] + self.u[1:, 2])
            constraints.append(
                cp.norm(self.u[1:, :2] - self.u[:-1, :2], axis=1)
                <= avg_uz * self.tan_dtheta_step + self.s_slew
            )
            obj_expr = obj_expr + (float(config.slew_slack_weight) / g_ref) * cp.sum(
                self.s_slew
            )

        # Keep u smooth to suppress chatter, without penalizing diff(sigma)
        # (penalizing sigma prevents it from collapsing tight onto ||u||).
        smooth_scale = float(config.smoothness_weight) / (float(n) * g_ref * g_ref)
        smooth_term = smooth_scale * cp.sum_squares(cp.diff(self.u, axis=0))
        objective = cp.Minimize(obj_expr + smooth_term)
        self.problem = cp.Problem(objective, constraints)


class GfoldSolver:
    """Reusable high-speed G-FOLD solver for a single body/vehicle configuration.

    The underlying CVXPY SOCP is constructed lazily on first solve and reused
    across all subsequent calls (including warm-started MPC replans).
    """

    def __init__(
        self,
        body: BodySpec,
        drag: DragSpec | None = None,
        *,
        config: GfoldConfig | None = None,
    ) -> None:
        self._body = body
        self._drag = drag
        self._config = config if config is not None else GfoldConfig()
        self._compiled: _CompiledSocp | None = None
        self._active_solvers: list[str] | None = None

    @property
    def config(self) -> GfoldConfig:
        return self._config

    @property
    def body(self) -> BodySpec:
        return self._body

    def _ensure_compiled(self) -> _CompiledSocp:
        if self._compiled is None:
            self._compiled = _CompiledSocp(body=self._body, config=self._config)
        return self._compiled

    def _available_solvers(self) -> list[str]:
        if self._active_solvers is None:
            import cvxpy as _cp

            cp: Any = _cp
            installed = set(cp.installed_solvers())
            self._active_solvers = [s for s in self._config.solvers if s in installed]
            if not self._active_solvers:
                raise RuntimeError(
                    f"none of configured CVXPY solvers {self._config.solvers} are installed "
                    f"(available: {sorted(installed)})"
                )
        return self._active_solvers

    def _density_at(self, position: np.ndarray) -> float:
        if self._drag is None or self._drag.cd_area is None or self._drag.cd_area <= 0.0:
            return 0.0
        center = np.asarray(self._drag.body_center, dtype=float)
        alt = float(np.linalg.norm(position - center)) - float(self._drag.sea_level_radius)
        alts = self._drag.density_alts
        vals = self._drag.density_vals
        if len(alts) == 0 or alt > float(alts[-1]):
            return 0.0
        if alt <= float(alts[0]):
            return float(vals[0])
        return float(np.interp(alt, alts, vals))

    def _drag_accel_at(self, position: np.ndarray, velocity: np.ndarray, mass: float) -> np.ndarray:
        if self._drag is None or self._drag.cd_area is None or mass <= 0.0:
            return np.zeros(3, dtype=float)
        rho = self._density_at(position)
        if rho <= 0.0:
            return np.zeros(3, dtype=float)
        speed = float(np.linalg.norm(velocity))
        if speed <= 1e-6:
            return np.zeros(3, dtype=float)
        return -0.5 * rho * float(self._drag.cd_area) * speed * velocity / mass

    def _solve_once(
        self,
        *,
        tf: float,
        t0_ut: float,
        r0: np.ndarray,
        v0: np.ndarray,
        m0: float,
        rf: np.ndarray,
        vf: np.ndarray,
        dry_mass: float,
        available_thrust: float,
        isp: float,
        accel_bias: np.ndarray,
        z0_ref: np.ndarray,
        a_ext: np.ndarray,
    ) -> GfoldSolution | None:
        cp = self._ensure_compiled()._cp
        socp = self._ensure_compiled()
        n = self._config.n_steps
        dt = float(tf) / float(n)
        alpha = 1.0 / (float(isp) * G0)

        t_min_plan, t_max_plan = self._config.propulsion.planning_bounds(
            self._config.throttle_margin
        )
        t_lo = t_min_plan * float(available_thrust)
        t_hi = t_max_plan * float(available_thrust)

        inv_m_ref = np.exp(-z0_ref)
        mu1 = t_lo * inv_m_ref
        mu2 = t_hi * inv_m_ref
        sqrt_mu1 = np.sqrt(np.maximum(mu1, 0.0))

        # Floor z allows small downward excursion when starting or ending near the pad
        floor_z = min(float(r0[2]), float(rf[2])) - float(self._config.floor_margin)
        if self._config.enforce_glide_slope:
            floor_z = min(floor_z, float(rf[2]) - float(self._config.floor_margin))

        socp.dt.value = dt
        socp.half_dt.value = 0.5 * dt
        socp.half_dt_alpha.value = 0.5 * dt * alpha
        socp.r0.value = r0
        socp.v0.value = v0
        socp.z_init.value = math.log(m0)
        socp.z_dry.value = math.log(max(dry_mass, _MIN_MASS))
        socp.rf.value = rf
        socp.vf.value = vf
        socp.z0_ref.value = z0_ref
        socp.mu1.value = mu1
        socp.sqrt_mu1.value = sqrt_mu1
        socp.lower_const.value = mu1 * (1.0 + z0_ref)
        socp.mu2.value = mu2
        socp.upper_const.value = mu2 * (1.0 + z0_ref)
        socp.dt_a_ext.value = dt * (a_ext + accel_bias[None, :])
        socp.floor_z.value = floor_z
        # Allow a generous rate-step bound inside the planner; CommandGuard
        # strictly enforces the exact turbopump rate on every 50 Hz tick.
        socp.sigma_step_max.value = (
            float(self._config.propulsion.max_throttle_rate)
            * (float(available_thrust) / max(m0, _MIN_MASS))
            * dt
            * 1.1
        )
        if self._config.enforce_slew_rate:
            omega_rad = math.radians(float(self._config.envelope.max_angular_rate_deg_s))
            socp.tan_dtheta_step.value = math.tan(min(omega_rad * dt, math.radians(45.0)))

        plan_deg = float(self._config.envelope.plan_max_tilt_deg)
        term_deg = float(self._config.envelope.terminal_max_tilt_deg)
        n_up = int(self._config.terminal_upright_nodes)
        if n_up > 0:
            if self._config.enforce_slew_rate and self._config.terminal_hold_s > 0.0:
                t_rem = (n - np.arange(n + 1, dtype=float)) * dt
                t_hold = max(float(n_up - 1) * dt, float(self._config.terminal_hold_s))
                omega_deg_s = float(self._config.envelope.max_angular_rate_deg_s)
                theta_deg = np.minimum(
                    plan_deg,
                    term_deg + omega_deg_s * np.maximum(t_rem - t_hold, 0.0),
                )
            else:
                theta_deg = np.full(n + 1, plan_deg, dtype=float)
                split = n + 1 - n_up
                theta_deg[split:] = term_deg
        else:
            theta_deg = np.full(n + 1, plan_deg, dtype=float)
        socp.cos_tilt_max.value = np.cos(np.radians(theta_deg))

        acceptable = {cp.OPTIMAL, cp.OPTIMAL_INACCURATE}
        definite_infeasible = {cp.INFEASIBLE, cp.UNBOUNDED}
        t_start = time.perf_counter()
        best_sol: GfoldSolution | None = None
        z_init_val = math.log(m0)
        z_dry_val = math.log(max(dry_mass, _MIN_MASS))
        times = np.linspace(0.0, float(tf), n + 1)
        for solver_name in self._available_solvers():
            try:
                socp.problem.solve(solver=solver_name, warm_start=True)
            except Exception:
                continue
            if socp.problem.status in definite_infeasible:
                if best_sol is None:
                    break
                continue
            if socp.problem.status not in acceptable or socp.r.value is None:
                continue
            r_cand = np.asarray(socp.r.value, dtype=float)
            v_cand = np.asarray(socp.v.value, dtype=float)
            z_cand = np.asarray(socp.z.value, dtype=float).reshape(-1)
            u_cand = np.asarray(socp.u.value, dtype=float)
            sig_cand = np.asarray(socp.sigma.value, dtype=float).reshape(-1)
            if not (
                np.all(np.isfinite(r_cand))
                and np.all(np.isfinite(v_cand))
                and np.all(np.isfinite(z_cand))
                and np.all(np.isfinite(u_cand))
                and np.all(np.isfinite(sig_cand))
            ):
                continue
            # Reject numerically corrupt OPTIMAL_INACCURATE primal solutions.
            if (
                np.max(np.abs(r_cand[0] - r0)) > 0.15
                or np.max(np.abs(r_cand[-1] - rf)) > 0.15
                or np.max(np.abs(v_cand[0] - v0)) > 0.15
                or np.max(np.abs(v_cand[-1] - vf)) > 0.15
                or abs(float(z_cand[0]) - z_init_val) > 1e-3
                or np.max(
                    np.abs(
                        (r_cand[1:] - r_cand[:-1])
                        - 0.5 * dt * (v_cand[:-1] + v_cand[1:])
                    )
                )
                > 0.1
                or np.max(z_cand[1:] - z_cand[:-1]) > 1e-5
                or np.max(
                    np.abs(
                        (z_cand[1:] - z_cand[:-1])
                        + 0.5 * dt * alpha * (sig_cand[:-1] + sig_cand[1:])
                    )
                )
                > 1e-3
                or float(np.min(z_cand)) < z_dry_val - 1e-3
                or m0 - math.exp(float(z_cand[-1])) < -1e-2
                or np.max(np.linalg.norm(u_cand, axis=1) - sig_cand) > 0.05
            ):
                continue
            s_gs_val = float(socp.s_gs.value) if socp.s_gs.value is not None else 0.0
            slew_val = (
                float(np.sum(socp.s_slew.value))
                if (self._config.enforce_slew_rate and socp.s_slew.value is not None)
                else 0.0
            )
            masses = np.exp(z_cand)
            thrusts = masses[:, None] * u_cand
            u_norm = np.linalg.norm(u_cand, axis=1)
            gap = float(np.max((sig_cand - u_norm) / np.maximum(sig_cand, 1e-6)))
            plan = Plan(
                t0_ut=float(t0_ut),
                times=times,
                positions=r_cand,
                velocities=v_cand,
                masses=masses,
                thrusts=thrusts,
                iterations=1,
                cost=float(m0 - masses[-1]),
                converged=socp.problem.status == cp.OPTIMAL,
            )
            cand_sol = GfoldSolution(
                plan=plan,
                tf=float(tf),
                fuel_used=float(m0 - masses[-1]),
                lossless_gap=gap,
                solve_time_ms=(time.perf_counter() - t_start) * 1000.0,
                solver_name=solver_name,
                slack_violation=max(s_gs_val, 0.0),
                slew_violation=max(slew_val, 0.0),
            )
            if best_sol is None or (
                cand_sol.lossless_gap < best_sol.lossless_gap
                and cand_sol.slack_violation <= best_sol.slack_violation + 0.5
            ):
                best_sol = cand_sol
            if socp.problem.status == cp.OPTIMAL or gap <= 5e-4:
                break
        return best_sol

    def _nominal_ref(
        self,
        *,
        tf: float,
        r0: np.ndarray,
        v0: np.ndarray,
        m0: float,
        rf: np.ndarray,
        vf: np.ndarray,
        dry_mass: float,
        available_thrust: float,
        isp: float,
        previous: Plan | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        n = self._config.n_steps
        alpha = 1.0 / (float(isp) * G0)
        times = np.linspace(0.0, float(tf), n + 1)
        if previous is not None and previous.duration > 0.1:
            scale = previous.duration / float(tf)
            pos = np.empty((n + 1, 3), dtype=float)
            vel = np.empty((n + 1, 3), dtype=float)
            mass = np.empty(n + 1, dtype=float)
            for k, t_val in enumerate(times):
                p_k, v_k, m_k = previous.state_at(float(t_val) * scale)
                pos[k] = p_k
                vel[k] = v_k
                mass[k] = min(max(m_k, dry_mass), m0)
        else:
            pos = np.linspace(r0, rf, n + 1)
            vel = np.linspace(v0, vf, n + 1)
            hover_t = min(
                max(m0 * float(self._body.surface_gravity), 0.4 * available_thrust),
                available_thrust,
            )
            mass = np.maximum(m0 - alpha * hover_t * times, dry_mass)

        z0_ref = np.log(np.maximum(mass, _MIN_MASS))
        centrifugal_const = self._ensure_compiled()._centrifugal_const
        a_ext = np.empty((n + 1, 3), dtype=float)
        for k in range(n + 1):
            grav = _gravity_at(self._body, pos[k])
            drag = self._drag_accel_at(pos[k], vel[k], float(mass[k]))
            a_ext[k] = grav + centrifugal_const + drag
        return z0_ref, a_ext

    def _refine_ref(self, solution: GfoldSolution) -> tuple[np.ndarray, np.ndarray]:
        plan = solution.plan
        centrifugal_const = self._ensure_compiled()._centrifugal_const
        z0_ref = np.log(np.maximum(plan.masses, _MIN_MASS))
        a_ext = np.empty_like(plan.positions)
        for k in range(plan.n):
            grav = _gravity_at(self._body, plan.positions[k])
            drag = self._drag_accel_at(
                plan.positions[k], plan.velocities[k], float(plan.masses[k])
            )
            a_ext[k] = grav + centrifugal_const + drag
        return z0_ref, a_ext

    def solve_fixed_tf(
        self,
        *,
        t0_ut: float,
        r0: np.ndarray,
        v0: np.ndarray,
        m0: float,
        target: TerminalTarget,
        dry_mass: float,
        available_thrust: float,
        isp: float,
        tf: float,
        accel_bias: np.ndarray | None = None,
        previous: Plan | None = None,
        passes: int | None = None,
    ) -> GfoldSolution | None:
        """Solve the G-FOLD SOCP for a fixed flight time *tf*."""
        bias = (
            np.zeros(3, dtype=float)
            if accel_bias is None
            else np.asarray(accel_bias, dtype=float)
        )
        rf = np.asarray(target.position, dtype=float)
        vf = np.asarray(target.velocity, dtype=float)
        z0_ref, a_ext = self._nominal_ref(
            tf=tf,
            r0=r0,
            v0=v0,
            m0=m0,
            rf=rf,
            vf=vf,
            dry_mass=dry_mass,
            available_thrust=available_thrust,
            isp=isp,
            previous=previous,
        )
        n_passes = self._config.drag_passes if passes is None else max(int(passes), 1)
        sol: GfoldSolution | None = None
        total_ms = 0.0
        for _ in range(n_passes):
            sol = self._solve_once(
                tf=tf,
                t0_ut=t0_ut,
                r0=r0,
                v0=v0,
                m0=m0,
                rf=rf,
                vf=vf,
                dry_mass=dry_mass,
                available_thrust=available_thrust,
                isp=isp,
                accel_bias=bias,
                z0_ref=z0_ref,
                a_ext=a_ext,
            )
            if sol is None:
                return None
            total_ms += sol.solve_time_ms
            if n_passes > 1:
                z0_ref, a_ext = self._refine_ref(sol)
        assert sol is not None
        return GfoldSolution(
            plan=sol.plan,
            tf=sol.tf,
            fuel_used=sol.fuel_used,
            lossless_gap=sol.lossless_gap,
            solve_time_ms=total_ms,
            solver_name=sol.solver_name,
            slack_violation=sol.slack_violation,
        )

    def _tf_bracket(
        self,
        r0: np.ndarray,
        v0: np.ndarray,
        m0: float,
        rf: np.ndarray,
        vf: np.ndarray,
        dry_mass: float,
        available_thrust: float,
        isp: float,
    ) -> tuple[float, float]:
        g = max(float(self._body.surface_gravity), 0.1)
        t_min_plan, t_max_plan = self._config.propulsion.planning_bounds(
            self._config.throttle_margin
        )
        m_cur = max(m0, _MIN_MASS)
        m_end_lo = max(dry_mass, 0.65 * m_cur)
        cos_plan = math.cos(math.radians(self._config.envelope.plan_max_tilt_deg))
        sin_plan = math.sin(math.radians(self._config.envelope.plan_max_tilt_deg))
        a_up_max = max(t_max_plan * available_thrust / m_end_lo * cos_plan - g, 0.2 * g)
        a_min0 = t_min_plan * available_thrust / m_cur
        a_lat_max = max(t_max_plan * available_thrust / m_end_lo * sin_plan, 0.1 * g)

        dz = float(rf[2] - r0[2])
        v0z = float(v0[2])
        vfz = float(vf[2])
        dvz = vfz - v0z
        dxy = float(np.linalg.norm(rf[:2] - r0[:2]))
        dvxy = float(np.linalg.norm(vf[:2] - v0[:2]))

        t_lat = (
            max(dvxy / a_lat_max, math.sqrt(2.0 * dxy / a_lat_max))
            if (dxy > 0.0 or dvxy > 0.0)
            else 0.0
        )
        alpha = 1.0 / (isp * G0)
        fuel = max(m_cur - dry_mass, 0.0)
        t_fuel_max = fuel / max(alpha * t_min_plan * available_thrust, _EPS)

        if a_min0 * cos_plan >= g and dz < 0.0:
            # Hoverslam descent (T_min * cos(theta) >= m*g): bracket tightly around
            # the narrow physically feasible deceleration window.
            h_drop = max(-dz, 0.0)
            v_avg_lo = max(0.5 * (-v0z - vfz), 1.0)
            t_lo = max(
                self._config.min_tf,
                0.7 * max(dvz / a_up_max, 0.0),
                0.5 * (h_drop / max(max(-v0z, -vfz, 1.0), 1.0)),
            )
            a_net_min = max(a_min0 * cos_plan - g, 0.1 * g)
            t_stop_max = max(dvz, 0.0) / a_net_min
            t_hi = max(
                t_lo + 2.0,
                t_stop_max * 1.45,
                1.5 * (h_drop / v_avg_lo),
                t_lat * 1.6,
            )
            t_hi = min(self._config.max_tf, t_fuel_max * 0.98, t_hi)
        else:
            # Hover-capable (or ascending): 1D bang-bang vertical time bound.
            if dz < 0.0:
                h_drop = -dz
                v_dn = max(-v0z, 0.0)
                t_brake_min = max(dvz, 0.0) / a_up_max
                t_fall = (math.sqrt(v_dn * v_dn + 2.0 * g * h_drop) - v_dn) / g
                t_bb = max(t_brake_min, t_fall)
                t_lo = max(self._config.min_tf, 0.65 * max(t_bb, t_lat))
                t_hi = max(t_lo + 10.0, 2.8 * max(t_bb, t_lat, 4.0) + 10.0)
            else:
                h_rise = max(dz, 0.0)
                v_up = max(v0z, 0.0)
                t_acc_min = max(dvz, 0.0) / a_up_max
                t_rise_min = (
                    (-v_up + math.sqrt(v_up * v_up + 2.0 * a_up_max * h_rise)) / a_up_max
                    if h_rise > 0.0
                    else 0.0
                )
                if a_min0 * cos_plan >= g:
                    # Non-hover ascent: tighten bracket around narrow feasible climb window.
                    a_net_min = max(a_min0 * cos_plan - g, 0.1 * g)
                    t_rise_max = (
                        (-v_up + math.sqrt(v_up * v_up + 2.0 * a_net_min * h_rise))
                        / a_net_min
                        if h_rise > 0.0
                        else 0.0
                    )
                    t_kin = 2.0 * h_rise / max(v_up + max(vfz, 0.0), 1.0)
                    t_lo = max(self._config.min_tf, 0.65 * max(t_acc_min, t_rise_min, t_lat))
                    t_hi = max(t_lo + 2.0, 1.45 * max(t_rise_max, t_kin, t_lat))
                else:
                    # Time to climb h_rise at max upward accel (or decel under g if v0z > vfz)
                    if v_up > max(vfz, 0.0) and h_rise > 0.0:
                        disc = max(v_up * v_up - 2.0 * g * h_rise, 0.0)
                        t_coast = (v_up - math.sqrt(disc)) / g
                        t_bb = max(
                            t_acc_min,
                            t_coast,
                            2.0 * h_rise / max(v_up + max(vfz, 0.0), 1.0),
                        )
                    else:
                        t_bb = max(t_acc_min, t_rise_min)
                    t_lo = max(self._config.min_tf, 0.65 * max(t_bb, t_lat))
                    t_hi = max(t_lo + 10.0, 2.8 * max(t_bb, t_lat, 4.0) + 10.0)
            t_hi = min(self._config.max_tf, t_fuel_max * 0.98, t_hi)

        if t_hi <= t_lo:
            t_hi = min(self._config.max_tf, max(t_lo + 4.0, self._config.min_tf + 4.0))
        return t_lo, t_hi

    def _objective_cost(self, sol: GfoldSolution) -> float:
        gap_pen = 1.0e5 * max(sol.lossless_gap - 1e-3, 0.0)
        g_ref = max(float(self._body.surface_gravity), 1.0)
        m0 = float(sol.plan.masses[0]) if len(sol.plan.masses) > 0 else 1.0
        slew_pen = self._config.slew_slack_weight * (m0 / g_ref) * sol.slew_violation
        return (
            sol.fuel_used
            + self._config.glide_slope_slack_weight * sol.slack_violation
            + slew_pen
            + gap_pen
        )

    def _golden_search(
        self,
        a: float,
        b: float,
        iters: int,
        eval_fn: Any,
    ) -> GfoldSolution | None:
        phi = (math.sqrt(5.0) - 1.0) / 2.0
        best: GfoldSolution | None = None
        c = b - phi * (b - a)
        d = a + phi * (b - a)
        sol_c: GfoldSolution | None = eval_fn(c)
        sol_d: GfoldSolution | None = eval_fn(d)
        for cand in (sol_c, sol_d):
            if cand is not None and (
                best is None or self._objective_cost(cand) < self._objective_cost(best)
            ):
                best = cand
        for _ in range(max(iters, 0)):
            if sol_c is None and sol_d is None:
                break
            if sol_c is None:
                a = c
                c = d
                sol_c = sol_d
                d = a + phi * (b - a)
                sol_d = eval_fn(d)
            elif sol_d is None or self._objective_cost(sol_c) <= self._objective_cost(sol_d):
                b = d
                d = c
                sol_d = sol_c
                c = b - phi * (b - a)
                sol_c = eval_fn(c)
            else:
                a = c
                c = d
                sol_c = sol_d
                d = a + phi * (b - a)
                sol_d = eval_fn(d)
            for cand in (sol_c, sol_d):
                if cand is not None and (
                    best is None or self._objective_cost(cand) < self._objective_cost(best)
                ):
                    best = cand
        return best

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
    ) -> GfoldSolution:
        """Find the fuel-optimal feasible trajectory and flight time ``tf*``.

        Raises:
            ValueError: if engine parameters are invalid.
            RuntimeError: if no feasible flight time exists inside the bracket.
        """
        t_total_start = time.perf_counter()
        thrust_avail = float(
            available_thrust
            if available_thrust is not None
            else (state.available_thrust if state.available_thrust > 0.0 else state.max_thrust)
        )
        isp_val = float(isp if isp is not None else state.specific_impulse)
        dry_val = float(dry_mass if dry_mass is not None else state.dry_mass)
        if thrust_avail <= 0.0:
            raise ValueError(f"available_thrust must be positive, got {thrust_avail}")
        if isp_val <= 0.0:
            raise ValueError(f"isp must be positive, got {isp_val}")

        r0 = np.asarray(state.position, dtype=float)
        v0 = np.asarray(state.velocity, dtype=float)
        m0 = float(state.mass)
        rf = np.asarray(target.position, dtype=float)
        vf = np.asarray(target.velocity, dtype=float)
        bias = (
            np.zeros(3, dtype=float)
            if accel_bias is None
            else np.asarray(accel_bias, dtype=float)
        )

        def eval_single(tf_val: float) -> GfoldSolution | None:
            return self.solve_fixed_tf(
                t0_ut=state.ut,
                r0=r0,
                v0=v0,
                m0=m0,
                target=target,
                dry_mass=dry_val,
                available_thrust=thrust_avail,
                isp=isp_val,
                tf=tf_val,
                accel_bias=bias,
                previous=previous,
                passes=1,
            )

        best: GfoldSolution | None = None
        best_grid_sol: GfoldSolution | None = None
        if tf_hint is not None and math.isfinite(tf_hint) and tf_hint > self._config.min_tf:
            hint = min(max(float(tf_hint), self._config.min_tf), self._config.max_tf)
            span = max(hint * self._config.warm_tf_span, 1.0)
            a = max(self._config.min_tf, hint - span)
            b = min(self._config.max_tf, hint + span)
            best = self._golden_search(a, b, self._config.warm_tf_iters, eval_single)

        if best is None:
            t_lo, t_hi = self._tf_bracket(r0, v0, m0, rf, vf, dry_val, thrust_avail, isp_val)
            grid = np.linspace(t_lo, t_hi, max(self._config.tf_grid_points, 3))
            results: list[tuple[float, GfoldSolution | None]] = [
                (float(t_val), eval_single(float(t_val))) for t_val in grid
            ]
            feasible = [(t_val, s) for t_val, s in results if s is not None]
            if not feasible:
                # One midpoint refinement pass catches narrow hoverslam windows.
                mids = 0.5 * (grid[:-1] + grid[1:])
                mid_results: list[tuple[float, GfoldSolution | None]] = [
                    (float(t_val), eval_single(float(t_val))) for t_val in mids
                ]
                mid_feasible = [(t_val, s) for t_val, s in mid_results if s is not None]
                if not mid_feasible:
                    raise RuntimeError(
                        f"G-FOLD infeasible across tf in [{t_lo:.1f}, {t_hi:.1f}] s "
                        f"(r0={tuple(np.round(r0, 1))}, rf={tuple(np.round(rf, 1))}, m0={m0:.0f})"
                    )
                combined = sorted([*results, *mid_results], key=lambda item: item[0])
                grid = np.array([item[0] for item in combined], dtype=float)
                results = combined
            best_idx, (best_t, best_sol) = min(
                enumerate(results),
                key=lambda item: (
                    float("inf") if item[1][1] is None else self._objective_cost(item[1][1])
                ),
            )
            best = best_sol
            best_grid_sol = best_sol
            a = float(grid[max(best_idx - 1, 0)])
            b = float(grid[min(best_idx + 1, len(grid) - 1)])
            if b > a + 0.1:
                refined = self._golden_search(a, b, self._config.tf_golden_iters, eval_single)
                if refined is not None and (
                    best is None or self._objective_cost(refined) < self._objective_cost(best)
                ):
                    best = refined
            del best_t

        assert best is not None
        # Final fixed-point refinement pass(es) at tf* with regression guard.
        if self._config.drag_passes > 1:
            def _refine_at(tf_val: float, seed_sol: GfoldSolution) -> GfoldSolution | None:
                z0_ref, a_ext = self._refine_ref(seed_sol)
                cur: GfoldSolution | None = None
                for _ in range(self._config.drag_passes - 1):
                    refined_sol = self._solve_once(
                        tf=tf_val,
                        t0_ut=state.ut,
                        r0=r0,
                        v0=v0,
                        m0=m0,
                        rf=rf,
                        vf=vf,
                        dry_mass=dry_val,
                        available_thrust=thrust_avail,
                        isp=isp_val,
                        accel_bias=bias,
                        z0_ref=z0_ref,
                        a_ext=a_ext,
                    )
                    if refined_sol is None:
                        break
                    cur = refined_sol
                    z0_ref, a_ext = self._refine_ref(cur)
                return cur

            cand = _refine_at(best.tf, best)
            is_clean = (
                cand is not None
                and cand.slack_violation <= max(best.slack_violation + 0.5, 0.5)
                and cand.lossless_gap <= max(best.lossless_gap * 5.0, 1e-3)
            )
            if is_clean and cand is not None:
                best = cand
            else:
                backup_tfs = [best.tf * 1.06, best.tf * 1.12]
                if best_grid_sol is not None and abs(best_grid_sol.tf - best.tf) > 0.05:
                    backup_tfs.append(best_grid_sol.tf)
                best_backup: GfoldSolution | None = cand
                for btf in backup_tfs:
                    if not (self._config.min_tf <= btf <= self._config.max_tf):
                        continue
                    bsol = self.solve_fixed_tf(
                        t0_ut=state.ut,
                        r0=r0,
                        v0=v0,
                        m0=m0,
                        target=target,
                        dry_mass=dry_val,
                        available_thrust=thrust_avail,
                        isp=isp_val,
                        tf=btf,
                        accel_bias=bias,
                        previous=previous,
                        passes=self._config.drag_passes,
                    )
                    if bsol is not None and (
                        best_backup is None
                        or self._objective_cost(bsol) < self._objective_cost(best_backup)
                    ):
                        best_backup = bsol
                if best_backup is not None and (
                    self._objective_cost(best_backup) < self._objective_cost(best)
                    or (best_backup.slack_violation <= 0.5 and best_backup.lossless_gap <= 1e-3)
                ):
                    best = best_backup

        total_ms = (time.perf_counter() - t_total_start) * 1000.0
        return GfoldSolution(
            plan=best.plan,
            tf=best.tf,
            fuel_used=best.fuel_used,
            lossless_gap=best.lossless_gap,
            solve_time_ms=total_ms,
            solver_name=best.solver_name,
            slack_violation=best.slack_violation,
        )


@dataclass(frozen=True)
class _GfoldRequest:
    state: FlightState
    target: TerminalTarget
    available_thrust: float | None
    isp: float | None
    dry_mass: float | None
    tf_hint: float | None
    accel_bias: np.ndarray | None
    use_warm_start: bool = True


class GfoldPlanner:
    """Asynchronous latest-wins MPC wrapper around :class:`GfoldSolver`.

    Runs solves on a background daemon thread so a 50 Hz control loop never
    blocks on conic optimization.
    """

    def __init__(self, solver: GfoldSolver, *, name: str = "gfold-worker") -> None:
        self._solver = solver
        self._name = name
        self._lock = threading.Lock()
        self._queue: queue.Queue[_GfoldRequest | None] = queue.Queue()
        self._pending: _GfoldRequest | None = None
        self._solving = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: GfoldSolution | None = None
        self._last_error: str | None = None
        self._solve_count = 0
        self._attempt_count = 0

    @property
    def solver(self) -> GfoldSolver:
        return self._solver

    def start(self) -> None:
        """Launch the background solver thread (idempotent)."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._run, name=self._name, daemon=True
            )
            self._thread.start()

    def stop(self) -> None:
        """Stop the background solver thread and wait for exit."""
        self._stop.set()
        self._queue.put(None)
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
            self._thread = None

    def reset(self) -> None:
        """Clear the cached plan and error state."""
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
        """Queue a fresh solve request (latest-wins; stale states are dropped)."""
        req = _GfoldRequest(
            state=state,
            target=target,
            available_thrust=available_thrust,
            isp=isp,
            dry_mass=dry_mass,
            tf_hint=tf_hint,
            accel_bias=accel_bias,
            use_warm_start=use_warm_start,
        )
        with self._lock:
            had_pending = self._pending is not None
            self._pending = req
        if not had_pending:
            self._queue.put(req)

    def latest_solution(self) -> GfoldSolution | None:
        with self._lock:
            return self._latest

    def latest_plan(self) -> Plan | None:
        with self._lock:
            return None if self._latest is None else self._latest.plan

    @property
    def last_error(self) -> str | None:
        with self._lock:
            return self._last_error

    @property
    def solve_count(self) -> int:
        with self._lock:
            return self._solve_count

    @property
    def attempt_count(self) -> int:
        with self._lock:
            return self._attempt_count

    @property
    def is_busy(self) -> bool:
        """True while a solve request is queued or executing on the worker thread."""
        with self._lock:
            return self._pending is not None or self._solving

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                item = self._queue.get(timeout=0.1)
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
            hint = req.tf_hint
            prev_for_solve: Plan | None = prev if req.use_warm_start else None
            if hint is None and prev_for_solve is not None:
                rem = prev_for_solve.duration - max(float(req.state.ut) - prev_for_solve.t0_ut, 0.0)
                if rem > self._solver.config.min_tf:
                    hint = rem
            try:
                sol = self._solver.solve(
                    req.state,
                    target=req.target,
                    available_thrust=req.available_thrust,
                    isp=req.isp,
                    dry_mass=req.dry_mass,
                    tf_hint=hint,
                    accel_bias=req.accel_bias,
                    previous=prev_for_solve,
                )
            except Exception as exc:  # noqa: BLE001 - keep previous plan alive
                logger.warning("G-FOLD solve failed: %s", exc)
                with self._lock:
                    self._last_error = f"{type(exc).__name__}: {exc}"
                    self._attempt_count += 1
                    self._solving = False
                continue
            with self._lock:
                self._latest = sol
                self._last_error = None
                self._solve_count += 1
                self._attempt_count += 1
                self._solving = False
