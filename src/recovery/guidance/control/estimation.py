"""Disturbance acceleration observer and predictor-in-the-loop model correction."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from ...specs import BodySpec, DragSpec
from ...types import FlightState
from ..constraints import VehicleCapabilities
from ..dynamics.ballistics import BallisticModel
from ..dynamics.predictor import Trajectory
from ..dynamics.schedule import NoseRule, VirtualControl
from ..plan import Plan, TerminalTarget, plan_to_virtual_control

_UP = np.array([0.0, 0.0, 1.0], dtype=float)

#: Numerical floor on the simulated flight time (s) to avoid dividing by zero
#: for a degenerate plan.  Never reached by a real descent.
MIN_FLIGHT_TIME = 1e-6


class PlantModel(Protocol):
    """Structural type for the high-fidelity predictor used by the corrector."""

    def predict_from(
        self,
        state: FlightState,
        control: VirtualControl,
        *,
        dt: float | None = None,
        t_max: float | None = None,
        stop_on_endpoint: bool = False,
    ) -> Trajectory: ...


@dataclass(frozen=True, slots=True)
class Correction:
    """Result of re-flying a plan through the high-fidelity model."""

    accel_bias: np.ndarray
    """Estimated constant acceleration bias in the target frame (m/s²)."""

    position_error: np.ndarray
    """Predicted terminal position minus target position (m)."""

    velocity_error: np.ndarray
    """Predicted terminal velocity minus target velocity (m/s)."""

    flight_time: float
    """Time from the plan start to the predicted touchdown (s)."""

    predicted_position: np.ndarray
    """Predicted touchdown position in the target frame (m)."""

    predicted_velocity: np.ndarray
    """Predicted touchdown velocity in the target frame (m/s)."""


class TerminalCorrector:
    """Estimate the model-mismatch acceleration for a plan."""

    def __init__(self, plant: PlantModel, *, coast_nose: NoseRule | None = None) -> None:
        self._plant = plant
        self._coast_nose = coast_nose

    def estimate(
        self,
        plan: Plan,
        state: FlightState,
        *,
        target: TerminalTarget,
        max_thrust: float,
        isp: float,
        dry_mass: float,
    ) -> Correction:
        """Re-fly *plan* from *state* and return the estimated correction."""
        peak = float(np.max(np.linalg.norm(np.asarray(plan.thrusts, dtype=float), axis=1)))
        effective_max = max(float(max_thrust), peak)
        control = plan_to_virtual_control(
            plan,
            max_thrust=effective_max,
            isp=isp,
            dry_mass=dry_mass,
            coast_nose=self._coast_nose,
        )
        trajectory = self._plant.predict_from(state, control)

        if trajectory.impact is not None:
            predicted_position = np.asarray(trajectory.impact.position, dtype=float)
            flight_time = float(trajectory.impact.time)
        else:
            predicted_position = np.asarray(trajectory.final_position, dtype=float)
            flight_time = float(np.asarray(trajectory.times)[-1])
        predicted_velocity = np.asarray(trajectory.final_velocity, dtype=float)

        position_error = predicted_position - np.asarray(target.position, dtype=float)
        velocity_error = predicted_velocity - np.asarray(target.velocity, dtype=float)
        flight_time = max(flight_time, MIN_FLIGHT_TIME)
        accel_bias = 0.5 * (
            velocity_error / flight_time + 2.0 * position_error / (flight_time * flight_time)
        )
        return Correction(
            accel_bias=accel_bias,
            position_error=position_error,
            velocity_error=velocity_error,
            flight_time=flight_time,
            predicted_position=predicted_position,
            predicted_velocity=predicted_velocity,
        )


class DisturbanceObserver:
    """First-order low-pass acceleration-residual observer for powered descent."""

    def __init__(self, body: BodySpec, drag: DragSpec | None) -> None:
        self._ballistics = BallisticModel.from_specs(body, drag)
        self._prev_ut: float | None = None
        self._prev_vel: np.ndarray | None = None
        self._a_dist_hat: np.ndarray = np.zeros(3, dtype=float)

    @property
    def estimate(self) -> np.ndarray:
        """Current filtered disturbance acceleration estimate (m/s^2)."""
        return self._a_dist_hat.copy()

    def reset(self) -> None:
        self._prev_ut = None
        self._prev_vel = None
        self._a_dist_hat = np.zeros(3, dtype=float)

    def update(
        self,
        state: FlightState,
        pos: np.ndarray,
        vel: np.ndarray,
        now_ut: float,
        caps: VehicleCapabilities,
    ) -> None:
        if self._prev_ut is None or self._prev_vel is None:
            self._prev_ut = now_ut
            self._prev_vel = vel.copy()
            return
        ut_dt = now_ut - self._prev_ut
        if ut_dt < 0.015:
            return
        a_meas = (vel - self._prev_vel) / ut_dt
        self._prev_ut = now_ut
        self._prev_vel = vel.copy()

        mass = float(state.mass)
        if float(state.thrust) <= 0.0 or mass <= 1.0:
            return
        b = self._ballistics
        d = pos - b.center
        dist = float(np.linalg.norm(d))
        if dist <= 1.0:
            return
        a_ballistic = b.accel(pos, vel, mass)
        dir_arr = np.asarray(state.direction, dtype=float)
        dir_n = float(np.linalg.norm(dir_arr))
        nose_meas = dir_arr / dir_n if dir_n > 1e-6 else _UP
        a_thr = (float(state.thrust) / mass) * nose_meas
        a_res = a_meas - (a_ballistic + a_thr)
        if float(np.linalg.norm(a_res)) > 2.0 * caps.gravity:
            return
        tau_dob = max(2.0 * caps.tau_att, 0.5)
        alpha_dob = ut_dt / (tau_dob + ut_dt)
        self._a_dist_hat = (1.0 - alpha_dob) * self._a_dist_hat + alpha_dob * a_res
