"""Mission-agnostic multi-engine cluster switchdown policy (e.g. 3->1, 9->1)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from ...types import FlightState, TorquePair, Vector3
from ..constraints import FlightEnvelope, PropulsionConstraints, VehicleCapabilities
from .tracking import available_thrust_of


@dataclass(frozen=True, slots=True)
class ClusterPolicyConfig:
    """Configuration for :class:`EngineClusterPolicy`."""

    propulsion: PropulsionConstraints = field(default_factory=PropulsionConstraints)
    envelope: FlightEnvelope = field(default_factory=FlightEnvelope)
    throttle_margin: float = 0.05
    center_thrust_fraction: float | None = None
    powered_pitch_torque_nm: float | None = None


class EngineClusterPolicy:
    """Manages full-cluster vs center-engine-only thrust/torque authority."""

    def __init__(self, config: ClusterPolicyConfig) -> None:
        self._config = config
        self._center_only = False
        self._full_available_thrust = 0.0

    @property
    def center_engine_only(self) -> bool:
        return self._center_only

    @property
    def full_available_thrust(self) -> float:
        return self._full_available_thrust

    def reset(self, initial_state: FlightState) -> None:
        self._center_only = False
        self._full_available_thrust = available_thrust_of(initial_state)

    def activate_center_engine(self) -> None:
        self._center_only = True

    def effective_available_thrust(self, state: FlightState) -> float:
        raw = available_thrust_of(state)
        f_c = self._config.center_thrust_fraction
        if not self._center_only or f_c is None:
            if raw > 0.0:
                self._full_available_thrust = raw
            return raw
        base = self._full_available_thrust if self._full_available_thrust > 0.0 else raw
        target_max = base * float(f_c) * 1.05
        return min(raw, target_max) if raw > 0.0 else base * float(f_c)

    def effective_powered_torque(self) -> float | None:
        tq = self._config.powered_pitch_torque_nm
        if tq is None:
            return None
        f_c = self._config.center_thrust_fraction
        if self._center_only and f_c is not None:
            return float(tq) * float(f_c)
        return float(tq)

    def state_for_derivation(self, state: FlightState) -> FlightState:
        """Return *state* with thrust/torque scaled for center-engine mode once."""
        eff_thr = self.effective_available_thrust(state)
        eng_tq = state.available_engine_torque
        f_c = self._config.center_thrust_fraction
        if self._center_only and f_c is not None:
            raw_thr = available_thrust_of(state)
            if self._full_available_thrust > 0.0 and raw_thr > eff_thr * 1.1:
                scale = float(f_c)
                eng_tq = TorquePair(
                    Vector3(
                        eng_tq.negative.x * scale,
                        eng_tq.negative.y * scale,
                        eng_tq.negative.z * scale,
                    ),
                    Vector3(
                        eng_tq.positive.x * scale,
                        eng_tq.positive.y * scale,
                        eng_tq.positive.z * scale,
                    ),
                )
        return replace(
            state,
            available_thrust=eff_thr,
            max_thrust=eff_thr,
            available_engine_torque=eng_tq,
        )

    def _center_authority(
        self,
        mass: float,
        gravity: float,
        tilt_deg: float,
        *,
        use_planning_bounds: bool,
    ) -> tuple[float, float, float] | None:
        f_c = self._config.center_thrust_fraction
        if f_c is None or self._center_only:
            return None
        t_c = self._full_available_thrust * float(f_c)
        m_cur = max(float(mass), 1.0)
        if use_planning_bounds:
            u_lo, u_hi = self._config.propulsion.planning_bounds(self._config.throttle_margin)
        else:
            u_lo = self._config.propulsion.min_throttle
            u_hi = self._config.propulsion.max_throttle
        a_min_c = u_lo * t_c / m_cur
        a_brake_c = u_hi * t_c * math.cos(math.radians(tilt_deg)) / m_cur - gravity
        return t_c, a_min_c, a_brake_c

    def can_hover_terminal(
        self, state: FlightState, *, capabilities: VehicleCapabilities
    ) -> bool:
        """Whether the active engine configuration can hover during touchdown."""
        if capabilities.can_hover:
            return True
        f_c = self._config.center_thrust_fraction
        if not self._center_only or f_c is None:
            return False
        g = capabilities.gravity
        m = max(float(state.mass), 1.0)
        t_c = self.effective_available_thrust(state)
        a_min_c = self._config.propulsion.min_throttle * t_c / m
        a_brake_c_term = (
            self._config.propulsion.max_throttle
            * t_c
            * math.cos(math.radians(self._config.envelope.terminal_max_tilt_deg))
            / m
            - g
        )
        return a_min_c < 0.95 * g and a_brake_c_term >= 0.04 * g

    def should_switch_in_coast(
        self,
        state: FlightState,
        *,
        capabilities: VehicleCapabilities,
        plan_max_tilt_deg: float,
        vz: float,
        t_to_apex: float,
    ) -> bool:
        """Tier 1: switch to center engine in coast once light enough to hover."""
        if capabilities.can_hover or not (vz <= 0.5 or t_to_apex <= 2.0):
            return False
        auth = self._center_authority(
            float(state.mass),
            capabilities.gravity,
            plan_max_tilt_deg,
            use_planning_bounds=True,
        )
        if auth is None:
            return False
        _, a_min_c, a_brake_c_plan = auth
        return a_min_c < capabilities.gravity and a_brake_c_plan >= 0.25 * capabilities.gravity

    def should_switch_in_powered_descent(
        self,
        state: FlightState,
        *,
        capabilities: VehicleCapabilities,
        plan_max_tilt_deg: float,
        h_gate: float,
        v_gate: float,
        vessel_length: float,
        h_agl: float,
        vz: float,
    ) -> bool:
        """Tier 2: mid-burn switchdown once center engine can safely brake to gate."""
        if capabilities.can_hover or h_agl <= h_gate + vessel_length or vz >= 0.0:
            return False
        auth = self._center_authority(
            float(state.mass),
            capabilities.gravity,
            plan_max_tilt_deg,
            use_planning_bounds=True,
        )
        if auth is None:
            return False
        _, a_min_c, a_brake_c_plan = auth
        if not (a_min_c < capabilities.gravity and a_brake_c_plan >= 0.15 * capabilities.gravity):
            return False
        v_dn = -float(vz)
        a_req = max(v_dn * v_dn - v_gate * v_gate, 0.0) / (2.0 * max(h_agl - h_gate, 1.0))
        return a_req <= 0.60 * a_brake_c_plan

    def should_switch_in_terminal(
        self,
        state: FlightState,
        *,
        capabilities: VehicleCapabilities,
        h_td: float,
        vz: float,
        prev_throttle: float,
    ) -> bool:
        """Tier 3: terminal switchdown accounting for throttle-ramp transient."""
        if capabilities.can_hover:
            return False
        g_t = capabilities.gravity
        m_t = max(float(state.mass), 1.0)
        auth = self._center_authority(
            m_t,
            g_t,
            self._config.envelope.terminal_max_tilt_deg,
            use_planning_bounds=False,
        )
        if auth is None:
            return False
        t_c, a_min_c_phys, a_brake_c_term = auth
        if not (a_min_c_phys < 0.90 * g_t and a_brake_c_term >= 0.05 * g_t):
            return False
        u_cur = max(prev_throttle, self._config.propulsion.min_throttle)
        u_hover_c = min(g_t * m_t / max(t_c, 1e-6), self._config.propulsion.max_throttle)
        tau_ramp = max(u_hover_c - u_cur, 0.0) / self._config.propulsion.max_throttle_rate
        dv_ramp = 0.5 * max(g_t - u_cur * t_c / m_t, 0.0) * tau_ramp
        v_dn_t = max(-float(vz), 0.0)
        dh_ramp = (v_dn_t + 0.5 * dv_ramp) * tau_ramp
        v_after = v_dn_t + dv_ramp
        h_after = h_td - dh_ramp
        v_td = self._config.envelope.touchdown_speed
        return (
            h_after > 1.5
            and max(v_after * v_after - v_td * v_td, 0.0)
            / (2.0 * max(h_after - 0.5, 0.5))
            <= 0.60 * a_brake_c_term
        )
