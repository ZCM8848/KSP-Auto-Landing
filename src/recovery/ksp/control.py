"""Control gateway for a single vessel.

Attitude is commanded server-side through the kRPC AutoPilot when a
``target_direction`` is provided; raw stick inputs remain available for local
high-frequency control loops.
"""

from __future__ import annotations

import logging
from math import cos, radians, sqrt
from typing import Any

from ..perf import PROFILER
from ._compiled_controls import CompiledControlBundle, supports_compile
from .exceptions import InvalidState
from .reference_frames import DirectionTransform

logger = logging.getLogger(__name__)

Vec3 = tuple[float, float, float]

_MISSING = object()


def _is_destroyed_object_error(exc: BaseException) -> bool:
    """Return True when *exc* is kRPC's ``ObjectDestroyedException``."""
    return type(exc).__name__ == "ObjectDestroyedException"


class VesselControls:
    """High-level control gateway for a single vessel.

    Attitude is commanded server-side through the kRPC ``AutoPilot`` when
    ``target_direction`` is provided via :meth:`apply`; raw stick inputs
    (pitch / yaw / roll) remain available for local high-frequency control
    loops that wish to drive the vessel with their own PID.

    System toggles (SAS, RCS, landing legs, gear, lights, brakes, abort
    action group) are exposed as read/write properties.

    Redundant writes are suppressed: a value already written through this
    gateway is not re-sent until it changes.  This removes the per-tick cost
    of re-issuing constants such as ``throttle`` / ``up_reference`` in a hot
    control loop.  Staging and action-group changes clear the cache, since they
    may alter control state externally.

    The underlying kRPC ``Control`` and ``AutoPilot`` objects are accessible
    via the ``raw`` and ``auto_pilot`` escape-hatch properties.
    """

    def __init__(
        self,
        vessel: Any,
        *,
        client: Any = None,
        throttle_deadband: float = 1e-3,
        direction_deadband_deg: float = 0.02,
    ) -> None:
        """*vessel* is a kRPC ``Vessel`` remote object from which the
        gateway obtains ``.control`` and ``.auto_pilot``.

        Normally constructed by ``KspConnection.resolve_vessel`` — users
        obtain it via ``VesselHandle.controls``.
        """
        self._vessel = vessel
        self._control = vessel.control
        self._auto_pilot = vessel.auto_pilot
        self._last_ref_frame: Any = None
        self._ap_engaged: bool | None = None
        self._frame_aliases: list[tuple[Any, Any, DirectionTransform]] = []
        self._throttle_deadband = max(float(throttle_deadband), 0.0)
        self._cos_dir_deadband = cos(radians(max(float(direction_deadband_deg), 0.0)))
        self._compiled: CompiledControlBundle | None = (
            CompiledControlBundle(client, self._control, self._auto_pilot)
            if supports_compile(client)
            else None
        )
        # Last raw values written through this gateway.  Re-issuing an
        # unchanged kRPC control write costs a full server round-trip (the
        # throttle alone measured ~20 ms per frame in live flight), so
        # redundant writes are suppressed.  The cache is cleared after staging
        # / action-group changes, which can alter control state externally.
        self._written: dict[str, Any] = {}

    def _throttle_unchanged(self, value: float) -> bool:
        prev = self._written.get("throttle", _MISSING)
        if prev is _MISSING:
            return False
        if prev == value:
            return True
        if value in (0.0, 1.0):
            return False
        return abs(value - float(prev)) < self._throttle_deadband

    def _direction_unchanged(self, key: str, vec: Vec3) -> bool:
        prev = self._written.get(key, _MISSING)
        if prev is _MISSING:
            return False
        if prev == vec:
            return True
        if self._cos_dir_deadband >= 1.0:
            return False
        dot = prev[0] * vec[0] + prev[1] * vec[1] + prev[2] * vec[2]
        prev_n2 = prev[0] * prev[0] + prev[1] * prev[1] + prev[2] * prev[2]
        vec_n2 = vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2]
        if prev_n2 <= 0.0 or vec_n2 <= 0.0:
            return False
        return bool(dot >= self._cos_dir_deadband * sqrt(prev_n2 * vec_n2))

    def _cached_attr(self, key: str, value: Any, target: Any, attr: str) -> None:
        """Write ``setattr(target, attr, value)`` unless *key* already holds *value*."""
        if self._written.get(key, _MISSING) == value:
            return
        setattr(target, attr, value)
        self._written[key] = value

    def register_frame_alias(
        self,
        source_frame: Any,
        backing_frame: Any,
        transform: DirectionTransform,
    ) -> None:
        """Map a client-created *source_frame* onto a persistent *backing_frame*.

        AutoPilot commands expressed in *source_frame* are rotated locally into
        *backing_frame* so ``auto_pilot.reference_frame`` is never left pointing
        at a client-owned frame that kRPC destroys on disconnect.
        """
        for idx, (src, _, _) in enumerate(self._frame_aliases):
            if src == source_frame:
                self._frame_aliases[idx] = (source_frame, backing_frame, transform)
                return
        self._frame_aliases.append((source_frame, backing_frame, transform))

    def _resolve_frame(self, reference_frame: Any) -> tuple[Any, DirectionTransform | None]:
        for src, backing, transform in self._frame_aliases:
            if src == reference_frame:
                return backing, transform
        return reference_frame, None

    def clear_cache(self) -> None:
        """Forget every remembered control write.

        The cache only tracks values written *through this gateway*.  KSP can
        change control state behind its back (staging, action groups, another
        client, a scene reload).  Call this after any such event, or before
        re-asserting safety-critical switches such as RCS/SAS/legs.
        """
        self._written.clear()
        self._last_ref_frame = None
        self._ap_engaged = None

    @property
    def raw(self) -> Any:
        """Direct access to the underlying kRPC ``Control`` object.
        Bypasses throttle clamping and all safety checks.
        """
        return self._control

    @property
    def auto_pilot(self) -> Any:
        """Direct access to the underlying kRPC ``AutoPilot`` object.
        Use for tuning gains, smoothing, and other advanced parameters
        not exposed by :meth:`apply`.
        """
        return self._auto_pilot

    # -- throttle -----------------------------------------------------------

    @property
    def throttle(self) -> float:
        """Vessel throttle, clamped to [0.0, 1.0] on write.  Reads the
        value currently applied to the vessel (combined kRPC + keyboard +
        SAS + trim input), which refreshes one physics tick after a set.
        """
        return float(self._control.throttle)

    @throttle.setter
    def throttle(self, value: float) -> None:
        v = min(1.0, max(0.0, float(value)))
        if self._throttle_unchanged(v):
            return
        self._control.throttle = v
        self._written["throttle"] = v

    # -- raw stick inputs ---------------------------------------------------

    @property
    def pitch(self) -> float:
        """Pitch control input (-1.0 … 1.0). Equivalent to W/S keys."""
        return float(self._control.pitch)

    @pitch.setter
    def pitch(self, value: float) -> None:
        v = float(value)
        self._cached_attr("pitch", v, self._control, "pitch")

    @property
    def yaw(self) -> float:
        """Yaw control input (-1.0 … 1.0). Equivalent to A/D keys."""
        return float(self._control.yaw)

    @yaw.setter
    def yaw(self, value: float) -> None:
        v = float(value)
        self._cached_attr("yaw", v, self._control, "yaw")

    @property
    def roll(self) -> float:
        """Roll control input (-1.0 … 1.0). Equivalent to Q/E keys."""
        return float(self._control.roll)

    @roll.setter
    def roll(self, value: float) -> None:
        v = float(value)
        self._cached_attr("roll", v, self._control, "roll")

    # -- systems ------------------------------------------------------------

    @property
    def sas(self) -> bool:
        """SAS (Stability Assist System) state.  Note that engaging the
        AutoPilot forces SAS off; setting this to ``True`` while the
        autopilot is engaged throws an exception.
        """
        return bool(self._control.sas)

    @sas.setter
    def sas(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("sas", v, self._control, "sas")
        if v:
            self._ap_engaged = None

    @property
    def rcs(self) -> bool:
        """RCS (Reaction Control System) state."""
        return bool(self._control.rcs)

    @rcs.setter
    def rcs(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("rcs", v, self._control, "rcs")

    @property
    def legs(self) -> bool:
        """Deployment state of all landing legs."""
        return bool(self._control.legs)

    @legs.setter
    def legs(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("legs", v, self._control, "legs")

    @property
    def gear(self) -> bool:
        """Deployment state of landing gear / wheels."""
        return bool(self._control.gear)

    @gear.setter
    def gear(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("gear", v, self._control, "gear")

    @property
    def lights(self) -> bool:
        """Lights toggle."""
        return bool(self._control.lights)

    @lights.setter
    def lights(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("lights", v, self._control, "lights")

    @property
    def brakes(self) -> bool:
        """Wheel brakes state."""
        return bool(self._control.brakes)

    @brakes.setter
    def brakes(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("brakes", v, self._control, "brakes")

    @property
    def abort(self) -> bool:
        """Abort action-group state."""
        return bool(self._control.abort)

    @abort.setter
    def abort(self, value: bool) -> None:
        v = bool(value)
        self._cached_attr("abort", v, self._control, "abort")

    # -- auto-pilot ---------------------------------------------------------

    @property
    def auto_pilot_engaged(self) -> bool:
        """Whether the kRPC AutoPilot is currently engaged (read-only)."""
        return bool(self._auto_pilot.engaged)

    def engage_auto_pilot(self) -> None:
        """Engage the kRPC AutoPilot. Sets ``auto_pilot.engaged = True``."""
        self._auto_pilot.engaged = True
        self._ap_engaged = True

    def disengage_auto_pilot(self) -> None:
        """Disengage the kRPC AutoPilot. Sets ``auto_pilot.engaged = False``."""
        self._auto_pilot.engaged = False
        self._ap_engaged = False

    # -- combined command ---------------------------------------------------

    def apply(
        self,
        *,
        throttle: float | None = None,
        pitch: float | None = None,
        yaw: float | None = None,
        roll: float | None = None,
        target_direction: Vec3 | None = None,
        up: Vec3 | None = None,
        roll_angle: float | None = None,
        reference_frame: Any = None,
        sas: bool | None = None,
        rcs: bool | None = None,
        legs: bool | None = None,
        gear: bool | None = None,
        brakes: bool | None = None,
    ) -> None:
        """Apply a set of control commands in a single call.

        Every parameter is keyword-only and optional — only those that are
        not ``None`` are written to kRPC. This lets the caller update
        throttle and attitude independently::

            controls.apply(throttle=0.7)
            controls.apply(target_direction=(0, -1, 0), reference_frame=frame)

        Keyword Args:
            throttle: Main throttle (0.0 … 1.0, clamped automatically).
            pitch: Raw pitch stick input (-1.0 … 1.0).
            yaw: Raw yaw stick input (-1.0 … 1.0).
            roll: Raw roll stick input (-1.0 … 1.0).
            target_direction: Nose direction vector (normalised
                automatically).  When provided the kRPC AutoPilot is
                engaged and SAS is turned off by the server.
            up: Roll reference vector passed to
                ``AutoPilot.up_reference``. Optional; defaults to the
                frame's built-in up axis.
            roll_angle: Additional roll about the nose axis in degrees.
                Optional; when omitted roll is not constrained.
            reference_frame: kRPC reference frame that *target_direction*
                and *up* are expressed in.  **Required** if
                *target_direction* is given, otherwise ignored.
            sas: SAS state toggle.
            rcs: RCS state toggle.
            legs: Landing-legs deployment toggle.
            gear: Landing-gear/wheels deployment toggle.
            brakes: Brakes / deployable aero-surface (e.g. grid fins) toggle.

        Raises:
            ValueError: if *target_direction* is given but
                *reference_frame* is ``None``, or if *target_direction*
                is the zero vector.
        """
        with PROFILER.section("ctl.apply"):
            if pitch is not None:
                self.pitch = pitch
            if yaw is not None:
                self.yaw = yaw
            if roll is not None:
                self.roll = roll
            if sas is not None:
                self.sas = sas
            if rcs is not None:
                self.rcs = rcs
            if legs is not None:
                self.legs = legs
            if gear is not None:
                self.gear = gear
            if brakes is not None:
                self.brakes = brakes
            if target_direction is not None:
                self._apply_attitude_and_throttle(
                    throttle=throttle,
                    direction=target_direction,
                    up=up,
                    roll_angle=roll_angle,
                    reference_frame=reference_frame,
                )
            elif throttle is not None:
                with PROFILER.section("ctl.throttle"):
                    self.throttle = throttle

    def warmup(self) -> bool:
        """Precompile kRPC 0.9.0 atomic control expressions before liftoff."""
        return self._compiled is not None and self._compiled.warmup()

    def _set_reference_frame(self, reference_frame: Any) -> None:
        try:
            self._auto_pilot.reference_frame = reference_frame
        except Exception as exc:
            if not _is_destroyed_object_error(exc):
                raise
            try:
                self._auto_pilot.reset()
                self._written.clear()
                self._ap_engaged = False
                self._auto_pilot.reference_frame = reference_frame
            except Exception as reset_exc:
                if not _is_destroyed_object_error(reset_exc):
                    raise
                raise InvalidState(
                    "vessel AutoPilot holds a destroyed reference frame from a prior "
                    "kRPC session that cannot be cleared remotely; "
                    "quickload or reload the flight scene to reset the vessel"
                ) from reset_exc
        self._last_ref_frame = reference_frame
        # Changing reference_frame re-interprets stored target vectors in kRPC,
        # so invalidate cached attitude targets to guarantee fresh writes.
        for key in ("target_direction", "up_reference", "target_roll"):
            self._written.pop(key, None)

    def _prepare_attitude(
        self,
        direction: Vec3,
        up: Vec3 | None,
        reference_frame: Any,
    ) -> tuple[Vec3, Vec3 | None]:
        if reference_frame is None:
            raise ValueError("reference_frame is required when commanding target_direction")
        norm = sqrt(sum(component * component for component in direction))
        if norm == 0:
            raise ValueError("target_direction must be non-zero")
        unit_dir: Vec3 = (direction[0] / norm, direction[1] / norm, direction[2] / norm)
        backing_frame, transform = self._resolve_frame(reference_frame)
        if transform is not None:
            unit_dir = transform(unit_dir)
            up_vec: Vec3 | None = (
                None if up is None else transform((float(up[0]), float(up[1]), float(up[2])))
            )
        else:
            up_vec = None if up is None else (float(up[0]), float(up[1]), float(up[2]))
        # kRPC remote objects compare by server object id via ``__eq__`` (each
        # attribute access returns a fresh proxy), so ``!=`` — not ``is`` — is
        # required to detect an actual reference-frame change.
        with PROFILER.section("ctl.refframe"):
            if backing_frame != self._last_ref_frame:
                self._set_reference_frame(backing_frame)
        return unit_dir, up_vec

    def _resolve_engage_needed(self) -> bool:
        if self._ap_engaged is True:
            return False
        if self._ap_engaged is None:
            with PROFILER.section("ctl.engaged"):
                engaged = self.auto_pilot_engaged
            if engaged:
                self._ap_engaged = True
                return False
        return True

    def _record_attitude_written(
        self,
        unit_dir: Vec3,
        up_vec: Vec3,
        roll_val: float,
        *,
        throttle: float | None = None,
        engaged: bool = False,
    ) -> None:
        if throttle is not None:
            self._written["throttle"] = throttle
        self._written["up_reference"] = up_vec
        self._written["target_direction"] = unit_dir
        self._written["target_roll"] = roll_val
        if engaged:
            self._ap_engaged = True

    def _dispatch_compiled(
        self,
        *,
        clamped_thr: float | None,
        unit_dir: Vec3,
        up_vec: Vec3 | None,
        roll_val: float | None,
        thr_dirty: bool,
        dir_dirty: bool,
        up_dirty: bool,
        roll_dirty: bool,
        need_engage: bool,
    ) -> tuple[bool, bool, bool, bool, bool]:
        compiled = self._compiled
        if compiled is None:
            return thr_dirty, dir_dirty, up_dirty, roll_dirty, need_engage

        if (
            thr_dirty
            and clamped_thr is not None
            and dir_dirty
            and not (up_dirty or roll_dirty or need_engage)
        ):
            with PROFILER.section("ctl.batch"):
                batched = compiled.run_throttle_and_direction(clamped_thr, unit_dir)
            if batched:
                self._written["throttle"] = clamped_thr
                self._written["target_direction"] = unit_dir
                return False, False, up_dirty, roll_dirty, need_engage
        elif (
            up_vec is not None
            and roll_val is not None
            and thr_dirty
            and clamped_thr is not None
            and (dir_dirty or up_dirty or roll_dirty or need_engage)
        ):
            with PROFILER.section("ctl.batch"):
                batched = compiled.run_throttle_and_attitude(
                    clamped_thr, unit_dir, up_vec, roll_val, need_engage
                )
            if batched:
                self._record_attitude_written(
                    unit_dir, up_vec, roll_val, throttle=clamped_thr, engaged=need_engage
                )
                return False, False, False, False, False
        elif (
            up_vec is not None
            and roll_val is not None
            and not thr_dirty
            and (int(dir_dirty) + int(up_dirty) + int(roll_dirty) + int(need_engage)) >= 2
        ):
            with PROFILER.section("ctl.batch"):
                batched = compiled.run_attitude(unit_dir, up_vec, roll_val, need_engage)
            if batched:
                self._record_attitude_written(unit_dir, up_vec, roll_val, engaged=need_engage)
                return thr_dirty, False, False, False, False
        return thr_dirty, dir_dirty, up_dirty, roll_dirty, need_engage

    def _apply_attitude_and_throttle(
        self,
        *,
        throttle: float | None,
        direction: Vec3,
        up: Vec3 | None,
        roll_angle: float | None,
        reference_frame: Any,
    ) -> None:
        unit_dir, up_vec = self._prepare_attitude(direction, up, reference_frame)
        clamped_thr = None if throttle is None else min(1.0, max(0.0, float(throttle)))
        roll_val = None if roll_angle is None else float(roll_angle)
        thr_dirty = clamped_thr is not None and not self._throttle_unchanged(clamped_thr)
        dir_dirty = not self._direction_unchanged("target_direction", unit_dir)
        up_dirty = up_vec is not None and not self._direction_unchanged("up_reference", up_vec)
        roll_dirty = (
            roll_val is not None and self._written.get("target_roll", _MISSING) != roll_val
        )
        need_engage = self._resolve_engage_needed()

        thr_dirty, dir_dirty, up_dirty, roll_dirty, need_engage = self._dispatch_compiled(
            clamped_thr=clamped_thr,
            unit_dir=unit_dir,
            up_vec=up_vec,
            roll_val=roll_val,
            thr_dirty=thr_dirty,
            dir_dirty=dir_dirty,
            up_dirty=up_dirty,
            roll_dirty=roll_dirty,
            need_engage=need_engage,
        )

        if thr_dirty and clamped_thr is not None:
            with PROFILER.section("ctl.throttle"):
                self._control.throttle = clamped_thr
                self._written["throttle"] = clamped_thr

        set_dir_up = getattr(self._auto_pilot, "set_direction_and_up", None)
        if (
            up_vec is not None
            and roll_val is not None
            and callable(set_dir_up)
            and (up_dirty or (dir_dirty and roll_dirty))
        ):
            with PROFILER.section("ctl.attitude"):
                set_dir_up(unit_dir, up_vec, roll_val)
                self._record_attitude_written(unit_dir, up_vec, roll_val)
        else:
            if up_dirty and up_vec is not None:
                with PROFILER.section("ctl.up"):
                    self._auto_pilot.up_reference = up_vec
                    self._written["up_reference"] = up_vec
            if dir_dirty:
                with PROFILER.section("ctl.dir"):
                    self._auto_pilot.target_direction = unit_dir
                    self._written["target_direction"] = unit_dir
            if roll_dirty and roll_val is not None:
                with PROFILER.section("ctl.roll"):
                    self._auto_pilot.target_roll = roll_val
                    self._written["target_roll"] = roll_val

        if need_engage:
            with PROFILER.section("ctl.engage"):
                self.engage_auto_pilot()

    @property
    def target_smoothing_time(self) -> float:
        """The duration (seconds) over which a change to ``target_direction``
        is slewed smoothly by the kRPC AutoPilot.  Set to 0.0 for instant
        response; 0.2--0.5 is typical for gfld-guided trajectories.
        """
        return float(self._auto_pilot.target_smoothing_time)

    @target_smoothing_time.setter
    def target_smoothing_time(self, value: float) -> None:
        self._auto_pilot.target_smoothing_time = value

    @property
    def pitch_yaw_attenuation_angle(self) -> float:
        """High angle (deg) of the kRPC AutoPilot pitch/yaw pointing ramp.

        Target angular velocity ramps linearly to zero at half this angle.
        """
        return float(self._auto_pilot.pitch_yaw_attenuation_angle)

    @pitch_yaw_attenuation_angle.setter
    def pitch_yaw_attenuation_angle(self, value: float) -> None:
        self._auto_pilot.pitch_yaw_attenuation_angle = float(value)

    # -- staging / action groups -------------------------------------------

    def activate_next_stage(self) -> list[Any]:
        """Activate the next stage (equivalent to Space). Returns any
        vessels that were jettisoned; they could be re-registered with
        ``ConnectionManager.add_booster`` for simultaneous recovery.
        """
        result = list(self._control.activate_next_stage())
        self.clear_cache()
        return result

    def set_action_group(self, group: int, state: bool) -> None:
        """Set the state of action group *group* (0-9, or 0-250 with the
        Extended Action Groups mod).
        """
        self._control.set_action_group(group, state)
        self.clear_cache()

    def get_action_group(self, group: int) -> bool:
        """Return whether action group *group* is currently enabled."""
        return bool(self._control.get_action_group(group))

    def toggle_action_group(self, group: int) -> None:
        """Toggle the state of action group *group*."""
        self._control.toggle_action_group(group)
        self.clear_cache()

    # -- emergency ----------------------------------------------------------

    def reset_auto_pilot(self) -> None:
        """Reset kRPC AutoPilot state and detach from any client-owned frame."""
        self._auto_pilot.reset()
        self._written.clear()
        self._last_ref_frame = None
        self._ap_engaged = False

    def cut_thrust(self) -> None:
        """Emergency stop: zero throttle, raw sticks, and disengage the AutoPilot.

        This is the primitive behind ``ConnectionManager.abort_all``.
        """
        if self._compiled is not None and self._compiled.run_cut_thrust():
            self._written.clear()
            self._ap_engaged = False
            return
        self._control.throttle = 0.0
        self._control.pitch = 0.0
        self._control.yaw = 0.0
        self._control.roll = 0.0
        self.disengage_auto_pilot()
        self._written.clear()
