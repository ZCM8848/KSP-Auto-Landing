"""Debug drawing tools on a dedicated kRPC connection.

Drawing RPCs run on their own connection so they never contend with the
control loops. Reference frames are re-created on this connection (frames are
per-connection objects) using the same math as the control side.
"""

from __future__ import annotations

import logging
import threading
from collections.abc import Sequence
from typing import Any

import krpc
import numpy as np

from .exceptions import TargetNotRegistered, VesselNotFound
from .reference_frames import create_target_reference_frame

logger = logging.getLogger(__name__)

Vec3 = tuple[float, float, float]
RGB = tuple[float, float, float]
Points = Sequence[Any] | np.ndarray

_MIN_TRAIL_STEP_SQ = 0.01

_AXIS_COLORS: dict[str, RGB] = {
    "x": (1.0, 0.0, 0.0),
    "y": (0.0, 1.0, 0.0),
    "z": (0.0, 0.0, 1.0),
}


def _points(positions: Points) -> list[Vec3]:
    return [(float(p[0]), float(p[1]), float(p[2])) for p in positions]


class DebugConnection:
    """A dedicated kRPC connection used exclusively for debug drawing.

    All vessels' ``DebugProxy`` instances share a single
    ``DebugConnection`` so that drawing RPCs never contend with the
    control connections.  Created by ``ConnectionManager.enable_debug()``.
    """

    def __init__(self, *, name: str, address: str, port: int = 50000) -> None:
        self._client = krpc.connect(name=name, address=address, port=port)
        self._closed = False
        self._close_lock = threading.Lock()
        self._lock = threading.RLock()

    @property
    def client(self) -> Any:
        """The underlying kRPC ``Client`` for this debug session."""
        return self._client

    @property
    def lock(self) -> threading.RLock:
        """Shared re-entrant lock serializing all proxies on this connection."""
        return self._lock

    @property
    def closed(self) -> bool:
        """Whether this connection has been closed."""
        return self._closed

    def close(self) -> None:
        """Close the debug connection.  kRPC automatically removes all
        drawn objects belonging to this client.  Idempotent.
        """
        with self._close_lock:
            if self._closed:
                return
            self._closed = True
            with self._lock:
                self._client.close()


class DebugLine:
    """A single line segment drawn in the flight scene.

    Wraps a kRPC ``Drawing.Line`` object.  Its ``start`` and ``end``
    properties are read/write, so lines can be moved without recreating them
    (see :meth:`set_points`).
    """

    def __init__(self, line: Any) -> None:
        self._line = line

    @property
    def color(self) -> RGB:
        """Line colour as an (R, G, B) tuple, each channel 0.0–1.0."""
        return tuple(self._line.color)

    @color.setter
    def color(self, value: RGB) -> None:
        self._line.color = value

    @property
    def visible(self) -> bool:
        """Whether the line is currently visible."""
        return bool(self._line.visible)

    @visible.setter
    def visible(self, value: bool) -> None:
        self._line.visible = value

    @property
    def thickness(self) -> float:
        """Line thickness."""
        return float(self._line.thickness)

    @thickness.setter
    def thickness(self, value: float) -> None:
        self._line.thickness = value

    def set_points(self, start: Vec3, end: Vec3) -> None:
        """Move the line to new endpoints without an ``add_line`` RPC."""
        self._line.start = start
        self._line.end = end

    def remove(self) -> None:
        """Remove this line from the scene permanently."""
        self._line.remove()

    def clear(self) -> None:
        """Alias for :meth:`remove`."""
        self.remove()


class DebugMarker:
    """A group of :class:`DebugLine` objects treated as a single drawable.
    Returned by ``DebugProxy.reference_frame``.  Use :meth:`clear` to
    remove all axes at once.
    """

    def __init__(self, lines: list[DebugLine]) -> None:
        self._lines = lines

    @property
    def visible(self) -> bool:
        """``True`` when every line in the marker is visible."""
        return all(line.visible for line in self._lines)

    @visible.setter
    def visible(self, value: bool) -> None:
        for line in self._lines:
            line.visible = value

    def clear(self) -> None:
        """Remove every line in this marker from the scene."""
        for line in self._lines:
            line.remove()
        self._lines = []


class DebugTrajectory:
    """A continuous trajectory drawn via kRPC 0.9.0 ``Polyline`` when available.

    On kRPC >= 0.9.0 a single ``Drawing.Polyline`` is created and updated in
    place via ``polyline.vertices = points`` (1 RPC regardless of waypoint count).
    On legacy kRPC <= 0.8 (or fakes without ``add_polyline``), falls back to a
    chain of ``DebugLine`` segments updated in place when the point count matches.

    Attributes:
        name: The key used to retrieve this trajectory from
            :class:`DebugProxy`.
    """

    def __init__(
        self,
        *,
        client: Any,
        frame: Any,
        name: str,
        positions: Points,
        color: RGB,
        thickness: float,
    ) -> None:
        self._client = client
        self._frame = frame
        self.name = name
        self._color = color
        self._thickness = thickness
        self._visible = True
        self._use_polyline = callable(getattr(client.drawing, "add_polyline", None))
        self._polyline: Any = None
        self._lines: list[DebugLine] = []
        self.update(positions)

    @property
    def color(self) -> RGB:
        """Trajectory colour; applies to the polyline or every segment."""
        return self._color

    @color.setter
    def color(self, value: RGB) -> None:
        self._color = value
        if self._polyline is not None:
            self._polyline.color = value
            return
        for line in self._lines:
            line.color = value

    @property
    def visible(self) -> bool:
        """Whether the trajectory is visible."""
        if self._polyline is not None:
            return bool(self._polyline.visible)
        return all(line.visible for line in self._lines)

    @visible.setter
    def visible(self, value: bool) -> None:
        flag = bool(value)
        self._visible = flag
        if self._polyline is not None:
            self._polyline.visible = flag
            return
        for line in self._lines:
            line.visible = flag

    @property
    def thickness(self) -> float:
        """Line thickness for the polyline or all segments."""
        return self._thickness

    @thickness.setter
    def thickness(self, value: float) -> None:
        self._thickness = value
        if self._polyline is not None:
            self._polyline.thickness = value
            return
        for line in self._lines:
            line.thickness = value

    def update(self, positions: Points) -> None:
        """Replace the trajectory with a new set of waypoints.

        *positions* accepts ``list[tuple]``, ``list[Vector3]``, or a 2-D
        numpy array.
        """
        points = _points(positions)
        if self._use_polyline:
            if len(points) < 2:
                self.clear()
                return
            if self._polyline is None:
                poly = self._client.drawing.add_polyline(points, self._frame)
                poly.color = self._color
                poly.thickness = self._thickness
                if not self._visible:
                    poly.visible = False
                self._polyline = poly
            else:
                self._polyline.vertices = points
            return
        if len(points) - 1 != len(self._lines):
            self._build(points)
            return
        for index, line in enumerate(self._lines):
            line.set_points(points[index], points[index + 1])

    def clear(self) -> None:
        """Remove the trajectory from the scene."""
        if self._polyline is not None:
            self._polyline.remove()
            self._polyline = None
        for line in self._lines:
            line.remove()
        self._lines = []

    def _build(self, points: list[Vec3]) -> None:
        self.clear()
        if len(points) < 2:
            return
        drawing = self._client.drawing
        for index in range(len(points) - 1):
            line = drawing.add_line(points[index], points[index + 1], self._frame)
            line.color = self._color
            line.thickness = self._thickness
            if not self._visible:
                line.visible = False
            self._lines.append(DebugLine(line))


class DebugProxy:
    """Per-vessel drawing interface backed by a shared debug connection.

    Obtain via ``VesselHandle.debug`` after ``ConnectionManager.enable_debug()``.

    Reference frames are recreated on the debug connection (frames are
    per-connection objects) using the same math as the control side.  Five
    frame names are supported:

    * ``"target"`` — landing-site frame (needs ``register_target`` first)
    * ``"body"`` — parent celestial body frame
    * ``"vessel"`` — vessel-local frame (origin at CoM)
    * ``"surface"`` — surface-relative frame
    * ``"orbital"`` — orbital frame

    All drawing methods accept ``frame_name`` to select which frame their
    coordinates are expressed in.
    """

    def __init__(
        self,
        *,
        client: Any,
        body_name: str,
        vessel_name: str,
        target_lon: float | None,
        target_lat: float | None,
        lock: threading.RLock | None = None,
    ) -> None:
        self._client = client
        self._body_name = body_name
        self._vessel_name = vessel_name
        self._target_lon = target_lon
        self._target_lat = target_lat
        self._frames: dict[str, Any] = {}
        self._debug_vessel: Any = None
        self._owned: list[Any] = []
        self._trajectories: dict[str, DebugTrajectory] = {}
        # Guards internal containers and serializes RPCs across proxies that
        # share one DebugConnection.  An RLock keeps nested calls safe.
        self._lock = lock if lock is not None else threading.RLock()

    def _resolve_debug_vessel(self) -> Any:
        """Lazily find this vessel on the debug connection by name."""
        if self._debug_vessel is not None:
            return self._debug_vessel
        for vessel in self._client.space_center.vessels:
            if vessel.name == self._vessel_name:
                self._debug_vessel = vessel
                return vessel
        raise VesselNotFound(
            f"no vessel named {self._vessel_name!r} found on debug connection"
        )

    def set_target(self, *, lon: float, lat: float) -> None:
        """Update the stored landing coordinates and bust the cached
        ``"target"`` frame so it will be recreated on next access.
        """
        with self._lock:
            self._target_lon = lon
            self._target_lat = lat
            self._frames.pop("target", None)

    def _frame(self, frame_name: str) -> Any:
        with self._lock:
            cached = self._frames.get(frame_name)
            if cached is not None:
                return cached
            space_center = self._client.space_center
            if frame_name == "target":
                if self._target_lon is None or self._target_lat is None:
                    raise TargetNotRegistered("no target registered for this booster")
                body = space_center.bodies[self._body_name]
                frame = create_target_reference_frame(
                    space_center, body, self._target_lon, self._target_lat
                )
            elif frame_name == "body":
                frame = space_center.bodies[self._body_name].reference_frame
            elif frame_name == "vessel":
                frame = self._resolve_debug_vessel().reference_frame
            elif frame_name == "surface":
                frame = self._resolve_debug_vessel().surface_reference_frame
            elif frame_name == "orbital":
                frame = self._resolve_debug_vessel().orbital_reference_frame
            else:
                raise KeyError(
                    f"unknown frame {frame_name!r}"
                    f" (available: target, body, vessel, surface, orbital)"
                )
            self._frames[frame_name] = frame
            return frame

    @property
    def supports_polyline(self) -> bool:
        """``True`` when the backing kRPC server provides ``Drawing.add_polyline``."""
        return callable(getattr(self._client.drawing, "add_polyline", None))

    def reference_frame(self, *, frame_name: str = "target", length: float = 10.0) -> DebugMarker:
        """Draw the three axes of *frame_name* as red (x), green (y), and
        blue (z) lines of length *length* originating at the frame's origin.

        Uses kRPC 0.9.0 ``Drawing.add_axes`` (1 RPC) when available, falling
        back to three ``add_line`` calls on older servers.
        """
        # frame lookup + drawable creation + registration must be atomic with
        # respect to clear_all(): a drawable appended outside the lock could be
        # orphaned (never cleared) if clear_all() empties _owned in between.
        with self._lock:
            frame = self._frame(frame_name)
            add_axes = getattr(self._client.drawing, "add_axes", None)
            if callable(add_axes):
                raw_lines = add_axes(frame, length=length)
                lines = [DebugLine(line) for line in raw_lines]
            else:
                origin = (0.0, 0.0, 0.0)
                ends: list[Vec3] = [(length, 0.0, 0.0), (0.0, length, 0.0), (0.0, 0.0, length)]
                lines = [
                    DebugLine(self._client.drawing.add_line(origin, end, frame)) for end in ends
                ]
                for line, axis in zip(lines, "xyz", strict=True):
                    line.color = _AXIS_COLORS[axis]
                    line.thickness = 0.1
            marker = DebugMarker(lines)
            self._owned.append(marker)
        return marker

    def direction(
        self,
        direction: Vec3,
        *,
        frame_name: str = "target",
        length: float = 10.0,
        color: RGB = (1.0, 1.0, 1.0),
        thickness: float = 0.1,
    ) -> DebugLine:
        """Draw a direction vector starting from the origin of *frame_name*.

        Returns a :class:`DebugLine` that can be toggled, recoloured, or
        removed later.
        """
        with self._lock:
            frame = self._frame(frame_name)
            line = DebugLine(
                self._client.drawing.add_direction(direction, frame, length=length)
            )
            line.color = color
            line.thickness = thickness
            self._owned.append(line)
        return line

    def line(
        self,
        start: Vec3,
        end: Vec3,
        *,
        frame_name: str = "target",
        color: RGB = (1.0, 1.0, 1.0),
        thickness: float = 0.1,
    ) -> DebugLine:
        """Draw an arbitrary line segment from *start* to *end* in
        *frame_name*.

        Returns a :class:`DebugLine`.
        """
        with self._lock:
            frame = self._frame(frame_name)
            line = DebugLine(self._client.drawing.add_line(start, end, frame))
            line.color = color
            line.thickness = thickness
            self._owned.append(line)
        return line

    def get_trajectory(self, name: str) -> DebugTrajectory | None:
        """Return the named :class:`DebugTrajectory`, or ``None`` if absent."""
        with self._lock:
            return self._trajectories.get(name)

    def trajectory(
        self,
        positions: Points,
        *,
        name: str,
        frame_name: str = "target",
        color: RGB = (0.0, 1.0, 0.0),
        thickness: float = 0.2,
    ) -> DebugTrajectory:
        """Create or update a named trajectory in *frame_name*.

        When the number of waypoints is unchanged between calls only
        ``start`` / ``end`` positions are patched on the existing line
        segments — no ``add_line`` RPCs.

        *positions* may be a ``list[tuple]``, ``list[Vector3]``, or a
        2-D ``numpy.ndarray`` of shape ``(N, 3)``.
        """
        with self._lock:
            trajectory = self._trajectories.get(name)
            if trajectory is None:
                trajectory = DebugTrajectory(
                    client=self._client,
                    frame=self._frame(frame_name),
                    name=name,
                    positions=positions,
                    color=color,
                    thickness=thickness,
                )
                self._trajectories[name] = trajectory
                self._owned.append(trajectory)
            else:
                trajectory.update(positions)
            return trajectory

    @property
    def trajectories(self) -> dict[str, DebugTrajectory]:
        """A shallow copy of ``{name: DebugTrajectory}``."""
        with self._lock:
            return dict(self._trajectories)

    def clear(self, name: str) -> None:
        """Remove the named trajectory and delete its registration."""
        with self._lock:
            trajectory = self._trajectories.pop(name, None)
            if trajectory is not None:
                trajectory.clear()
                if trajectory in self._owned:
                    self._owned.remove(trajectory)

    def clear_all(self) -> None:
        """Remove **every** drawable owned by this proxy (reference frames,
        directions, lines, and trajectories), clearing the scene for
        this vessel.
        """
        with self._lock:
            for drawable in self._owned:
                drawable.clear()
            self._owned = []
            self._trajectories = {}


class AsyncDebugDrawer:
    """Non-blocking background drawer so debug RPCs never stall a control loop."""

    def __init__(
        self,
        debug_proxy: DebugProxy,
        *,
        frame_name: str = "target",
        axis_length: float = 15.0,
        max_plan_points: int = 12,
        max_trail_points: int = 500,
        plan_color: RGB = (0.0, 1.0, 0.3),
        trail_color: RGB = (0.2, 0.8, 1.0),
    ) -> None:
        self._debug = debug_proxy
        self._frame_name = frame_name
        self._axis_length = float(axis_length)
        self._max_plan_points = max(int(max_plan_points), 2)
        self._max_trail_points = max(int(max_trail_points), 2)
        self._plan_color = plan_color
        self._trail_color = trail_color
        self._cond = threading.Condition(threading.Lock())
        self._stop = False
        self._plan_pts: np.ndarray | None = None
        self._plan_dirty = False
        self._trail_queue: list[Vec3] = []
        self._trail_pts: list[Vec3] = []
        self._last_trail_pt: Vec3 | None = None
        self._thread: threading.Thread | None = None

    def __enter__(self) -> AsyncDebugDrawer:
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()

    def start(self) -> None:
        """Draw the frame axes and launch the background drawing thread."""
        with self._cond:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop = False
        self._debug.reference_frame(frame_name=self._frame_name, length=self._axis_length)
        thread = threading.Thread(target=self._run, name="debug-draw", daemon=True)
        with self._cond:
            self._thread = thread
        thread.start()

    def submit_plan(self, positions: np.ndarray) -> None:
        """Queue the latest trajectory plan (downsampled) for drawing."""
        n = positions.shape[0]
        if n > self._max_plan_points:
            idx = np.linspace(0, n - 1, self._max_plan_points, dtype=int)
            pts = np.array(positions[idx], dtype=float)
        else:
            pts = np.array(positions, dtype=float)
        with self._cond:
            self._plan_pts = pts
            self._plan_dirty = True
            self._cond.notify()

    def submit_trail(self, point: Vec3) -> None:
        """Queue a flown-trail waypoint for drawing."""
        with self._cond:
            self._trail_queue.append(point)
            self._cond.notify()

    def stop(self) -> None:
        """Stop the background drawing thread cleanly."""
        with self._cond:
            self._stop = True
            thread = self._thread
            self._thread = None
            self._cond.notify_all()
        if thread is not None:
            thread.join(timeout=1.5)

    def _append_trail_points(self, trail_pts: list[Vec3]) -> None:
        if not self._debug.supports_polyline:
            for pt in trail_pts:
                if self._last_trail_pt is not None:
                    self._debug.line(
                        self._last_trail_pt,
                        pt,
                        frame_name=self._frame_name,
                        color=self._trail_color,
                        thickness=0.25,
                    )
                self._last_trail_pt = pt
            return
        updated = False
        for pt in trail_pts:
            if self._last_trail_pt is not None:
                dx = pt[0] - self._last_trail_pt[0]
                dy = pt[1] - self._last_trail_pt[1]
                dz = pt[2] - self._last_trail_pt[2]
                if dx * dx + dy * dy + dz * dz < _MIN_TRAIL_STEP_SQ:
                    continue
            self._trail_pts.append(pt)
            self._last_trail_pt = pt
            updated = True
        if len(self._trail_pts) > self._max_trail_points:
            idx = np.linspace(0, len(self._trail_pts) - 1, self._max_trail_points, dtype=int)
            self._trail_pts = [self._trail_pts[int(i)] for i in idx]
        if updated and len(self._trail_pts) >= 2:
            self._debug.trajectory(
                self._trail_pts,
                name="trail",
                frame_name=self._frame_name,
                color=self._trail_color,
                thickness=0.25,
            )

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._stop and not self._plan_dirty and not self._trail_queue:
                    self._cond.wait()
                if self._stop:
                    return
                plan_pts: np.ndarray | None = None
                if self._plan_dirty and self._plan_pts is not None:
                    plan_pts = self._plan_pts
                    self._plan_dirty = False
                trail_pts = self._trail_queue
                self._trail_queue = []
            try:
                if plan_pts is not None and len(plan_pts) >= 2:
                    self._debug.trajectory(
                        plan_pts,
                        name="pdg_plan",
                        frame_name=self._frame_name,
                        color=self._plan_color,
                        thickness=0.35,
                    )
                if trail_pts:
                    self._append_trail_points(trail_pts)
            except Exception as exc:
                if not self._stop:
                    logger.warning("debug drawing thread stopped after error: %s", exc)
                return
