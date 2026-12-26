"""Reference frame construction for the KSP isolation layer."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, radians, sin
from typing import Any

Vec3 = tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class DirectionTransform:
    """Immutable 3x3 direction-only rotation matrix stored as three column vectors."""

    c0: Vec3
    c1: Vec3
    c2: Vec3

    def __call__(self, vector: Vec3) -> Vec3:
        x, y, z = vector
        c0, c1, c2 = self.c0, self.c1, self.c2
        return (
            c0[0] * x + c1[0] * y + c2[0] * z,
            c0[1] * x + c1[1] * y + c2[1] * z,
            c0[2] * x + c1[2] * y + c2[2] * z,
        )


def sample_direction_transform(
    space_center: Any,
    source_frame: Any,
    target_frame: Any,
) -> DirectionTransform:
    """Sample the rigid rotation mapping directions from *source_frame* to *target_frame*."""
    cols: list[Vec3] = []
    for basis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
        out = space_center.transform_direction(basis, source_frame, target_frame)
        cols.append((float(out[0]), float(out[1]), float(out[2])))
    return DirectionTransform(cols[0], cols[1], cols[2])


def create_target_reference_frame(
    space_center: Any,
    body: Any,
    target_lon: float,
    target_lat: float,
) -> Any:
    """Create a landing-site reference frame for a target longitude/latitude.

    The axis convention is inherited verbatim from the legacy implementation
    (origin at the surface point of the target, orientation built from a
    longitude/latitude rotation of the body frame followed by two 90 degree
    spins). Do not reinterpret these axes; the guidance solver owns their
    meaning.
    """
    body_reference_frame = body.reference_frame
    temp_reference_frame = space_center.ReferenceFrame.create_relative(
        body_reference_frame,
        rotation=(0.0, sin(-radians(target_lon / 2)), 0.0, cos(-radians(target_lon / 2))),
    )
    temp_reference_frame = space_center.ReferenceFrame.create_relative(
        temp_reference_frame,
        rotation=(0.0, 0.0, sin(radians(target_lat / 2)), cos(radians(target_lat / 2))),
    )
    if body.bedrock_height(target_lat, target_lon) < 0:
        target_reference_frame_height = body.equatorial_radius
    else:
        target_reference_frame_height = body.equatorial_radius + body.surface_height(
            target_lat, target_lon
        )
    reference_frame = space_center.ReferenceFrame.create_relative(
        temp_reference_frame,
        position=(target_reference_frame_height, 0.0, 0.0),
    )
    temp_reference_frame = space_center.ReferenceFrame.create_relative(
        reference_frame,
        rotation=(0.0, sin(radians(45)), 0.0, cos(radians(45))),
    )
    reference_frame = space_center.ReferenceFrame.create_relative(
        temp_reference_frame,
        rotation=(0.0, 0.0, sin(radians(45)), cos(radians(45))),
    )
    return reference_frame
