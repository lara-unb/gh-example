import math
from dataclasses import dataclass

from .config import LinkConfig


class UnreachableError(ValueError):
    pass


@dataclass(frozen=True)
class Point:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class JointAngles:
    base: float
    shoulder: float
    elbow: float


def forward(angles: JointAngles, links: LinkConfig) -> Point:
    base = math.radians(angles.base)
    shoulder = math.radians(angles.shoulder)
    elbow = math.radians(angles.elbow)
    reach = links.upper_arm_mm * math.cos(shoulder) + links.forearm_mm * math.cos(shoulder + elbow)
    height = links.upper_arm_mm * math.sin(shoulder) + links.forearm_mm * math.sin(shoulder + elbow)
    return Point(reach * math.cos(base), reach * math.sin(base), links.base_height_mm + height)


def inverse(point: Point, links: LinkConfig) -> JointAngles:
    upper, fore = links.upper_arm_mm, links.forearm_mm
    reach = math.hypot(point.x, point.y)
    height = point.z - links.base_height_mm
    cos_elbow = (reach**2 + height**2 - upper**2 - fore**2) / (2 * upper * fore)
    if abs(cos_elbow) > 1 + 1e-9:
        raise UnreachableError(f"Ponto fora do alcance: ({point.x}, {point.y}, {point.z})")
    elbow = -math.acos(max(-1.0, min(1.0, cos_elbow)))
    shoulder = math.atan2(height, reach) - math.atan2(
        fore * math.sin(elbow), upper + fore * math.cos(elbow)
    )
    base = math.atan2(point.y, point.x)
    return JointAngles(math.degrees(base), math.degrees(shoulder), math.degrees(elbow))
