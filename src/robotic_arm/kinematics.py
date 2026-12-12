"""Cinemática direta e inversa do braço: base, ombro e cotovelo."""

import math
from dataclasses import dataclass

from .config import LinkConfig


class UnreachableError(ValueError):
    """Erro lançado quando o ponto pedido está fora do alcance do braço."""

    pass


@dataclass(frozen=True)
class Point:
    """Ponto no espaço, em milímetros, com origem no centro da base, no chão.

    Attributes:
        x: Distância para a direita.
        y: Distância para a frente.
        z: Altura acima do chão.
    """

    x: float
    y: float
    z: float


@dataclass(frozen=True)
class JointAngles:
    """Ângulos das juntas, em graus, no sistema da cinemática.

    Attributes:
        base: Rotação da base, medida a partir do eixo x.
        shoulder: Inclinação do braço em relação à horizontal.
        elbow: Dobra do antebraço em relação ao braço; negativa com o cotovelo para cima.
    """

    base: float
    shoulder: float
    elbow: float


def forward(angles: JointAngles, links: LinkConfig) -> Point:
    """Calcula a posição da ponta da garra a partir dos ângulos das juntas.

    Args:
        angles: Ângulos das juntas, em graus.
        links: Medidas do braço.

    Returns:
        Posição da ponta da garra, em milímetros.
    """
    base = math.radians(angles.base)
    shoulder = math.radians(angles.shoulder)
    elbow = math.radians(angles.elbow)
    reach = links.upper_arm_mm * math.cos(shoulder) + links.forearm_mm * math.cos(shoulder + elbow)
    height = links.upper_arm_mm * math.sin(shoulder) + links.forearm_mm * math.sin(shoulder + elbow)
    return Point(reach * math.cos(base), reach * math.sin(base), links.base_height_mm + height)


def inverse(point: Point, links: LinkConfig) -> JointAngles:
    """Calcula os ângulos das juntas que levam a ponta da garra até um ponto.

    Usa a solução com o cotovelo para cima.

    Args:
        point: Destino, em milímetros.
        links: Medidas do braço.

    Returns:
        Ângulos das juntas, em graus.

    Raises:
        UnreachableError: Se o ponto estiver fora do alcance do braço.
    """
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
