"""Testes da cinemática direta e inversa."""

import pytest

from robotic_arm.kinematics import JointAngles, Point, UnreachableError, forward, inverse


def test_forward_home_pose(config):
    """Confere a posição da ponta da garra na pose inicial.

    Args:
        config: Configuração do braço.
    """
    point = forward(JointAngles(90, 90, -90), config.links)
    assert point.x == pytest.approx(0, abs=1e-9)
    assert point.y == pytest.approx(145)
    assert point.z == pytest.approx(175)


@pytest.mark.parametrize(
    "angles",
    [JointAngles(45, 40, -90), JointAngles(135, 60, -100), JointAngles(90, 30, -45)],
)
def test_inverse_undoes_forward(config, angles):
    """Confere que a inversa devolve os ângulos que geraram o ponto.

    Args:
        config: Configuração do braço.
        angles: Ângulos de partida.
    """
    result = inverse(forward(angles, config.links), config.links)
    assert result.base == pytest.approx(angles.base)
    assert result.shoulder == pytest.approx(angles.shoulder)
    assert result.elbow == pytest.approx(angles.elbow)


def test_unreachable_point_raises(config):
    """Confere que um ponto fora do alcance gera UnreachableError.

    Args:
        config: Configuração do braço.
    """
    with pytest.raises(UnreachableError):
        inverse(Point(0, 400, 70), config.links)
