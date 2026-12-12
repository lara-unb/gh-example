"""Testes da conversão de ângulo em pulso e dos limites do servo."""

import pytest

from robotic_arm.config import JointConfig
from robotic_arm.servo import Servo


@pytest.mark.parametrize("angle, pulse", [(0, 500), (90, 1500), (180, 2500)])
def test_angle_to_pulse(driver, angle, pulse):
    """Confere a largura de pulso nos ângulos 0, 90 e 180.

    Args:
        driver: Saída simulada.
        angle: Ângulo testado, em graus.
        pulse: Pulso esperado, em microssegundos.
    """
    servo = Servo("base", driver, JointConfig(channel=0))
    assert servo.angle_to_pulse(angle) == pytest.approx(pulse)


def test_move_sends_pulse_to_channel(driver):
    """Confere que mover o servo envia o pulso ao canal certo e guarda o ângulo.

    Args:
        driver: Saída simulada.
    """
    servo = Servo("elbow", driver, JointConfig(channel=2))
    servo.move(45)
    assert driver.pulses[2] == pytest.approx(1000)
    assert servo.angle == 45


def test_move_outside_limits_raises(driver):
    """Confere que um ângulo fora do limite gera erro e não envia pulso.

    Args:
        driver: Saída simulada.
    """
    servo = Servo("gripper", driver, JointConfig(channel=3, min_angle=30, max_angle=120))
    with pytest.raises(ValueError):
        servo.move(150)
    assert 3 not in driver.pulses
