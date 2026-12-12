"""Testes do braço: posição inicial, movimento, limites e garra."""

import pytest

from robotic_arm import Point, RoboticArm, UnreachableError


def test_home_moves_every_servo(arm, config):
    """Confere que home leva cada servo ao seu ângulo inicial.

    Args:
        arm: Braço com saída simulada.
        config: Configuração do braço.
    """
    arm.home()
    for name, servo in arm.servos.items():
        assert servo.angle == config.joints[name].home


def test_move_to_reaches_point(arm):
    """Confere que move_to leva a ponta da garra ao ponto pedido.

    Args:
        arm: Braço com saída simulada.
    """
    arm.home()
    target = Point(120, 120, 60)
    arm.move_to(target)
    position = arm.position()
    assert position.x == pytest.approx(target.x)
    assert position.y == pytest.approx(target.y)
    assert position.z == pytest.approx(target.z)


def test_motion_is_split_in_small_steps(config, driver):
    """Confere que um giro de 60 graus é feito em 30 passos de 2 graus.

    Args:
        config: Configuração do braço.
        driver: Saída simulada.
    """
    delays = []
    arm = RoboticArm(config, driver=driver, sleep=delays.append)
    arm.home()
    delays.clear()
    arm.move_servos({"base": 150})
    assert len(delays) == 30


def test_invalid_target_does_not_move_any_servo(arm):
    """Confere que um ângulo inválido impede o movimento de todos os servos.

    Args:
        arm: Braço com saída simulada.
    """
    arm.home()
    before = {name: servo.angle for name, servo in arm.servos.items()}
    with pytest.raises(ValueError):
        arm.move_servos({"base": 120, "gripper": 200})
    assert {name: servo.angle for name, servo in arm.servos.items()} == before


def test_unreachable_point_raises(arm):
    """Confere que um ponto fora do alcance gera UnreachableError.

    Args:
        arm: Braço com saída simulada.
    """
    arm.home()
    with pytest.raises(UnreachableError):
        arm.move_to(Point(0, 500, 70))


def test_gripper_open_and_close(arm, config):
    """Confere os ângulos da garra fechada e aberta.

    Args:
        arm: Braço com saída simulada.
        config: Configuração do braço.
    """
    arm.home()
    arm.close_gripper()
    assert arm.servos["gripper"].angle == config.gripper.closed_angle
    arm.open_gripper()
    assert arm.servos["gripper"].angle == config.gripper.open_angle
