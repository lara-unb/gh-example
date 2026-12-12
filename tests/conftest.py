"""Fixtures compartilhadas pelos testes."""

from pathlib import Path

import pytest

from robotic_arm import ArmConfig, RoboticArm
from robotic_arm.drivers import SimulatedDriver

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "arm.json"


@pytest.fixture
def config():
    """Carrega a configuração de config/arm.json.

    Returns:
        Configuração do braço.
    """
    return ArmConfig.load(CONFIG_PATH)


@pytest.fixture
def driver():
    """Cria uma saída PWM simulada.

    Returns:
        Saída simulada.
    """
    return SimulatedDriver()


@pytest.fixture
def arm(config, driver):
    """Cria um braço com saída simulada e sem pausa entre passos.

    Args:
        config: Configuração do braço.
        driver: Saída simulada.

    Returns:
        Braço pronto para os testes.
    """
    return RoboticArm(config, driver=driver, sleep=lambda _: None)
