from pathlib import Path

import pytest

from robotic_arm import ArmConfig, RoboticArm
from robotic_arm.drivers import SimulatedDriver

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "arm.json"


@pytest.fixture
def config():
    return ArmConfig.load(CONFIG_PATH)


@pytest.fixture
def driver():
    return SimulatedDriver()


@pytest.fixture
def arm(config, driver):
    return RoboticArm(config, driver=driver, sleep=lambda _: None)
