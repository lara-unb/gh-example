import logging
import time
from abc import ABC, abstractmethod

from .config import DriverConfig

logger = logging.getLogger(__name__)


class PWMDriver(ABC):
    @abstractmethod
    def set_pulse(self, channel: int, pulse_us: float) -> None: ...

    def close(self) -> None:
        pass


class SimulatedDriver(PWMDriver):
    def __init__(self) -> None:
        self.pulses: dict[int, float] = {}

    def set_pulse(self, channel: int, pulse_us: float) -> None:
        self.pulses[channel] = pulse_us
        logger.debug("canal %d -> %.0f us", channel, pulse_us)


class PCA9685Driver(PWMDriver):
    MODE1 = 0x00
    PRESCALE = 0xFE
    LED0_ON_L = 0x06
    OSCILLATOR_HZ = 25_000_000
    RESOLUTION = 4096

    def __init__(self, bus: int = 1, address: int = 0x40, frequency_hz: float = 50.0) -> None:
        from smbus2 import SMBus

        self._bus = SMBus(bus)
        self._address = address
        self._period_us = 1_000_000 / frequency_hz
        self._set_frequency(frequency_hz)

    def _write(self, register: int, value: int) -> None:
        self._bus.write_byte_data(self._address, register, value)

    def _set_frequency(self, frequency_hz: float) -> None:
        prescale = round(self.OSCILLATOR_HZ / (self.RESOLUTION * frequency_hz)) - 1
        self._write(self.MODE1, 0x10)
        self._write(self.PRESCALE, prescale)
        self._write(self.MODE1, 0x00)
        time.sleep(0.005)
        self._write(self.MODE1, 0xA0)

    def set_pulse(self, channel: int, pulse_us: float) -> None:
        ticks = round(pulse_us * self.RESOLUTION / self._period_us)
        ticks = max(0, min(self.RESOLUTION - 1, ticks))
        register = self.LED0_ON_L + 4 * channel
        self._bus.write_i2c_block_data(self._address, register, [0, 0, ticks & 0xFF, ticks >> 8])

    def close(self) -> None:
        self._bus.close()


def create_driver(config: DriverConfig) -> PWMDriver:
    if config.type == "simulated":
        return SimulatedDriver()
    if config.type == "pca9685":
        return PCA9685Driver(config.i2c_bus, config.address, config.frequency_hz)
    raise ValueError(f"Driver desconhecido: {config.type}")
