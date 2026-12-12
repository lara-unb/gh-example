"""Saídas PWM que geram os pulsos dos servos: simulada ou placa PCA9685."""

import logging
import time
from abc import ABC, abstractmethod

from .config import DriverConfig

logger = logging.getLogger(__name__)


class PWMDriver(ABC):
    """Interface comum das saídas PWM."""

    @abstractmethod
    def set_pulse(self, channel: int, pulse_us: float) -> None:
        """Envia um pulso para um canal.

        Args:
            channel: Canal do servo.
            pulse_us: Largura do pulso, em microssegundos.
        """
        ...

    def close(self) -> None:
        """Libera os recursos da saída. Por padrão não faz nada."""
        pass


class SimulatedDriver(PWMDriver):
    """Saída simulada, que só guarda e registra os pulsos, sem hardware.

    Attributes:
        pulses: Último pulso enviado a cada canal, em microssegundos.
    """

    def __init__(self) -> None:
        """Cria a saída simulada sem nenhum pulso registrado."""
        self.pulses: dict[int, float] = {}

    def set_pulse(self, channel: int, pulse_us: float) -> None:
        """Guarda o pulso do canal e o registra no log em nível DEBUG.

        Args:
            channel: Canal do servo.
            pulse_us: Largura do pulso, em microssegundos.
        """
        self.pulses[channel] = pulse_us
        logger.debug("canal %d -> %.0f us", channel, pulse_us)


class PCA9685Driver(PWMDriver):
    """Saída PWM pela placa PCA9685, ligada no barramento I²C."""

    MODE1 = 0x00
    PRESCALE = 0xFE
    LED0_ON_L = 0x06
    OSCILLATOR_HZ = 25_000_000
    RESOLUTION = 4096

    def __init__(self, bus: int = 1, address: int = 0x40, frequency_hz: float = 50.0) -> None:
        """Abre o barramento I²C e configura a frequência da placa.

        Args:
            bus: Número do barramento I²C.
            address: Endereço I²C da placa.
            frequency_hz: Frequência do PWM, em hertz.
        """
        from smbus2 import SMBus

        self._bus = SMBus(bus)
        self._address = address
        self._period_us = 1_000_000 / frequency_hz
        self._set_frequency(frequency_hz)

    def _write(self, register: int, value: int) -> None:
        """Grava um byte num registrador da placa.

        Args:
            register: Endereço do registrador.
            value: Valor a gravar.
        """
        self._bus.write_byte_data(self._address, register, value)

    def _set_frequency(self, frequency_hz: float) -> None:
        """Ajusta o divisor de clock da placa para a frequência pedida.

        Args:
            frequency_hz: Frequência do PWM, em hertz.
        """
        prescale = round(self.OSCILLATOR_HZ / (self.RESOLUTION * frequency_hz)) - 1
        self._write(self.MODE1, 0x10)
        self._write(self.PRESCALE, prescale)
        self._write(self.MODE1, 0x00)
        time.sleep(0.005)
        self._write(self.MODE1, 0xA0)

    def set_pulse(self, channel: int, pulse_us: float) -> None:
        """Converte o pulso numa contagem de 12 bits e a envia ao canal.

        Args:
            channel: Canal da placa, de 0 a 15.
            pulse_us: Largura do pulso, em microssegundos.
        """
        ticks = round(pulse_us * self.RESOLUTION / self._period_us)
        ticks = max(0, min(self.RESOLUTION - 1, ticks))
        register = self.LED0_ON_L + 4 * channel
        self._bus.write_i2c_block_data(self._address, register, [0, 0, ticks & 0xFF, ticks >> 8])

    def close(self) -> None:
        """Fecha o barramento I²C."""
        self._bus.close()


def create_driver(config: DriverConfig) -> PWMDriver:
    """Cria a saída PWM indicada na configuração.

    Args:
        config: Configuração da saída.

    Returns:
        Saída simulada ou PCA9685.

    Raises:
        ValueError: Se o tipo de saída for desconhecido.
    """
    if config.type == "simulated":
        return SimulatedDriver()
    if config.type == "pca9685":
        return PCA9685Driver(config.i2c_bus, config.address, config.frequency_hz)
    raise ValueError(f"Driver desconhecido: {config.type}")
