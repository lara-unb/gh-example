"""Servo de uma junta: valida o ângulo e o converte em largura de pulso."""

from .config import JointConfig
from .drivers import PWMDriver


class Servo:
    """Servo ligado a um canal da saída PWM.

    Attributes:
        name: Nome da junta.
        config: Configuração da junta.
        angle: Último ângulo enviado, em graus, ou None se o servo ainda não se moveu.
    """

    def __init__(self, name: str, driver: PWMDriver, config: JointConfig) -> None:
        """Cria o servo, ainda sem posição conhecida.

        Args:
            name: Nome da junta.
            driver: Saída PWM em que o servo está ligado.
            config: Configuração da junta.
        """
        self.name = name
        self.config = config
        self._driver = driver
        self.angle: float | None = None

    def angle_to_pulse(self, angle: float) -> float:
        """Converte um ângulo na largura de pulso correspondente.

        Args:
            angle: Ângulo, em graus.

        Returns:
            Largura do pulso, em microssegundos.
        """
        span = self.config.max_pulse_us - self.config.min_pulse_us
        return self.config.min_pulse_us + span * angle / self.config.actuation_range

    def validate(self, angle: float) -> None:
        """Confere se o ângulo está dentro dos limites da junta.

        Args:
            angle: Ângulo, em graus.

        Raises:
            ValueError: Se o ângulo estiver fora dos limites.
        """
        if not self.config.min_angle <= angle <= self.config.max_angle:
            raise ValueError(
                f"{self.name}: {angle:.1f} graus fora do limite "
                f"[{self.config.min_angle}, {self.config.max_angle}]"
            )

    def move(self, angle: float) -> None:
        """Valida o ângulo, envia o pulso e guarda a nova posição.

        Args:
            angle: Ângulo de destino, em graus.

        Raises:
            ValueError: Se o ângulo estiver fora dos limites.
        """
        self.validate(angle)
        self._driver.set_pulse(self.config.channel, self.angle_to_pulse(angle))
        self.angle = angle
