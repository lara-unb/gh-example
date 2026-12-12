from .config import JointConfig
from .drivers import PWMDriver


class Servo:
    def __init__(self, name: str, driver: PWMDriver, config: JointConfig) -> None:
        self.name = name
        self.config = config
        self._driver = driver
        self.angle: float | None = None

    def angle_to_pulse(self, angle: float) -> float:
        span = self.config.max_pulse_us - self.config.min_pulse_us
        return self.config.min_pulse_us + span * angle / self.config.actuation_range

    def validate(self, angle: float) -> None:
        if not self.config.min_angle <= angle <= self.config.max_angle:
            raise ValueError(
                f"{self.name}: {angle:.1f} graus fora do limite "
                f"[{self.config.min_angle}, {self.config.max_angle}]"
            )

    def move(self, angle: float) -> None:
        self.validate(angle)
        self._driver.set_pulse(self.config.channel, self.angle_to_pulse(angle))
        self.angle = angle
