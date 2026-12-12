"""Controle de alto nível do braço robótico.

Converte pontos em ângulos de servo, move as juntas em passos pequenos e
abre ou fecha a garra.
"""

import logging
import math
import time
from collections.abc import Callable

from .config import ArmConfig
from .drivers import PWMDriver, create_driver
from .kinematics import JointAngles, Point, forward, inverse
from .servo import Servo

logger = logging.getLogger(__name__)

KINEMATIC_JOINTS = ("base", "shoulder", "elbow")


class RoboticArm:
    """Braço robótico de 4 servos: base, ombro, cotovelo e garra.

    Attributes:
        config: Configuração do braço.
        driver: Saída PWM usada para mover os servos.
        servos: Servos do braço, indexados pelo nome da junta.
    """

    def __init__(
        self,
        config: ArmConfig,
        driver: PWMDriver | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        """Cria o braço e um servo para cada junta da configuração.

        Args:
            config: Configuração do braço.
            driver: Saída PWM. Se None, é criada a partir da configuração.
            sleep: Função chamada para a pausa entre passos.
        """
        self.config = config
        self.driver = driver or create_driver(config.driver)
        self._sleep = sleep
        self.servos = {name: Servo(name, self.driver, joint) for name, joint in config.joints.items()}

    def __enter__(self) -> "RoboticArm":
        """Permite usar o braço num bloco with.

        Returns:
            O próprio braço.
        """
        return self

    def __exit__(self, *_) -> None:
        """Libera a saída PWM ao sair do bloco with."""
        self.close()

    def close(self) -> None:
        """Libera a saída PWM."""
        self.driver.close()

    def home(self) -> None:
        """Leva todos os servos ao ângulo inicial definido na configuração."""
        logger.info("Indo para a posição inicial")
        self.move_servos({name: servo.config.home for name, servo in self.servos.items()})

    def move_servos(self, targets: dict[str, float]) -> None:
        """Move os servos até os ângulos pedidos, em passos de no máximo step_deg graus.

        Valida todos os ângulos antes de mover, e todas as juntas chegam ao
        destino ao mesmo tempo. Servo sem posição conhecida vai direto ao
        ângulo final.

        Args:
            targets: Ângulo de destino de cada servo, em graus, indexado pelo nome.

        Raises:
            ValueError: Se algum ângulo estiver fora dos limites do servo.
        """
        for name, angle in targets.items():
            self.servos[name].validate(angle)

        starts = {
            name: target if self.servos[name].angle is None else self.servos[name].angle
            for name, target in targets.items()
        }
        distance = max(abs(targets[name] - starts[name]) for name in targets)
        steps = max(1, math.ceil(distance / self.config.motion.step_deg))

        for step in range(1, steps + 1):
            fraction = step / steps
            for name, target in targets.items():
                self.servos[name].move(starts[name] + (target - starts[name]) * fraction)
            self._sleep(self.config.motion.step_delay_s)

    def move_joints(self, angles: JointAngles) -> None:
        """Move base, ombro e cotovelo para os ângulos de junta indicados.

        Args:
            angles: Ângulos das juntas, em graus, no sistema da cinemática.

        Raises:
            ValueError: Se algum ângulo convertido ficar fora dos limites do servo.
        """
        values = (angles.base, angles.shoulder, angles.elbow)
        self.move_servos(
            {name: self._joint_to_servo(name, value) for name, value in zip(KINEMATIC_JOINTS, values)}
        )

    def move_to(self, point: Point) -> None:
        """Leva a ponta da garra até um ponto no espaço.

        Args:
            point: Destino, em milímetros.

        Raises:
            UnreachableError: Se o ponto estiver fora do alcance do braço.
            ValueError: Se o ponto exigir um ângulo fora dos limites de algum servo.
        """
        logger.info("Movendo para (%.0f, %.0f, %.0f) mm", point.x, point.y, point.z)
        self.move_joints(inverse(point, self.config.links))

    def position(self) -> Point:
        """Calcula a posição atual da ponta da garra pelos ângulos dos servos.

        Returns:
            Posição atual, em milímetros.

        Raises:
            RuntimeError: Se base, ombro ou cotovelo ainda não tiverem se movido.
        """
        angles = JointAngles(*(self._servo_to_joint(name) for name in KINEMATIC_JOINTS))
        return forward(angles, self.config.links)

    def open_gripper(self) -> None:
        """Abre a garra no ângulo de abertura da configuração."""
        logger.info("Abrindo a garra")
        self.move_servos({"gripper": self.config.gripper.open_angle})

    def close_gripper(self) -> None:
        """Fecha a garra no ângulo de fechamento da configuração."""
        logger.info("Fechando a garra")
        self.move_servos({"gripper": self.config.gripper.closed_angle})

    def _joint_to_servo(self, name: str, angle: float) -> float:
        """Converte o ângulo de uma junta no ângulo do servo correspondente.

        Args:
            name: Nome da junta.
            angle: Ângulo da junta, em graus.

        Returns:
            Ângulo do servo, em graus.
        """
        joint = self.config.joints[name]
        return joint.offset + joint.direction * angle

    def _servo_to_joint(self, name: str) -> float:
        """Converte o ângulo atual de um servo no ângulo da junta.

        Args:
            name: Nome da junta.

        Returns:
            Ângulo da junta, em graus.

        Raises:
            RuntimeError: Se o servo ainda não tiver se movido.
        """
        joint = self.config.joints[name]
        servo_angle = self.servos[name].angle
        if servo_angle is None:
            raise RuntimeError(f"{name}: posição desconhecida, chame home() antes")
        return (servo_angle - joint.offset) / joint.direction
