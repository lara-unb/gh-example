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
    def __init__(
        self,
        config: ArmConfig,
        driver: PWMDriver | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.config = config
        self.driver = driver or create_driver(config.driver)
        self._sleep = sleep
        self.servos = {name: Servo(name, self.driver, joint) for name, joint in config.joints.items()}

    def __enter__(self) -> "RoboticArm":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def close(self) -> None:
        self.driver.close()

    def home(self) -> None:
        logger.info("Indo para a posição inicial")
        self.move_servos({name: servo.config.home for name, servo in self.servos.items()})

    def move_servos(self, targets: dict[str, float]) -> None:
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
        values = (angles.base, angles.shoulder, angles.elbow)
        self.move_servos(
            {name: self._joint_to_servo(name, value) for name, value in zip(KINEMATIC_JOINTS, values)}
        )

    def move_to(self, point: Point) -> None:
        logger.info("Movendo para (%.0f, %.0f, %.0f) mm", point.x, point.y, point.z)
        self.move_joints(inverse(point, self.config.links))

    def position(self) -> Point:
        angles = JointAngles(*(self._servo_to_joint(name) for name in KINEMATIC_JOINTS))
        return forward(angles, self.config.links)

    def open_gripper(self) -> None:
        logger.info("Abrindo a garra")
        self.move_servos({"gripper": self.config.gripper.open_angle})

    def close_gripper(self) -> None:
        logger.info("Fechando a garra")
        self.move_servos({"gripper": self.config.gripper.closed_angle})

    def _joint_to_servo(self, name: str, angle: float) -> float:
        joint = self.config.joints[name]
        return joint.offset + joint.direction * angle

    def _servo_to_joint(self, name: str) -> float:
        joint = self.config.joints[name]
        servo_angle = self.servos[name].angle
        if servo_angle is None:
            raise RuntimeError(f"{name}: posição desconhecida, chame home() antes")
        return (servo_angle - joint.offset) / joint.direction
