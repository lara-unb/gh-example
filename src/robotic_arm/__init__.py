"""Pacote de controle de um braço robótico de 4 servos.

Reúne a classe principal do braço, a leitura da configuração e os tipos
usados na cinemática, para que possam ser importados direto do pacote.
"""

from .arm import RoboticArm
from .config import ArmConfig
from .kinematics import JointAngles, Point, UnreachableError

__all__ = ["ArmConfig", "JointAngles", "Point", "RoboticArm", "UnreachableError"]
__version__ = "0.1.0"
