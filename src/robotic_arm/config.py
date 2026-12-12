"""Leitura e representação da configuração do braço (arquivo arm.json)."""

import json
from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class DriverConfig:
    """Configuração da saída PWM.

    Attributes:
        type: Tipo de saída: "simulated" ou "pca9685".
        frequency_hz: Frequência do PWM, em hertz.
        i2c_bus: Número do barramento I²C da PCA9685.
        address: Endereço I²C da PCA9685.
    """

    type: str = "simulated"
    frequency_hz: float = 50.0
    i2c_bus: int = 1
    address: int = 0x40


@dataclass(frozen=True)
class LinkConfig:
    """Medidas do braço.

    Attributes:
        base_height_mm: Altura do ombro em relação ao chão, em mm.
        upper_arm_mm: Comprimento do braço, do ombro ao cotovelo, em mm.
        forearm_mm: Comprimento do antebraço, do cotovelo à ponta da garra, em mm.
    """

    base_height_mm: float
    upper_arm_mm: float
    forearm_mm: float


@dataclass(frozen=True)
class JointConfig:
    """Configuração de uma junta e do servo que a move.

    Attributes:
        channel: Canal da PCA9685 em que o servo está ligado.
        min_angle: Menor ângulo permitido, em graus.
        max_angle: Maior ângulo permitido, em graus.
        home: Ângulo na posição inicial, em graus.
        offset: Valor somado ao converter o ângulo da junta no ângulo do servo.
        direction: Sentido da conversão: 1 ou -1.
        actuation_range: Curso total do servo, em graus.
        min_pulse_us: Largura de pulso no ângulo 0, em microssegundos.
        max_pulse_us: Largura de pulso no fim do curso, em microssegundos.
    """

    channel: int
    min_angle: float = 0.0
    max_angle: float = 180.0
    home: float = 90.0
    offset: float = 0.0
    direction: int = 1
    actuation_range: float = 180.0
    min_pulse_us: float = 500.0
    max_pulse_us: float = 2500.0


@dataclass(frozen=True)
class GripperConfig:
    """Ângulos da garra.

    Attributes:
        open_angle: Ângulo do servo com a garra aberta, em graus.
        closed_angle: Ângulo do servo com a garra fechada, em graus.
    """

    open_angle: float
    closed_angle: float


@dataclass(frozen=True)
class MotionConfig:
    """Parâmetros do movimento suave.

    Attributes:
        step_deg: Maior variação de ângulo em cada passo, em graus.
        step_delay_s: Pausa entre passos, em segundos.
    """

    step_deg: float = 2.0
    step_delay_s: float = 0.02


@dataclass(frozen=True)
class ArmConfig:
    """Configuração completa do braço.

    Attributes:
        driver: Configuração da saída PWM.
        links: Medidas do braço.
        joints: Configuração de cada junta, indexada pelo nome.
        gripper: Ângulos da garra.
        motion: Parâmetros do movimento suave.
    """

    driver: DriverConfig
    links: LinkConfig
    joints: dict[str, JointConfig]
    gripper: GripperConfig
    motion: MotionConfig = field(default_factory=MotionConfig)

    @classmethod
    def from_dict(cls, data: dict) -> "ArmConfig":
        """Cria a configuração a partir de um dicionário no formato do arm.json.

        Args:
            data: Conteúdo do arm.json já convertido em dicionário.

        Returns:
            Configuração do braço.
        """
        return cls(
            driver=DriverConfig(**data.get("driver", {})),
            links=LinkConfig(**data["links"]),
            joints={name: JointConfig(**values) for name, values in data["joints"].items()},
            gripper=GripperConfig(**data["gripper"]),
            motion=MotionConfig(**data.get("motion", {})),
        )

    @classmethod
    def load(cls, path: str | Path) -> "ArmConfig":
        """Lê a configuração de um arquivo JSON.

        Args:
            path: Caminho do arquivo.

        Returns:
            Configuração do braço.
        """
        with Path(path).open(encoding="utf-8") as file:
            return cls.from_dict(json.load(file))
