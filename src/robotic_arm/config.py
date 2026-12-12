import json
from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class DriverConfig:
    type: str = "simulated"
    frequency_hz: float = 50.0
    i2c_bus: int = 1
    address: int = 0x40


@dataclass(frozen=True)
class LinkConfig:
    base_height_mm: float
    upper_arm_mm: float
    forearm_mm: float


@dataclass(frozen=True)
class JointConfig:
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
    open_angle: float
    closed_angle: float


@dataclass(frozen=True)
class MotionConfig:
    step_deg: float = 2.0
    step_delay_s: float = 0.02


@dataclass(frozen=True)
class ArmConfig:
    driver: DriverConfig
    links: LinkConfig
    joints: dict[str, JointConfig]
    gripper: GripperConfig
    motion: MotionConfig = field(default_factory=MotionConfig)

    @classmethod
    def from_dict(cls, data: dict) -> "ArmConfig":
        return cls(
            driver=DriverConfig(**data.get("driver", {})),
            links=LinkConfig(**data["links"]),
            joints={name: JointConfig(**values) for name, values in data["joints"].items()},
            gripper=GripperConfig(**data["gripper"]),
            motion=MotionConfig(**data.get("motion", {})),
        )

    @classmethod
    def load(cls, path: str | Path) -> "ArmConfig":
        with Path(path).open(encoding="utf-8") as file:
            return cls.from_dict(json.load(file))
