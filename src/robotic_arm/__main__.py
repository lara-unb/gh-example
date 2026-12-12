"""Linha de comando do braço robótico.

Oferece os comandos demo, home, move e gripper, lendo a configuração do
arquivo JSON indicado e registrando cada movimento no log.
"""

import argparse
import logging
import sys

from .arm import RoboticArm
from .config import ArmConfig
from .kinematics import Point, UnreachableError

PICK = Point(120, 120, 20)
PLACE = Point(-120, 120, 20)
SAFE_HEIGHT = 80


def above(point: Point) -> Point:
    """Devolve o ponto na mesma posição horizontal, na altura segura.

    Args:
        point: Ponto de referência.

    Returns:
        Ponto com os mesmos x e y e z igual a SAFE_HEIGHT.
    """
    return Point(point.x, point.y, SAFE_HEIGHT)


def run_demo(arm: RoboticArm) -> None:
    """Executa a demonstração: pega um objeto em PICK e solta em PLACE.

    Args:
        arm: Braço que executa os movimentos.
    """
    arm.home()
    arm.open_gripper()
    arm.move_to(above(PICK))
    arm.move_to(PICK)
    arm.close_gripper()
    arm.move_to(above(PICK))
    arm.move_to(above(PLACE))
    arm.move_to(PLACE)
    arm.open_gripper()
    arm.move_to(above(PLACE))
    arm.home()


def build_parser() -> argparse.ArgumentParser:
    """Monta o leitor de argumentos com as opções e os comandos aceitos.

    Returns:
        Leitor de argumentos pronto para uso.
    """
    parser = argparse.ArgumentParser(prog="robotic-arm", description="Controle do braço robótico")
    parser.add_argument("-c", "--config", default="config/arm.json", help="arquivo de configuração")
    parser.add_argument("-v", "--verbose", action="store_true", help="mostra os pulsos enviados")
    commands = parser.add_subparsers(dest="command", required=True)

    commands.add_parser("demo", help="pega um objeto e coloca em outro lugar")
    commands.add_parser("home", help="vai para a posição inicial")

    move = commands.add_parser("move", help="move a ponta da garra até um ponto (mm)")
    for axis in ("x", "y", "z"):
        move.add_argument(axis, type=float)

    gripper = commands.add_parser("gripper", help="abre ou fecha a garra")
    gripper.add_argument("action", choices=("open", "close"))

    return parser


def main(argv: list[str] | None = None) -> int:
    """Lê os argumentos, carrega a configuração e executa o comando pedido.

    Args:
        argv: Argumentos da linha de comando. Se None, usa os de sys.argv.

    Returns:
        0 em caso de sucesso, ou 1 se o ponto ou o ângulo pedido for inválido.
    """
    args = build_parser().parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        datefmt="%H:%M:%S",
    )

    config = ArmConfig.load(args.config)
    try:
        with RoboticArm(config) as arm:
            if args.command == "demo":
                run_demo(arm)
            elif args.command == "home":
                arm.home()
            elif args.command == "move":
                arm.home()
                arm.move_to(Point(args.x, args.y, args.z))
            elif args.command == "gripper":
                arm.home()
                arm.open_gripper() if args.action == "open" else arm.close_gripper()
            if arm.servos["base"].angle is not None:
                position = arm.position()
                logging.info("Posição final: (%.1f, %.1f, %.1f) mm", position.x, position.y, position.z)
    except (UnreachableError, ValueError) as error:
        logging.error("%s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
