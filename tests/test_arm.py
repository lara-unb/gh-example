import pytest

from robotic_arm import Point, RoboticArm, UnreachableError


def test_home_moves_every_servo(arm, config):
    arm.home()
    for name, servo in arm.servos.items():
        assert servo.angle == config.joints[name].home


def test_move_to_reaches_point(arm):
    arm.home()
    target = Point(120, 120, 60)
    arm.move_to(target)
    position = arm.position()
    assert position.x == pytest.approx(target.x)
    assert position.y == pytest.approx(target.y)
    assert position.z == pytest.approx(target.z)


def test_motion_is_split_in_small_steps(config, driver):
    delays = []
    arm = RoboticArm(config, driver=driver, sleep=delays.append)
    arm.home()
    delays.clear()
    arm.move_servos({"base": 150})
    assert len(delays) == 30


def test_invalid_target_does_not_move_any_servo(arm):
    arm.home()
    before = {name: servo.angle for name, servo in arm.servos.items()}
    with pytest.raises(ValueError):
        arm.move_servos({"base": 120, "gripper": 200})
    assert {name: servo.angle for name, servo in arm.servos.items()} == before


def test_unreachable_point_raises(arm):
    arm.home()
    with pytest.raises(UnreachableError):
        arm.move_to(Point(0, 500, 70))


def test_gripper_open_and_close(arm, config):
    arm.home()
    arm.close_gripper()
    assert arm.servos["gripper"].angle == config.gripper.closed_angle
    arm.open_gripper()
    assert arm.servos["gripper"].angle == config.gripper.open_angle
