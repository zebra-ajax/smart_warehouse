import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fork_arm import Arm, ArmError, Servo, collisions, inverse, line, main, servo_commands, solve

GREEN = [(x, z) for x in range(100, 351, 5) for z in range(15, 366, 5)]


@pytest.mark.parametrize("arm", [Arm(), Arm(cd=50), Arm(elbow=1), Arm(ab=200, bc=170)])
def test_segments_keep_their_length_and_fork_lands_level_on_target(arm):
    n = 0
    for x, z in GREEN:
        try:
            p = inverse(x, z, arm)
        except ArmError:
            continue
        n += 1
        assert math.dist((0, arm.a_height), p.B) == pytest.approx(arm.ab)
        assert math.dist(p.B, p.C) == pytest.approx(arm.bc)
        assert p.D == pytest.approx((x, z), abs=1e-6)
        assert p.C[1] == pytest.approx(p.D[1])
        assert (p.a + p.b + p.c) % 360 == pytest.approx(0, abs=1e-6) or (p.a + p.b + p.c) % 360 == pytest.approx(360)
    assert n > 0.9 * len(GREEN)


def test_objective_whole_green_box_with_the_fork_as_drawn():
    arm = Arm(cd=50)
    for x, z in GREEN:
        servo_commands(inverse(x, z, arm), arm)


def test_objective_recommended_fork_misses_only_the_pocket_near_a():
    for x, z in GREEN:
        try:
            inverse(x, z)
        except ArmError as err:
            assert "too close" in str(err) and x <= 150 and 190 <= z <= 310


def test_hand_worked_pose():
    # C = A + (195, -195): square arm, AB level, BC straight down
    p = inverse(195 + 90, 55)
    assert p.a == pytest.approx(0) and p.b == pytest.approx(-90) and p.c == pytest.approx(90)
    assert p.B == pytest.approx((195, 250))


def test_servo_command():
    s = Servo(centre=-90)
    assert s.command(-90) == (90, 1500)
    assert s.command(0) == (180, 2500)
    assert s.command(20) is None
    assert Servo(centre=-90, direction=-1).command(0) == (0, 500)


def test_all_three_rack_levels_reachable_and_loaded_pull_back():
    for level in (135, 225, 315):
        line((327, level + 12), (225, level + 12), loaded=True)


def test_obstacles_are_caught():
    assert "chassis" in collisions(inverse(200, 30))
    assert "front rack" in collisions(inverse(350, 225))
    assert "chassis" in collisions(inverse(327, 100, Arm(elbow=1)), Arm(elbow=1))
    with pytest.raises(ArmError, match="too far"):
        solve(500, 100)


def test_line_is_straight_and_dense():
    pts = [p.D for p, _ in line((250, 200), (320, 330), step=5)]
    assert pts[0] == pytest.approx((250, 200)) and pts[-1] == pytest.approx((320, 330))
    assert max(math.dist(u, v) for u, v in zip(pts, pts[1:])) <= 5.0001


def test_command_line(capsys):
    assert main(["320", "237"]) == 0
    assert "us A" in capsys.readouterr().out
    assert main(["600", "237"]) == 1


def test_torque_hand_check():
    pytest.importorskip("numpy")
    from simulate import holding_torque
    p = inverse(285, 55)           # B at x=195, C at x=195, D at x=285
    t = holding_torque(p, Arm(), "MG996R", "MG90S")
    assert t["C"] == pytest.approx((0.030 * 45 + 0.100 * 90) / 10)
    assert t["B"] == pytest.approx(t["C"])
    assert t["A"] == pytest.approx((.035 * 97.5 + .065 * 195 + .035 * 195 + .0234 * 195 + .03 * 240 + .1 * 285) / 10)
