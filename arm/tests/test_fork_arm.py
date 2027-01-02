import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fork_arm import (CARRY, Arm, ArmError, Servo, at_workbench, collisions, inverse, line, main,
                      place_on_bench, servo_commands, solve)

GREEN = [(x, z) for x in range(100, 351, 5) for z in range(15, 366, 5)]


@pytest.mark.parametrize("arm", [Arm(), Arm(cd=50), Arm(elbow=-1), Arm(ab=200, bc=170)])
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


def test_objective_green_box_missed_only_near_a_and_in_the_far_bottom_corner():
    missed = 0
    for x, z in GREEN:
        try:
            servo_commands(inverse(x, z))
        except ArmError as err:
            missed += 1
            near_a = "too close" in str(err) and x <= 130
            top_left = "servo C" in str(err) and x <= 170 and z >= 320
            assert near_a or top_left or ("too far" in str(err) and x >= 315 and z <= 50)
    assert missed < 0.07 * len(GREEN)


def test_hand_worked_pose():
    # 3-4-5 style check: square arm, AB straight down, BC level
    p = inverse(190 + 80, 275 - 160)
    assert p.a == pytest.approx(-90) and p.b == pytest.approx(90) and p.c == pytest.approx(0)
    assert p.B == pytest.approx((0, 115))


def test_servo_command():
    s = Servo(centre=-90)
    assert s.command(-90) == (90, 1500)
    assert s.command(0) == (180, 2500)
    assert s.command(20) is None
    assert Servo(centre=-90, direction=-1).command(0) == (0, 500)


def test_all_three_rack_levels_then_carry_with_the_elbow_down():
    for level in (135, 225, 315):
        z = level + 12
        for leg in (((315, z), (315, z + 8)), ((315, z + 8), (160, z + 8)), ((160, z + 8), CARRY)):
            assert all(p.b > 0 for p, _ in line(*leg, loaded=True))


def test_workbench_placement_ends_elbow_up_with_the_box_on_the_bench():
    arm = Arm()
    unfold, lower = place_on_bench(arm)
    assert unfold[0][0].D == pytest.approx(CARRY) and unfold[0][0].b > 0
    assert unfold[-1][0].b < 0 and unfold[-1][0].D == pytest.approx(lower[0][0].D)
    end = lower[-1][0]
    assert end.D[1] - arm.box_under == pytest.approx(45)
    assert end.C[0] + arm.box_gap == pytest.approx(arm.chassis_front + 30 + 10)
    for moves in (unfold, lower):
        for (p, c), (q, d) in zip(moves, moves[1:]):
            assert abs(p.a - q.a) < 4.5 and abs(p.b - q.b) < 4.5       # no jumps, never the long way round
        assert all(not collisions(p, at_workbench(arm, 30 if moves is lower else 250), True) for p, _ in moves)


def test_workbench_needs_more_than_180_degrees_at_b():
    unfold, _ = place_on_bench()
    bs = [p.b for p, _ in unfold]
    assert 180 < max(bs) - min(bs) < 270


def test_elbow_never_changes_unasked():
    with pytest.raises(ArmError, match="chassis"):
        solve(298, 57)
    assert solve(298, 57, elbow=-1)[0].b < 0


def test_obstacles_are_caught():
    assert "chassis" in collisions(inverse(200, 30))
    assert "front rack" in collisions(inverse(345, 225))
    bench = at_workbench()
    up = Arm(elbow=-1)
    assert "box against obstacle" in collisions(inverse(298, 50, up), bench, True)
    assert "box against obstacle" not in collisions(inverse(298, 57, up), bench, True)
    with pytest.raises(ArmError, match="too far"):
        solve(500, 100)


def test_line_is_straight_and_dense():
    pts = [p.D for p, _ in line((250, 200), (315, 330), step=5)]
    assert pts[0] == pytest.approx((250, 200)) and pts[-1] == pytest.approx((315, 330))
    assert max(math.dist(u, v) for u, v in zip(pts, pts[1:])) <= 5.0001


def test_command_line(capsys):
    assert main(["315", "237"]) == 0
    assert "us A" in capsys.readouterr().out
    assert main(["600", "237"]) == 1
    assert main(["--bench"]) == 0


def test_torque_hand_check():
    from simulate import holding_torque
    p = inverse(270, 115)          # B at x=0, C at x=190, D at x=270
    t = holding_torque(p, Arm(), "MG996R", "MG90S")
    assert t["C"] == pytest.approx((0.030 * 40 + 0.100 * 80) / 10)
    assert t["B"] == pytest.approx((.035 * 95 + .0234 * 190 + .03 * 230 + .1 * 270) / 10)
    assert t["A"] == pytest.approx(t["B"])
