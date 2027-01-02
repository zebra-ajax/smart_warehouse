#!/usr/bin/env python3
"""Servo angles for the 3-servo fork arm (A on the mast, B elbow, C fork tilt).

    python fork_arm.py 320 225                  angles for fork tip D at x=320, z=225
    python fork_arm.py 320 225 --from 200 330   a straight-line move, step by step
    python fork_arm.py 320 225 --loaded         also check the box against the arm
    python fork_arm.py --bench                  carry pose to a box set down on the workbench

Side view, millimetres, robot facing the front rack:
    x = forward from servo A's shaft,  z = up from the floor.

Joint angles, degrees, counter-clockwise positive (up, when facing +x):
    a = segment AB from horizontal
    b = segment BC from the line of AB      (0 = arm straight)
    c = fork CD from the line of BC         (always -(a + b), so the fork stays level)

Needs only the Python standard library.
"""
import argparse
import math
from collections import deque
from dataclasses import dataclass, field, replace


@dataclass(frozen=True)
class Servo:
    """Turns a joint angle into a servo command. Calibrate `centre` on the real arm."""
    centre: float            # joint angle when the servo is at mid travel (1500 us)
    direction: int = 1       # -1 if the servo turns the joint the other way
    travel: float = 180.0    # total travel, degrees
    us_min: int = 500
    us_max: int = 2500

    def command(self, joint):
        """(servo degrees 0..travel, pulse in us), or None if outside the travel."""
        off = wrap(joint - self.centre) * self.direction
        deg = self.travel / 2 + off
        if not -1e-6 <= deg <= self.travel + 1e-6:
            return None
        return deg, self.us_min + deg / self.travel * (self.us_max - self.us_min)


@dataclass(frozen=True)
class Arm:
    # Arm
    ab: float = 160.0
    bc: float = 190.0
    cd: float = 80.0
    a_height: float = 275.0
    elbow: int = 1               # +1 = elbow down (normal), -1 = elbow up (workbench)
    min_bend: float = 8.0        # keep b at least this far from a dead-straight arm
    max_bend: float = 168.0      # nearly folded; BC needs its own plane beside AB
    # A and B are 270 degree servos so the arm can use both elbow positions
    servo_a: Servo = field(default_factory=lambda: Servo(centre=-60.0, travel=270.0))
    servo_b: Servo = field(default_factory=lambda: Servo(centre=35.0, travel=270.0))
    servo_c: Servo = field(default_factory=lambda: Servo(centre=-10.0))
    # Surroundings, x from A. Scaled from Jaxy's diagram; measure the real robot.
    rack_front: float = 250.0    # face of the rack being served
    rack_back: float = -150.0    # face of the rack behind
    rack_height: float = 315.0
    chassis_back: float = -105.0
    chassis_front: float = 200.0
    chassis_top: float = 66.0
    joint_r: float = 12.0        # half size of the joints at B and C
    link_r: float = 8.0          # half width of the links
    # Box on the fork: near face this far in front of C
    box_gap: float = 22.0
    box_h: float = 50.0
    box_under: float = 12.0      # the fork sits this far above the box's feet
    # Extra rectangles (x0, x1, z0, z1) that neither the arm nor a carried box may touch
    blocks: tuple = ()


@dataclass
class Pose:
    a: float
    b: float
    c: float
    B: tuple
    C: tuple
    D: tuple


class ArmError(ValueError):
    """The requested point cannot be reached. The message says why."""


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def inverse(x, z, arm=Arm()):
    """Joint angles that put fork tip D at (x, z) with the fork level."""
    cx, cz = x - arm.cd, z                  # level fork, so C is straight behind D
    dx, dz = cx, cz - arm.a_height
    r2 = dx * dx + dz * dz
    cosb = (r2 - arm.ab ** 2 - arm.bc ** 2) / (2 * arm.ab * arm.bc)
    if cosb > math.cos(math.radians(arm.min_bend)):
        raise ArmError(f"too far: C would be {math.sqrt(r2):.0f} mm from A")
    if cosb < math.cos(math.radians(arm.max_bend)):
        raise ArmError(f"too close: C would be {math.sqrt(r2):.0f} mm from A")
    b = arm.elbow * math.acos(cosb)
    a = math.atan2(dz, dx) - math.atan2(arm.bc * math.sin(b), arm.ab + arm.bc * math.cos(b))
    return forward(wrap(math.degrees(a)), math.degrees(b), arm)


def forward(a, b, arm=Arm()):
    """Positions of B, C and D from the joint angles, fork level."""
    ra, rab = math.radians(a), math.radians(a + b)
    B = (arm.ab * math.cos(ra), arm.a_height + arm.ab * math.sin(ra))
    C = (B[0] + arm.bc * math.cos(rab), B[1] + arm.bc * math.sin(rab))
    return Pose(a, b, wrap(-(a + b)), B, C, (C[0] + arm.cd, C[1]))


def _hits(p, q, pad, x0, x1, z0, z1):
    """Does segment p-q, thickened by pad, touch the rectangle? (slab test)"""
    lo, hi = 0.0, 1.0
    for s, e, mn, mx in ((p[0], q[0], x0 - pad + 1e-6, x1 + pad - 1e-6), (p[1], q[1], z0 - pad + 1e-6, z1 + pad - 1e-6)):
        d = e - s
        if abs(d) < 1e-12:
            if not mn < s < mx:
                return False
            continue
        t0, t1 = sorted(((mn - s) / d, (mx - s) / d))
        lo, hi = max(lo, t0), min(hi, t1)
    return hi - lo > 1e-9


def collisions(p, arm=Arm(), loaded=False):
    """Names of what the arm would touch. Links run beside the mast, so it is not checked."""
    A = (0.0, arm.a_height)
    lr, jr = arm.link_r, arm.joint_r
    shapes = [(A, p.B, lr), (p.B, p.C, lr), (p.B, p.B, jr), (p.C, p.C, jr)]
    far = 1e4
    out = []
    base = (arm.chassis_back, arm.chassis_front, -far, arm.chassis_top)
    if any(_hits(s, e, r, *base) for s, e, r in shapes + [(p.C, p.D, 0.0)]):
        out.append("chassis")
    if any(_hits(s, e, r, arm.rack_front, far, -far, arm.rack_height) for s, e, r in shapes):
        out.append("front rack")       # only the thin fork may enter the rack
    if any(_hits(s, e, r, -far, arm.rack_back, -far, arm.rack_height) for s, e, r in shapes):
        out.append("rear rack")
    if any(min(s[1], e[1]) - r < 0 for s, e, r in shapes):
        out.append("floor")
    if loaded:
        x0 = p.C[0] + arm.box_gap
        if any(_hits(s, e, r, x0, x0 + 100, p.C[1], p.C[1] + arm.box_h) for s, e, r in shapes[:3]):
            out.append("box against arm")
        foot, e = p.C[1] - arm.box_under, 1e-6
        if any(x0 + 100 > b[0] + e and x0 < b[1] - e and foot + arm.box_h > b[2] + e and foot < b[3] - e
               for b in arm.blocks):
            out.append("box against obstacle")
    if any(_hits(s, e, r, *b) for b in arm.blocks for s, e, r in shapes + [(p.C, p.D, 0.0)]):
        out.append("obstacle")
    return out


def at_workbench(arm=Arm(), gap=30.0):
    """The arm with the workbench in front instead of racks. gap = base front to bench face."""
    face = arm.chassis_front + gap
    return replace(arm, rack_front=1e4, rack_back=-1e4, blocks=(
        (face, face + 120, -1e4, 45.0),            # bench, 45 mm high, 120 deep
        (face + 120, 1e4, -1e4, 100.0)))           # field wall behind it


def servo_commands(p, arm=Arm()):
    """{'A': (deg, us), 'B': ..., 'C': ...}; raises ArmError past a servo's travel."""
    out = {}
    for name, servo, ang in (("A", arm.servo_a, p.a), ("B", arm.servo_b, p.b), ("C", arm.servo_c, p.c)):
        cmd = servo.command(ang)
        if cmd is None:
            raise ArmError(f"servo {name} would need to turn past its {servo.travel:.0f} degree travel")
        out[name] = cmd
    return out


def solve(x, z, arm=Arm(), loaded=False, ignore_obstacles=False, elbow=None):
    """The one call the robot needs: (pose, servo commands) for fork tip D at (x, z).

    The elbow is down unless elbow=-1 (up) is asked for; it never changes by itself,
    because going from one to the other is a big swing. Use swing() for that.
    """
    p = inverse(x, z, replace(arm, elbow=elbow or arm.elbow))
    cmds = servo_commands(p, arm)
    if not ignore_obstacles:
        hit = collisions(p, arm, loaded)
        if hit:
            raise ArmError("would hit: " + ", ".join(hit))
    return p, cmds


def line(start, end, arm=Arm(), step=5.0, **kw):
    """Solve every `step` mm along a straight line, so the fork tip moves straight."""
    n = max(1, math.ceil(math.dist(start, end) / step))
    out = []
    for i in range(n + 1):
        x, z = (s + (e - s) * i / n for s, e in zip(start, end))
        try:
            out.append(solve(x, z, arm, **kw))
        except ArmError as err:
            raise ArmError(f"at x={x:.0f}, z={z:.0f}: {err}") from None
    return out


def swing(start, goal, arm=Arm(), loaded=False, grid=4.0):
    """Shortest clear move between two poses, free to straighten the arm and change elbow.

    Searches a grid of A and B angles; the fork stays level throughout.
    Returns [(pose, servo commands), ...] about 2 degrees apart.
    """
    def check(a, b):
        p = forward(wrap(a), b, arm)
        try:
            cmds = servo_commands(p, arm)
        except ArmError:
            return None
        return None if abs(b) > arm.max_bend or collisions(p, arm, loaded) else (p, cmds)

    def clear(u, v):
        n = max(1, math.ceil(max(abs(v[0] - u[0]), abs(v[1] - u[1])) / 2))
        pts = [check(u[0] + (v[0] - u[0]) * i / n, u[1] + (v[1] - u[1]) * i / n) for i in range(1, n + 1)]
        return pts if all(pts) else None

    # Measure A from its servo's centre, so a move never goes round past the end stop
    unroll = lambda a: arm.servo_a.centre + wrap(a - arm.servo_a.centre)
    s, g = (unroll(start.a), start.b), (unroll(goal.a), goal.b)
    for name, q in (("start", s), ("goal", g)):
        if check(*q) is None:
            raise ArmError(f"the {name} pose is not clear")
    at = lambda n: (s[0] + n[0] * grid, s[1] + n[1] * grid)
    seen, queue = {(0, 0): None}, deque([(0, 0)])
    while queue:
        u = queue.popleft()
        if max(abs(at(u)[0] - g[0]), abs(at(u)[1] - g[1])) <= grid and clear(at(u), g):
            chain = []
            while u is not None:
                chain.append(at(u))
                u = seen[u]
            chain = chain[::-1] + [g]
            return [check(*s)] + [p for u, v in zip(chain, chain[1:]) for p in clear(u, v)]
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, -1), (-1, 1)):
            v = (u[0] + d[0], u[1] + d[1])
            if v not in seen and clear(at(u), at(v)):
                seen[v] = u
                queue.append(v)
    raise ArmError("no clear way between these two poses")


CARRY = (160.0, 100.0)       # fork tip while driving: box folded in low over the base


def place_on_bench(arm=Arm(), flip_gap=250.0, gap=30.0, inset=10.0):
    """Two moves for setting a carried box on the workbench.

    1. unfold: still `flip_gap` back from the bench, go from carry (elbow down) to elbow up,
       with the box high enough to pass over the bench edge. Then drive forward to `gap`.
    2. lower: straight down until the box stands on the bench, `inset` mm from its front edge.
    """
    x = arm.chassis_front + gap + inset - arm.box_gap + arm.cd
    z = 45.0 + arm.box_under
    far, near = at_workbench(arm, flip_gap), at_workbench(arm, gap)
    # While unfolding, keep the box at least 40 mm off the floor in front of the robot
    far = replace(far, blocks=far.blocks + ((arm.chassis_front, 1e4, -1e4, 40.0),))
    start = solve(*CARRY, far, loaded=True, elbow=1)[0]
    above = solve(x, z + 40, far, loaded=True, elbow=-1)[0]
    return swing(start, above, far, loaded=True), line((x, z + 40), (x, z), near, elbow=-1, loaded=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Servo angles for the fork arm (mm, x from servo A, z from floor).")
    ap.add_argument("x", type=float, nargs="?")
    ap.add_argument("z", type=float, nargs="?")
    ap.add_argument("--from", dest="start", nargs=2, type=float, metavar=("X", "Z"))
    ap.add_argument("--loaded", action="store_true", help="check a carried box against the arm too")
    ap.add_argument("--bench", action="store_true", help="show the moves that set a box on the workbench")
    ap.add_argument("--elbow", choices=("up", "down"), default="down", help="up is for the workbench")
    ap.add_argument("--ignore-obstacles", action="store_true", help="geometry and servo travel only")
    for n in ("ab", "bc", "cd"):
        ap.add_argument(f"--{n}", type=float, default=getattr(Arm, n))
    o = ap.parse_args(argv)
    arm = Arm(ab=o.ab, bc=o.bc, cd=o.cd)
    if not o.bench and (o.x is None or o.z is None):
        ap.error("give x and z, or --bench")
    kw = dict(loaded=o.loaded, ignore_obstacles=o.ignore_obstacles,
              elbow={"up": -1, "down": 1}[o.elbow])
    try:
        if o.bench:
            unfold, lower = place_on_bench(arm)
            for title, moves in (("Unfold, base 250 mm from the bench", unfold[::6] + unfold[-1:]),
                                 ("Drive to 30 mm from the bench, then lower", lower)):
                print("\n" + title)
                show(moves)
            return 0
        res = line(o.start, (o.x, o.z), arm, **kw) if o.start else [solve(o.x, o.z, arm, **kw)]
    except ArmError as err:
        print(f"Not reachable: {err}")
        return 1
    show(res)
    return 0


def show(res):
    print("    D x     z |  joint a      b      c | servo A      B      C |  us A    B    C")
    for p, s in res:
        print(f"{p.D[0]:7.1f} {p.D[1]:5.1f} | {p.a:8.1f} {p.b:6.1f} {p.c:6.1f} | "
              + " ".join(f"{s[k][0]:6.1f}" for k in "ABC") + "  | "
              + " ".join(f"{s[k][1]:4.0f}" for k in "ABC"))


if __name__ == "__main__":
    raise SystemExit(main())
