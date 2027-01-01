#!/usr/bin/env python3
"""Find segment lengths AB and BC that let the fork tip cover the green box.

    python simulate.py            prints the tables, writes results/*.png
Needs numpy and matplotlib. The arm maths itself is in fork_arm.py.
"""
import math
from dataclasses import replace
from pathlib import Path

import numpy as np

from fork_arm import Arm, ArmError, collisions, inverse, servo_commands

# Green box for the fork tip D, scaled from the diagram: starts 100 mm in front of A.
X0, X1, Z0, Z1 = 100, 350, 15, 365

# Masses in kg. Links and fork are estimates for PETG/PLA prints: weigh yours.
BOX = 0.100
LINK = 0.035
FORK = 0.030
SERVOS = {                     # mass kg, stall torque kg.cm at about 5 V (supplier figures)
    "DS3225": (0.060, 21.0),
    "MG996R": (0.055, 9.0),
    "MG90S": (0.0134, 1.8),
}
BRACKET = 0.010                # horn and screws at each of B and C


def points(step=5, x0=X0, x1=X1):
    return [(x, z) for x in range(x0, x1 + 1, step) for z in range(Z0, Z1 + 1, step)]


def classify(x, z, arm):
    """(pose or None, set of problems) for one target point."""
    try:
        p = inverse(x, z, arm)
    except ArmError:
        return None, {"reach"}
    bad = set(collisions(p, arm, loaded=True))
    try:
        servo_commands(p, arm)
    except ArmError:
        bad.add("servo travel")
    return p, bad


def coverage(arm, step=5, **kw):
    """Share of the green box, in percent, under stricter and stricter conditions."""
    res = [classify(x, z, arm)[1] for x, z in points(step, **kw)]
    share = lambda bad: 100 * sum(not (r & bad) for r in res) / len(res)
    geo = {"reach", "servo travel"}
    return {"reach": share({"reach"}), "servos": share(geo),
            "robot": share(geo | {"chassis", "floor", "rear rack"}),
            "racks": share(geo | {"chassis", "floor", "rear rack", "front rack"}),
            "loaded": share(geo | {"chassis", "floor", "rear rack", "front rack", "box against arm"})}


def best_centre(angles, travel=180):
    """Servo mid-travel angle that keeps the most of these joint angles in range."""
    ang = np.asarray(angles)
    off = lambda c: np.abs((ang - c + 180) % 360 - 180)
    counts = {c: int((off(c) <= travel / 2).sum()) for c in range(-180, 180)}
    top = max(counts.values())
    good = [c for c, n in counts.items() if n == top]
    return min(good, key=lambda c: off(c).max())


def fit_servos(arm, step=5):
    """Same arm with its three servo centres moved to suit the green box."""
    ps = []
    for x, z in points(step):
        try:
            ps.append(inverse(x, z, arm))
        except ArmError:
            pass
    return replace(arm, **{f"servo_{j}": replace(getattr(arm, f"servo_{j}"),
                                                 centre=float(best_centre([getattr(p, j) for p in ps])))
                           for j in "abc"}), ps


def holding_torque(p, arm, servo_b="MG996R", servo_c="MG90S", box=BOX):
    """Static torque (kg.cm) on servos A, B, C. Box weight taken at the fork tip (worst case)."""
    mid = lambda u, v: (u[0] + v[0]) / 2
    loads = [(LINK, mid((0, 0), p.B), "A"),
             (SERVOS[servo_b][0] + BRACKET, p.B[0], "A"),
             (LINK, mid(p.B, p.C), "AB"),
             (SERVOS[servo_c][0] + BRACKET, p.C[0], "AB"),
             (FORK, mid(p.C, p.D), "ABC"),
             (box, p.D[0], "ABC")]
    pivot = {"A": 0.0, "B": p.B[0], "C": p.C[0]}
    return {j: abs(sum(m * (x - pivot[j]) for m, x, on in loads if j in on)) / 10 for j in "ABC"}


def main():
    out = Path(__file__).parent / "results"
    out.mkdir(exist_ok=True)

    print("1. Equal lengths AB = BC, share of green box the fork tip can reach (%)")
    sizes = range(150, 231, 15)
    print("   CD   " + "".join(f"{s:6d}" for s in sizes))
    for cd in (50, 70, 80, 90, 100):
        print(f"   {cd:3d}  " + "".join(f"{coverage(Arm(ab=s, bc=s, cd=cd), 10)['reach']:6.1f}" for s in sizes))

    print("\n2. Recommended arm, with servo centres fitted")
    for cd in (50, 90):
        for elbow, name in ((-1, "elbow up"), (1, "elbow down")):
            arm, ps = fit_servos(Arm(cd=cd, elbow=elbow))
            print(f"   CD {cd} {name:10s} " + "  ".join(f"{k} {v:5.1f}" for k, v in coverage(arm).items())
                  + "  centres " + "/".join(f"{getattr(arm, 'servo_' + j).centre:.0f}" for j in "abc"))

    print("\n3. If the green box sits 50 mm closer to A (x 50..300)")
    for cd in (50, 90):
        print(f"   CD {cd}: reach {coverage(Arm(cd=cd), x0=50, x1=300)['reach']:.1f} %")

    print("\n4. Worst static torque over every reachable point, 100 g box at the tip (kg.cm)")
    arm = Arm()
    ps = [p for x, z in points() for p in [classify(x, z, arm)[0]] if p]
    for b, c in (("MG996R", "MG90S"), ("MG996R", "MG996R"), ("DS3225", "MG996R")):
        ts = [holding_torque(p, arm, b, c) for p in ps]
        print(f"   B={b} C={c}: " + "  ".join(f"{j} {max(t[j] for t in ts):.2f}" for j in "ABC"))
    print("   stall: " + "  ".join(f"{n} {s[1]}" for n, s in SERVOS.items()))

    print("\n5. Fork tip error for 1 degree of slop in servo A: "
          f"up to {max(math.hypot(p.C[0], p.C[1] - arm.a_height) for p in ps) * math.radians(1):.1f} mm")
    plots(out, arm)


def plots(out, arm):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    L = np.arange(140, 251, 5)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.8), constrained_layout=True)
    for ax, cd in zip(axs, (50, 90)):
        g = [[coverage(Arm(ab=a, bc=b, cd=cd), 25)["reach"] for a in L] for b in L]
        m = ax.pcolormesh(L, L, g, cmap="Blues", vmin=60, vmax=100)
        ax.plot(arm.ab, arm.bc, "o", ms=10, mfc="none", mec="#d1242f", mew=2.5)
        ax.annotate("195 / 195", (arm.ab, arm.bc), xytext=(8, 8), textcoords="offset points",
                    color="#d1242f", weight="bold")
        ax.set(xlabel="AB (mm)", ylabel="BC (mm)", title=f"Fork CD = {cd} mm", aspect="equal")
    fig.colorbar(m, ax=axs, label="Green box reached (%)")
    fig.savefig(out / "length_sweep.png", dpi=150)

    fig, ax = plt.subplots(figsize=(8, 7.2), constrained_layout=True)
    look = (("clear, also with a box on the fork", "#8fd19e"), ("clear without a box; loaded, the box meets link BC", "#f5d76e"),
            ("inside or too close to the front rack", "#9db7dd"), ("hits the robot base or rear rack", "#c9c9c9"),
            ("out of reach", "#3b3b3b"))
    def kind(bad):
        if bad & {"reach", "servo travel"}: return 4
        if bad & {"chassis", "floor", "rear rack"}: return 3
        if "front rack" in bad: return 2
        return 1 if bad else 0
    pts = [(x, z, kind(classify(x, z, arm)[1])) for x, z in points()]
    for i, (lab, col) in enumerate(look):
        s = [(x, z) for x, z, k in pts if k == i]
        if s:
            ax.scatter(*zip(*s), s=17, marker="s", color=col, lw=0, label=f"{lab}: {100 * len(s) / len(pts):.0f}%")
    for r in (Rectangle((-270, 0), 120, 315, fc="none", ec="#1f4fa3", lw=2),
              Rectangle((250, 0), 120, 315, fc="none", ec="#1f4fa3", lw=2),
              Rectangle((arm.chassis_back, 0), arm.chassis_front - arm.chassis_back, arm.chassis_top, fc="#55555522", ec="k"),
              Rectangle((-37, 66), 20, 340, fc="#55555533", ec="k"),
              Rectangle((X0, Z0), X1 - X0, Z1 - Z0, fc="none", ec="#1a9c3e", lw=2)):
        ax.add_patch(r)
    for x, z in ((325, 231), (150, 340), (327, 32)):
        p = inverse(x, z, arm)
        ax.plot(*zip((0, arm.a_height), p.B, p.C, p.D), "-o", color="#d1242f", lw=2.5, ms=7)
    for n, q in zip("BCD", (inverse(325, 231, arm).B, inverse(325, 231, arm).C, inverse(325, 231, arm).D)):
        ax.annotate(n, q, xytext=(6, 8), textcoords="offset points", weight="bold", color="#8c1119")
    ax.annotate("A", (0, arm.a_height), xytext=(-16, -16), textcoords="offset points", weight="bold", color="#8c1119")
    ax.set(aspect="equal", xlim=(-280, 385), ylim=(0, 470), xlabel="x from servo A (mm)", ylabel="height (mm)",
           title="Where the fork tip can go: AB = BC = 195, CD = 90, elbow up")
    ax.legend(loc="upper center", bbox_to_anchor=(.5, -.1), ncol=2, frameon=False, fontsize=9)
    fig.savefig(out / "coverage.png", dpi=150)


if __name__ == "__main__":
    main()
