# 3-servo fork arm

Servo angles for the arm that replaces the lift: servo A fixed on the mast, servo B at the
elbow, servo C keeping the fork CD level.

**Design: AB 160, BC 190, CD 80 mm, servo A 275 mm up, base front 200 mm ahead of A.
The elbow stays down for everything except the workbench, where it bends up.
B is a 270 degree servo.**

| File | What it does |
|---|---|
| `fork_arm.py` | Servo angles and pulse widths for any fork tip position, and the workbench move. Standard library only |
| `simulate.py` | Coverage, working positions and torque (needs matplotlib) |
| `tests/` | `python -m pytest` from this folder |
| `results/` | Output of `simulate.py` |

```
python fork_arm.py 315 237                     # one position, elbow down
python fork_arm.py 160 245 --from 315 245 --loaded   # straight-line move with a box
python fork_arm.py --bench                     # carry pose to a box set down on the workbench
```
```python
from fork_arm import solve, place_on_bench
pose, servo = solve(315, 237)
servo["A"]                          # (degrees, pulse width in microseconds)
unfold, lower = place_on_bench()    # drive forward between the two
```

## Coordinates and assumptions
`x` is forward from servo A's shaft, `z` is up from the floor, in mm. Every number is a field of
`Arm` in `fork_arm.py`.

- A is 150 mm from the rear rack and 250 mm from the front rack.
- The green box applies to the fork tip D: x = 100 to 350, z = 15 to 365, scaled from the sketch.
- The base is 66 mm high, scaled from the sketch. **Measure the real one**, with the electronics on it.
- The fork slides in 12 mm above the surface the box stands on.
- The links run beside the mast and BC runs in its own plane beside AB.
- Link (35 g) and fork (30 g) masses are estimates.

## Working positions
1. **Pick from a rack:** elbow down. Drive so the box is in front, fork in 12 mm above the level, lift 8 mm,
   pull back to x = 160, lower to the carry position (160, 100).
2. **Place on the workbench:** stop about 250 mm back, unfold (the arm straightens and goes elbow up),
   drive forward until the base is 30 to 80 mm from the bench, lower straight down.

The elbow never changes by itself: `solve` and `line` stay elbow down unless given `elbow=-1`.

## Limits
- Elbow down, the fork tip can't go below about 80 mm because joint C would hit the base.
  Floor-level placement needs elbow up too (x = 311 to 318 at z = 32).
- With CD 80 the fork tip gets only 55 mm under the 100 mm deep box, 5 mm past its middle, so the box is easy
  to tip. CD 90 gives 65 mm, and the rack and workbench moves stay clear with the carry point at x = 170.
- Carry to workbench swings B through 187 degrees, so a 180 degree servo can't do it. Use a positional
  270 degree servo; most "360 degree" hobby servos are continuous rotation and can't hold an angle.
- Servo centres (A -60, B 35, C -10 degrees of joint angle at 1500 us) must be set when the horns are fitted.
- The planner knows the base, racks, floor, bench and field wall, not boxes already on the bench.
- Torque figures are static. Test without a box first, and slowly.
