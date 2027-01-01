# 3-servo fork arm

Segment lengths and servo angles for the arm that replaces the lift: servo A fixed on the mast,
servo B at the elbow, servo C keeping the fork CD level.

**Result: AB = BC = 195 mm, elbow up, fork CD about 90 mm.**

| File | What it does |
|---|---|
| `fork_arm.py` | Gives the servo angles and pulse widths for any fork tip position. Standard library only |
| `simulate.py` | The length sweep, coverage map and torque check (needs numpy, matplotlib) |
| `tests/` | `python -m pytest` from this folder |
| `results/` | Plots written by `simulate.py` |

```
python fork_arm.py 320 237                     # one position
python fork_arm.py 320 237 --from 220 237      # straight-line move, 5 mm steps
python fork_arm.py 320 237 --loaded            # also check the box against the arm
```
```python
from fork_arm import solve
pose, servo = solve(320, 237)
servo["A"]      # (degrees, pulse width in microseconds)
```

## Coordinates and assumptions
`x` is forward from servo A's shaft, `z` is up from the floor, in mm. Every number is a field of
`Arm` at the top of `fork_arm.py`.

- A is 250 mm up, 150 mm from the rear rack and 250 mm from the front rack.
- The green box applies to the fork tip D. It runs x = 100 to 350 and z = 15 to 365, scaled from the diagram.
- The base is 66 mm high and ends 215 mm in front of A, also scaled from the diagram. **Measure the real one.**
- The links run beside the mast and BC runs in its own plane beside AB, so it can fold past AB.
- Link (35 g) and fork (30 g) masses are estimates. Weigh the printed parts and edit `simulate.py`.

## Why these lengths
- With a 50 mm fork (as drawn), the far bottom corner needs AB + BC of at least 381 mm.
  195 + 195 = 390 reaches 100% of the box and never fully straightens.
- A 50 mm fork can't carry the box: it is 100 mm deep and starts 10 mm inside the rack, and joint C
  (24 mm across here) has to stay outside, so the tip gets only 28 mm under. At 90 mm it gets 68 mm under.
- At 90 mm the same lengths reach 98% (96% with 180 degree servos). The missing pocket is right in front of A, where C would fold onto A.
- Elbow down (as drawn) puts the elbow into the robot base for much of the box. Elbow up avoids that.

## Limits
- With the base ending 215 mm ahead of A, the fork can't get down to the floor. End it at 200 mm or less,
  or notch it where the arm passes.
- When the box is pulled in low and close, it meets link BC if they share a plane (`--loaded`).
  Lift it above about 250 mm before pulling it in, or mount BC beside the box.
- 1 degree of slop in servo A moves the fork tip up to 6 mm.
- Torque figures are static. Move slowly, and calibrate each `Servo.centre` on the built arm.
