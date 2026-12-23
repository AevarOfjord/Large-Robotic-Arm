# Large Robotic Arm

A 3D-printed robotic arm built around a Bambu Lab A1, five 17HS4401 NEMA 17 steppers and a 12 V supply.

**Status:** the shoulder joint is designed and ready for a test print. Nothing has been printed yet. The rest of the arm is a layout only.

![Shoulder joint](docs/shoulder.png)

## The plan

Five motors give five joints: base turn, shoulder, elbow, wrist tilt and wrist roll. The gripper needs a small hobby servo.

![Arm layout](docs/arm-layout.png)

Estimated payload with the arm straight out and level, the worst case:

| Reach from shoulder | Payload | Limited by |
|---|---|---|
| 450 mm | 610 g | wrist |
| 500 mm | 570 g | shoulder |
| **550 mm (working target)** | **390 g** | shoulder |
| 600 mm | 230 g | shoulder |
| 650 mm | 90 g | shoulder |

These come from `cad/sizing.py`. They assume each motor gives 0.25 Nm while turning slowly on 12 V (it holds 0.42 Nm at standstill), and that the gears are 85% efficient. The shoulder test below replaces both guesses with a measurement.

## Why plain gears

In [How To Mechatronics' tests](https://howtomechatronics.com/how-it-works/what-is-the-best-3d-printed-drive-for-your-next-robotic-project/) a printed cycloidal drive wore out after about 2 hours, while printed planetary gears kept running and reached about 90% efficiency. The shoulder uses ordinary spur gears instead of planetary ones because the 182 mm final gear keeps tooth loads low and hides most of the play. Designed play is 0.2° at the joint, about 2 mm at 550 mm reach. Print error will add to that.

## Build the shoulder test

### 1. Print the fit coupon first

Print `stl/fit_coupon.stl` and try your parts in it. A 608 bearing should press in by hand, an M4 nut should drop into the hexagon, and the motor shaft should slide into the D-shaped hole. If something is off, change `B_FIT`, `NUT4` or the 5.15 mm bore in `cad/shoulder.py` and rerun it.

Check that the motor shaft has a flat side and sticks out at least 22 mm from the motor face.

### 2. Print the parts

0.2 mm layers, 0.4 mm nozzle, no supports, files already the right way up.

| File | Qty | Material | Walls | Infill |
|---|---|---|---|---|
| motor_pinion, mid_gear | 1 each | PETG | 6 | 100% |
| output_gear | 1 | PETG or PLA | 5 | 30% |
| plate_a (holds the motor) | 1 | PETG, the motor runs hot enough to soften PLA | 4 | 30% |
| plate_b, base, test_lever | 1 each | PETG or PLA | 4 | 30% |
| brace_x2 | 2 | PETG or PLA | 4 | 30% |
| spacer_a, spacer_mid, spacer_b | 1 each | PETG or PLA | 4 | 100% |

### 3. Hardware

| Item | Qty | Where |
|---|---|---|
| 608 bearing (8x22x7) | 4 | 2 in the plates, 2 in the output gear and lever |
| M8x100 bolt, nut, 2 washers | 1 | shoulder axis |
| M8x90 bolt, lock nut, 1 washer | 1 | middle gear |
| M4x35 bolt | 6 | output gear to lever |
| M4x25 bolt | 14 | 8 braces, 6 base |
| M4 nut | 20 | all M4 bolts |
| M3x6 cap screw | 4 | motor |
| M3x8 cap screw and nut | 1 | motor pinion |
| M5 screws or clamps | 4 | base to bench |

### 4. Assemble

1. Press bearings into both plates, the output gear and the wide end of the lever.
2. Bolt the output gear to the lever with the M4x35 bolts, with `spacer_mid` between their bearings.
3. Bolt the motor to plate A, with the motor on the side with the square pocket.
4. Slide the pinion onto the shaft from the inside, gear end first. Tighten its M3x8 against the flat.
5. Lay plate A motor side down. Put the M8 washer on its lower bearing and `spacer_a` over the upper hole.
6. Lower the middle gear and the output gear in together so the teeth engage. Add `spacer_b`.
7. Add the braces, then plate B, then both M8 bolts. The middle gear's bolt turns with the gear.
8. Bolt on the base and turn the big gear by hand. It should move smoothly. Then grease the teeth.

### 5. Test

Clamp the base down. The lever has holes 100 mm and 180 mm from the axis. Hang weights from the 180 mm hole with the lever level.

| Weight at 180 mm | Torque at the shoulder |
|---|---|
| 1 kg | 1.8 Nm |
| 3 kg | 5.3 Nm |
| 4.2 kg | 7.4 Nm, what the 550 mm arm needs |

Record the most it lifts slowly without skipping steps, and the play at the lever tip.

**Safety.** The joint falls when motor power goes off, because these gears turn backwards easily. Support the weight before you cut power and keep hands out of the gears. Cover the supply's mains terminals, and put a fuse on the 12 V side, because a 30 A supply can start a fire in thin wire. Power off before you unplug a motor from its driver.

## Change the design

```
pip install -r requirements.txt
python cad/shoulder.py   # writes stl/ and step/
python cad/check.py      # gear mesh, collisions, lever swing, print bed size
python cad/sizing.py     # payload against reach
python cad/render.py     # pictures
```
