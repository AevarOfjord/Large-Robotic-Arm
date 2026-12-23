# Large Robotic Arm

An enclosed 3D-printed robotic arm for a Bambu Lab A1, driven by five 17HS4401 NEMA 17 steppers on a 12 V supply.

**Status:** designed and checked in CAD. Nothing has been printed yet, so real fit, strength, play and lifting power are unknown. Print the fit coupon and build the shoulder first.

![The arm](docs/arm.png)

| Joint | Gearbox on the motor | Travel |
|---|---|---|
| Base turn | 25:1 planetary | ±170° |
| Shoulder | 63:1 planetary | ±110° |
| Elbow | 25:1 planetary | ±135° |
| Wrist tilt | 5:1 planetary | ±100° |
| Wrist roll | direct drive | ±150° |
| Gripper | MG90S servo | 0 to 40 mm |

Every cable runs inside the body. The controller board fits in the base.

| | [Back](docs/arm-back.png) | [Inside](docs/arm-inside.png) | [Parked](docs/arm-parked.png) | [Shoulder gearbox](docs/gearbox.png) |
|---|---|---|---|---|

## What it should lift

| Distance from shoulder, arm level | Estimated payload |
|---|---|
| 550 mm, fully stretched | 330 g |
| 444 mm | 350 g |
| 333 mm | 390 g |

The elbow is the limit. These are calculated by `cad/sizing.py`, not measured. They assume 0.22 Nm per moving motor and 80% gearbox efficiency at the shoulder and elbow. The [shoulder test](docs/build-guide.md#2-build-and-test-the-shoulder-first) checks both guesses.

The arm weighs about 5.7 kg, of which about 3.4 kg is printed.

## Why planetary gearboxes

They bolt straight onto the motors and fit inside a closed body. In [How To Mechatronics' tests](https://howtomechatronics.com/how-it-works/what-is-the-best-3d-printed-drive-for-your-next-robotic-project/), printed planetary gears kept running while a printed cycloidal drive wore out after about 2 hours.

Wrist roll has no gearbox because it carries almost no load.

## Build it

- [Build guide](docs/build-guide.md): what to buy, how to print, assembly, first test
- [Print list](docs/print-list.csv): every file with quantity, walls, infill and weight
- [`electronics/`](electronics/), [`firmware/`](firmware/) and [`software/`](software/): wiring, controller setup and the control app. These arrive with [pull request 2](https://github.com/AevarOfjord/Large-Robotic-Arm/pull/2).

## Safety

- **The arm falls when motor power goes off.** These gearboxes turn backwards easily. Park the arm or hold it before you cut power.
- **Cover the mains terminals** on the 12 V supply, and fuse the 12 V side. A 30 A supply can set thin wire on fire.
- **Switch off before unplugging a motor.** Doing it live can destroy the driver.
- Keep fingers out of the elbow and shoulder while the arm is powered.

## Change the design

```
pip install -r requirements.txt
cd cad
python build.py            # builds every part; the rest read its output
python planet_check.py     # gear teeth through a full mesh cycle
python check.py static     # assembled collisions
python check.py sweep      # every joint over its travel, and the parked pose
python check.py stops      # end stops block where they should
python check.py planner 300  # poses the control software allows; needs software/
python check_grip.py       # servo fit and jaw travel
python export.py           # writes stl/, step/ and docs/print-list.csv
python sizing.py           # weight and payload
python render.py           # pictures; on a machine with no screen: xvfb-run -a python render.py
```

Fits are at the top of `cad/shapes.py`. Gear sizes are in `cad/actuator.py`. Lengths and joint travel are at the top of `cad/arm.py`.

The checks do not cover every combination of joint angles. In 100 random poses, 9 had the forearm or hand touching the base, so the control software keeps them apart. `check.py planner` tests that rule against the real shapes.
