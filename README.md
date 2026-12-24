# Large Robotic Arm

An enclosed 3D-printed robotic arm for a Bambu Lab A1, driven by five 17HS4401 NEMA 17 steppers on a 12 V supply.

**Status:** designed, fully assembled in CAD with every screw and bought part, and load tested in simulation. Nothing has been printed yet, so real fit, strength, play and lifting power are unknown. Print the two test pieces and build the shoulder first.

![The arm](docs/arm.png)

| Joint | Gearbox on the motor | Travel |
|---|---|---|
| Base turn | 25:1 planetary | ±165° |
| Shoulder | 63:1 planetary | ±110° |
| Elbow | 25:1 planetary | ±135° |
| Wrist tilt | 5:1 planetary | ±100° |
| Wrist roll | direct drive | ±150° |
| Gripper | MG90S servo | 0 to 40 mm |

Every cable runs inside the body. The controller board fits in the base. Every screw that stays in sight is black, countersunk and flush; the rest sit under plugs that follow the surface.

| | [Back](docs/arm-back.png) | [Inside](docs/arm-inside.png) | [Parked](docs/arm-parked.png) | [Shoulder gearbox](docs/gearbox.png) |
|---|---|---|---|---|

## What it should lift

| Distance from shoulder, arm level | Estimated payload |
|---|---|
| 550 mm, fully stretched | 250 g |
| 444 mm | 290 g |
| 333 mm | 340 g |

The shoulder is the limit at full stretch, the elbow closer in. These are calculated by `cad/sizing.py`, not measured. They assume 0.22 Nm per moving motor and 80% gearbox efficiency at the shoulder and elbow. The [shoulder test](docs/build-guide.md#2-build-and-test-the-shoulder-first) checks both guesses. A lighter wrist roll motor, a 17HS4023, would raise the first figure to about 360 g without printing anything again.

The arm weighs about 6.6 kg, of which about 4.3 kg is printed.

## Load tests

Nineteen printed parts were tested in simulation under 30 loads: the full working load held for 100 hours, and a jammed joint with the motor pulling as hard as it can. The goal was 3 times the load for work and 2 times for a jam. Every part reaches its goal. The closest are the shoulder's inner sun gear at 3.06 and the elbow's output at 3.15. The upper arm sags about 1.2 mm.

These are estimates for one part at a time, for a typical PETG print. They can be off by a factor of two. They do not cover screws, melted-in inserts, press fits, bearings, wear, heat, knocks or a poor print. Do the [shoulder test](docs/build-guide.md#2-build-and-test-the-shoulder-first) before you print the rest, and have someone qualified look the arm over before you rely on it.

## Why planetary gearboxes

They bolt straight onto the motors and fit inside a closed body. In [How To Mechatronics' tests](https://howtomechatronics.com/how-it-works/what-is-the-best-3d-printed-drive-for-your-next-robotic-project/), printed planetary gears kept running while a printed cycloidal drive wore out after about 2 hours.

Every planet gear turns on needle bearings that roll on hardened steel pins. This removes the loose pin holes that made up more than half of the play, and a printed hole that would wear.

Wrist roll has no gearbox because it carries almost no load.

The planet gears come in four fits. The normal files should leave about 0.2° of free play at the shoulder and 0.4° at the base, elbow and wrist tilt, calculated and not measured. A [small gear test](docs/build-guide.md#gear-test-pick-the-tightest-planets-your-printer-can-do) shows whether your printer can go tighter or needs a looser set.

## Build it

- [Build guide](docs/build-guide.md): what to buy, how to print, [colours and finish](docs/build-guide.md#colours-and-finish), assembly, first test
- [Print list](docs/print-list.csv): every file with quantity, layer height, walls, infill and weight
- [`electronics/`](electronics/), [`firmware/`](firmware/) and [`software/`](software/): wiring, controller setup and the control app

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
python fit_check.py screws   # every screw seats, grips and hits nothing
python fit_check.py access   # screw and driver can reach their place when it is time to fit them
python fit_check.py order    # every part slides into place, step by step (sequence.py)
python fit_check.py motion   # screws, sensors and electronics clear everything as the arm moves
python route.py            # finds a way for every cable inside each link
python cables.py runs      # those cables against every part
python cables.py folds     # the loops in the joints against every part, stop to stop
python hardware.py         # shopping list of everything that is modelled
python check_grip.py       # servo fit and jaw travel
python export.py           # writes stl/, step/ and docs/print-list.csv
python sizing.py           # weight and payload
python to_builds.py DIR     # writes the arm as a 3D Builds project
python load_tests.py DIR    # adds the 30 load tests to that project
python power.py            # power supply enclosure: checks, STEP and STL (docs/power-supply.md)
python to_fusion.py DIR     # writes the parts and joints; fusion_build.py saves each part as its own Fusion file and joins them in one assembly
python render.py           # pictures; on a machine with no screen: xvfb-run -a python render.py
```

Fits are at the top of `cad/shapes.py`. Gear sizes are in `cad/actuator.py`. Lengths and joint travel are at the top of `cad/arm.py`.

The checks do not cover every combination of joint angles. In 100 random poses, 9 had the forearm or hand touching the base, so the control software keeps them apart. `check.py planner` tests that rule against the real shapes.
