# Control software

`armctl` runs on your computer, shows the arm live in 3D and sends it moves over USB or Wi-Fi.

![The control app](docs/app.png)

**Status:** tested against a simulated board, not a real one.

## Try it without the arm

Needs Python 3.11 or newer.

```
cd software
pip install -e .
armctl run --connect sim
```

## Run the real arm

Set up the board first, as described in [electronics](../electronics/README.md).

```
armctl run                              # USB
armctl run --connect fluidnc.local      # Wi-Fi, recommended with the plain ESP32 version
```

1. Fold the arm back onto its rests, then switch it on.
2. Press **Home the arm**. It does not move until it has been homed.
3. Hold a joint or direction button to move. Letting go stops the arm, and so does closing the page.
4. Press **Park** before you switch off. The arm folds onto its rests, so it cannot fall.

To teach a program, move the arm, press **Add position**, repeat, then press **Play**. Saved programs are in `~/.armctl/programs`.

The app refuses moves that would go past a joint limit or hit the table or base. It does not know about anything else on the table. Stop (or Esc) halts the arm and keeps holding it up.

## Write your own moves

```python
from armctl.arm import connect

arm = connect("sim")                 # or "auto" for USB
arm.home(rested=True)
arm.move_joints([0, 20, 60, 40, 0])  # base, shoulder, elbow, tilt, roll in degrees
arm.move_line(arm.pose().moved(z=-50))
arm.grip(100)                        # percent open
arm.park()
```

## Change the arm

[`armctl/robot.toml`](armctl/robot.toml) holds the gear ratios, lengths, limits, speeds, currents and the board type. After changing it, run `armctl firmware -o ../firmware/jackpot3.yaml` and upload that file to the board as `config.yaml`. With the plain ESP32 version, add `--board esp32`. Its currents are set by a screw on each driver, and the command prints the voltages.

To calibrate, home the arm and move a joint to 0. If it is really at 2 degrees, add 2 to its `home_angle`, regenerate and upload.

## Tests

```
pip install -e ".[dev]"
pytest -n 4
```

They drive the same control code against the simulator: homing, limits, stopping mid-move, the red button, a missing sensor, a lost connection and a closed browser. The simulator copies FluidNC's documented behaviour. It does not model acceleration, load or missed steps.

The 3D view uses [three.js](https://threejs.org) (MIT), included in `armctl/web/vendor`.
