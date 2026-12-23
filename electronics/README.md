# Electronics

One ready-made board runs the arm: the Jackpot3, an ESP32 with six motor drivers built in. It drives all five motors, reads the sensors and moves the gripper.

**Status:** designed from published documentation. Nothing here has been wired or powered yet. Items marked *check* could not be confirmed from the documentation.

If you can't get one, or want to build your own, use the [plain ESP32 version](esp32.md). It needs a hand-soldered driver board. The control software, sensors, gripper and body are the same, so you can buy everything except the Jackpot3 row now and decide later.

## Parts to buy

| Part | Qty | Notes |
|---|---|---|
| [Jackpot3 controller](https://www.elecrow.com/jackpot3-cnc-controller.html) | 1 | 80 x 100 mm, 9 to 24 V. $76.99 at Elecrow, but **out of stock on 2026-12-23**, expected back in late December or early January. The page can email you when it returns. [V1 Engineering](https://www.v1e.com/products/jackpot3-cnc-controller), who design it, were sold out too |
| A3144 hall switch, TO-92UA | 5 | Homing sensors. Buy 10, they are cheap and easy to break |
| 6 x 3 mm neodymium magnet | 5 | One per joint |
| 100 nF ceramic capacitor | 5 | One per sensor |
| MG90S servo | 1 | Gripper |
| 12 V to 5 V converter, 3 A | 1 | Feeds the servo and sensors, at most 60 x 30 x 20 mm |
| 470 uF 10 V capacitor | 1 | Across the servo's supply, at the gripper |
| 40 x 40 x 10 mm 12 V fan | 1 | Blows along the driver chips |
| 16 mm latching stop button with a normally closed contact | 1 | Front panel |
| KCD1 rocker switch, 10 A at 12 V | 1 | Back panel |
| GX16-2 plug and socket | 1 pair | 12 V into the base |
| Inline fuse holder and 5 A slow fuse | 1 | At the power supply end of the cable |
| Wire: 18 AWG red and black, 22 AWG 4-core, 26 AWG 3-core | 2 m, 5 m, 5 m | Supply, motors, sensors and servo. Use flexible silicone wire through the joints |

You already have the motors and the 12 V 30 A supply.

## Wiring

```mermaid
flowchart LR
  mains[Wall socket] --> psu[12 V supply] --> fuse[5 A fuse] --> sw[Rear switch]
  sw --> board[Jackpot3]
  sw --> fan[Fan]
  sw --> conv[5 V converter]
  board --> motors[Motors: X base, Y shoulder, Z elbow, A tilt, B roll]
  board -- gpio.27 signal --> servo[Gripper servo]
  conv -- 5 V --> servo
  conv -- 5 V --> halls[5 hall sensors]
  halls -- signal --> board
  stop[Stop button] --> board
```

Join the converter's negative output to the board's ground. The servo and sensors will not work without it.

| Joint | Motor plug | Sensor input |
|---|---|---|
| Base | X | gpio.25 |
| Shoulder | Y | gpio.33 |
| Elbow | Z | gpio.32 |
| Wrist tilt | A | gpio.35 |
| Wrist roll | B | gpio.34 |

**Motors.** The two wires of one coil go side by side in the plug. Find a coil by touching two wires together: the shaft gets harder to turn. If a motor hums without turning, its coils are mixed up. If it turns the wrong way, set `reverse` in `robot.toml` instead of rewiring.

**Sensors.** With the marked face towards you and the legs down, an A3144 is 5 V, ground, signal from left to right (*check your part's datasheet*). Signal goes to S and ground to G on the board. Take 5 V from the converter, not the board. Solder the 100 nF capacitor between S and G at the board end. The sensor reacts to one pole of the magnet only, so test which way round before gluing it in.

**Stop button.** Wire the normally closed contact between S and G of gpio.39. Pressing it, or a broken wire, stops the arm.

**Gripper servo.** Red to the converter's 5 V, brown to ground, orange to the gpio.27 output with its voltage choice set to 5 V, never to 12 V (*check the label on the board*). Before fitting its pinion, send `$X`, `M3 S200` and `M3 S800` in the board's terminal: on the last one the shaft should turn anticlockwise seen from the shaft end. If it turns the other way, set `reverse` under `[gripper]` in `robot.toml`.

## Fitting it in the base

The board slides into the slotted tray in the base. The base motor hangs over the middle of it, about 34 mm above the board's surface. No height is published for the Jackpot3, so measure yours with the motor plugs in, and bend the wires towards the edges. If anything in the central 45 mm square stands taller than 32 mm, raise the shell in the CAD before you print it.

## Safety

- **The stop button does not cut power.** It halts the motors and they keep holding the arm up. The rear switch cuts power, and then the arm falls. Park the arm before switching off.
- The supply's mains terminals must be covered, and its metal case earthed.
- Keep the fuse. The supply can push 30 A, enough to set thin wire on fire.
- Never unplug a motor while the power is on. It destroys the driver.

## Bring it up in this order

1. **Supply only.** Rear switch on with the board unplugged. Check 12 V at its plug and 5 V from the converter, with the right polarity.
2. **Board only.** Install FluidNC 4.1.1 with the [web installer](https://installer.fluidnc.com/), which is the version V1 Engineering [tested](https://docs.v1e.com/electronics/jackpot3/). Upload [`firmware/jackpot3.yaml`](../firmware/jackpot3.yaml) as `config.yaml` and restart. Send `$SS` in the terminal and look for errors. Every driver should be listed as found once 12 V is on.
3. **Sensors.** Send `$Limits` and pass a magnet by each sensor. Each one must change its own axis and nothing else. Send `!` to leave.
4. **One motor on the bench, not in the arm.** Send `$X`, then `$J=G91 Y10 F300`. The shoulder motor should turn 1.75 times.
5. **Direction, with the motors in the arm.** Hold the arm and move each joint 5 degrees the same way. Positive is: base anticlockwise seen from above, shoulder, elbow and tilt bending forward and down, roll anticlockwise seen from behind the hand. Set `reverse` where it is wrong.
6. **First homing.** Fold the arm onto its rests and keep a hand on the rear switch. Each joint should move a few degrees, find its sensor and back off. The base turns up to half a circle.
7. **Temperature.** Hold the arm up for 20 minutes. If a motor gets too hot to touch, lower its `run_amps` and `hold_amps`.

## Limits worth knowing

- Motor current is set to 1.1 A RMS at most. The motors take 1.5 A, but I found no published limit for the board, so start here.
- Joint speeds assume about 200 motor rpm at 12 V. The shoulder is the slowest at 19 degrees per second.
- The motors have no position feedback. If the arm is pushed hard enough to slip, it does not notice. Park and home again.
