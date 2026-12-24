# Electronics

One ready-made board runs the arm: the Jackpot3, an ESP32 with six motor drivers built in. It drives all five motors, reads the sensors and moves the gripper.

**Status:** designed from published documentation. Nothing here has been wired or powered yet. Items marked *check* could not be confirmed from the documentation.

If you can't get one, or want to build your own, use the [plain ESP32 version](esp32.md). It needs a hand-soldered driver board. The control software, sensors, gripper and body are the same, so you can buy everything except the Jackpot3 row now and decide later.

## Parts to buy

| Part | Qty | Notes |
|---|---|---|
| [Jackpot3 controller](https://www.elecrow.com/jackpot3-cnc-controller.html) | 1 | 80 x 100 mm, 9 to 24 V. $76.99 at Elecrow, but **out of stock on 2026-12-23**, expected back in late December or early January. The page can email you when it returns. [V1 Engineering](https://www.v1e.com/products/jackpot3-cnc-controller), who design it, were sold out too |
| Hall switch, [TI DRV5023BIQLPGM](https://www.digikey.com/en/products/detail/texas-instruments/DRV5023BIQLPGM/5181320), TO-92 | 5 | Homing sensors, about $0.50 each. Buy 8, the legs break easily. Not the DRV5033, which also reacts to the weak reversed field beside the magnet and could switch early |
| 6 x 3 mm neodymium magnet | 5 | One per joint |
| 100 nF ceramic capacitor, 0805 size, at most 1.0 mm thick | 5 | One soldered across the 5 V and ground legs of each sensor |
| 100 nF ceramic capacitor | 5 | One per sensor, at the board |
| MG90S servo | 1 | Gripper |
| 12 V to 5 V converter, 3 A, **fixed output**, sealed with wires | 1 | Feeds the servo and sensors. About $10 to $13, for example [46 x 27 x 14 mm](https://www.newegg.com/p/1ZN-0059-00003). At most 60 x 30 x 20 mm. Avoid the ones with an adjusting screw: one wrong turn puts up to 12 V on 5 V parts |
| 470 uF 10 V capacitor, at most 8 mm across and 12 mm long | 1 | Across the servo's supply, at the gripper |
| 40 x 40 x 10 mm 12 V fan | 1 | Blows along the driver chips. [Noctua NF-A4x10 FLX](https://www.noctua.at/en/products/nf-a4x10-flx) is the quiet choice at under 18 dB(A). It runs whenever the arm is on |
| 16 mm latching stop button with a normally closed contact | 1 | Front panel. No more than 45 mm deep behind the panel, so check the drawing: some are over 60 mm |
| Round 20 mm rocker switch, [ZF KCA2ANA1BBB](https://www.digikey.com/en/products/detail/zf-electronics/KCA2ANA1BBB/2027285) | 1 | Back panel, about $3. Rated 10 A DC. The common KCD1 type usually only lists AC ratings |
| GX16-2 plug and socket | 1 pair | 12 V into the base |
| Inline blade fuse holder and 5 A car fuse (ATO) | 1 | At the power supply end of the cable. Spares are sold everywhere |
| 18 AWG wire, red and black | 2 m | 12 V supply |
| 24 AWG silicone wire | 4 m | Base and shoulder motors |
| 28 AWG silicone wire with 0.08 mm strands, at most 1.3 mm across, in several colours | 30 m | Everything that goes past the shoulder. Thicker wire does not fit the joints |
| 30 AWG silicone wire | 5 m | Sensor leads and the servo lead |

You already have the motors and the 12 V 30 A supply.

## Why these parts

Prices and stock were checked on 2026-12-23.

- **Controller.** The Jackpot3 stays. It is the only board I found that has drivers built in for all five motors and fits the 80 x 100 mm tray. The [PiBot V4.96 Pro](https://www.pibot.com/pibot-fluidnc-grbl-cnc-controller-v4-9) is in stock at $54.99, but it is 146.5 x 87 mm and needs separate plug-in drivers. The [Corgi](https://www.elecrow.com/corgi-esp32-6-axis-cnc-controller-for-fluidnc.html) is in stock at $49, but needs five external drivers. The body still has to be printed, so waiting for the Jackpot3 should not hold you up.
- **Motors, drivers and 12 V supply.** These stay. The 12 V supply limits the top speed, but it is enough for the speeds set in `robot.toml`.
- **Connector.** The GX16-2 stays. It locks, can't be plugged in backwards, needs only a round hole, and is sold as [rated for 7 A](https://www.phippselectronics.com/product/gx16-2-2-pin-metal-male-female-aviation-plug-connector-pack-of-2/), above the 5 A fuse.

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

**Sensors.** With the marked face towards you and the legs down, the legs are 5 V, ground, signal from left to right (*check the drawing in the [datasheet](https://www.ti.com/lit/gpn/DRV5023)*). Signal goes to S and ground to G on the board. Take 5 V from the converter, not the board. Solder the 100 nF capacitor between S and G at the board end. Solder a small 100 nF capacitor across the sensor's 5 V and ground legs, because the supply wires are long. The sensor switches on when a south pole faces its marked side and ignores the north pole, so test which way round before gluing the magnet in.

**Stop button.** Wire the normally closed contact between S and G of gpio.39. Pressing it, or a broken wire, stops the arm.

**Gripper servo.** Red to the converter's 5 V, brown to ground, orange to the gpio.27 output with its voltage choice set to 5 V, never to 12 V (*check the label on the board*). Before fitting its pinion, send `$X`, `M3 S200` and `M3 S800` in the board's terminal: on the last one the shaft should turn anticlockwise seen from the shaft end. If it turns the other way, set `reverse` under `[gripper]` in `robot.toml`.

## Cables through the arm

| Cable | Wire | Cut to |
|---|---|---|
| Base motor | 4 x 24 AWG | 200 mm |
| Shoulder motor | 4 x 24 AWG | 570 mm |
| Elbow motor | 4 x 28 AWG | 1330 mm |
| Wrist tilt motor | 4 x 28 AWG | 1460 mm |
| Wrist roll motor | 4 x 28 AWG | 1520 mm |
| 5 V and ground, shared by the servo and every sensor except the base one | 2 x 28 AWG | 1530 mm |
| Servo signal, roll sensor signal | 1 x 28 AWG each | 1530 mm |
| Elbow and tilt sensor signals | 1 x 28 AWG each | 1400 mm |
| Shoulder sensor signal | 1 x 28 AWG | 600 mm |
| Servo lead through the roll joint | 3 x 30 AWG | 250 mm |
| Sensor leads | 3 x 30 AWG | 200 mm |

The lengths come from the CAD and include 100 mm to spare. Section 11 of the build guide shows how to fold the wires in each joint.

- **Shared 5 V pair.** By calculation it loses about 0.6 V when the servo stalls at an assumed 0.75 A, so the servo then gets about 4.4 V and grips a little weaker. The sensors work down to 2.5 V. Keep the 470 uF capacitor at the gripper end.
- **Motor wires.** 28 AWG carries the 1.1 A, but the bundle gets warm. Feel it at the elbow during the temperature check.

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
