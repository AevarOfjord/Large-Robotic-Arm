# The plain ESP32 version

An ESP32 development board and five plug-in TMC2209 driver modules, on a board you solder yourself. This is the fallback for when the [Jackpot3](README.md) can't be bought.

**Status:** designed from published documentation. Nothing here has been wired or powered yet. Items marked *check* could not be confirmed from the documentation.

Set `type = "esp32"` under `[board]` in `robot.toml` if you use it. This page is complete on its own.

## Parts to buy

| Part | Qty | Notes |
|---|---|---|
| ESP32 dev board with an ESP32-WROOM-32 module, 30 or 38 pins | 1 | Not an S2, S3, C3 or C6, and not a WROVER, which uses pins 16 and 17 itself |
| TMC2209 driver module (StepStick size) with heat sink | 5 | Buy 6. They are easy to destroy |
| Perfboard, 80 x 100 mm | 1 | Or cut down an 80 x 120 mm one |
| Female pin headers | 1 set | So the ESP32 and drivers plug in and can be replaced |
| 4-pin 2.54 mm locking plugs and sockets | 5 | Motors |
| Screw terminals, 5 mm | 2 | 12 V and 5 V |
| 100 uF 35 V low-ESR capacitor | 5 | One beside each driver, across its 12 V and ground |
| 10 k resistor | 7 | Pull-ups for five sensors, the stop button and the enable line |
| 100 nF ceramic capacitor, 0805 size, at most 1.0 mm thick | 5 | One soldered across the 5 V and ground legs of each sensor |
| 100 nF ceramic capacitor | 6 | One per sensor and one for the stop button, at the board |
| Hall switch, [TI DRV5023BIQLPGM](https://www.digikey.com/en/products/detail/texas-instruments/DRV5023BIQLPGM/5181320), TO-92 | 5 | Homing sensors, about $0.50 each. Buy 8, the legs break easily. Not the DRV5033, which also reacts to the weak reversed field beside the magnet and could switch early |
| 6 x 3 mm neodymium magnet | 5 | One per joint |
| MG90S servo | 1 | Gripper |
| 470 uF 10 V capacitor, at most 8 mm across and 12 mm long | 1 | Across the servo's supply, at the gripper |
| 12 V to 5 V converter, 3 A, **fixed output**, sealed with wires | 1 | Feeds the ESP32, servo and sensors. About $10 to $13, for example [46 x 27 x 14 mm](https://www.newegg.com/p/1ZN-0059-00003). At most 60 x 30 x 20 mm. Avoid the ones with an adjusting screw: one wrong turn puts up to 12 V on 5 V parts |
| 40 x 40 x 10 mm 12 V fan | 1 | Blows along the drivers. Needed, not optional. [Noctua NF-A4x10 FLX](https://www.noctua.at/en/products/nf-a4x10-flx) is the quiet choice at under 18 dB(A). It runs whenever the arm is on |
| 16 mm latching stop button with a normally closed contact | 1 | Front panel. No more than 45 mm deep behind the panel, so check the drawing: some are over 60 mm |
| Round 20 mm rocker switch, [ZF KCA2ANA1BBB](https://www.digikey.com/en/products/detail/zf-electronics/KCA2ANA1BBB/2027285) | 1 | Back panel, about $3. Rated 10 A DC. The common KCD1 type usually only lists AC ratings |
| GX16-2 plug and socket | 1 pair | 12 V into the base |
| Inline blade fuse holder and 5 A car fuse (ATO) | 1 | At the power supply end of the cable. Spares are sold everywhere |
| 18 AWG wire, red and black | 2 m | 12 V supply |
| 24 AWG silicone wire | 4 m | Base and shoulder motors |
| 28 AWG silicone wire with 0.08 mm strands, at most 1.3 mm across, in several colours | 30 m | Everything that goes past the shoulder. Thicker wire does not fit the joints |
| 30 AWG silicone wire | 5 m | Sensor leads and the servo lead |

You already have the motors and the 12 V 30 A supply. You also need a soldering iron and a multimeter.

## Wiring

```mermaid
flowchart LR
  mains[Wall socket] --> psu[12 V supply] --> fuse[5 A fuse] --> sw[Rear switch]
  sw -- 12 V --> drv[5 TMC2209 modules] --> motors[5 motors]
  sw --> fan[Fan]
  sw --> conv[5 V converter]
  conv -- 5 V --> esp[ESP32]
  conv -- 5 V --> servo[Gripper servo]
  conv -- 5 V --> halls[5 hall sensors]
  esp -- step, direction, enable --> drv
  esp -- gpio.23 --> servo
  halls --> esp
  stop[Stop button] --> esp
```

All grounds join: 12 V supply, converter, ESP32, drivers, sensors and servo.

| Joint | Step | Direction | Sensor | Driver voltage |
|---|---|---|---|---|
| Base | 25 | 26 | 36 (VP) | 1.27 V |
| Shoulder | 27 | 14 | 33 | 1.55 V |
| Elbow | 16 | 17 | 32 | 1.41 V |
| Wrist tilt | 18 | 19 | 35 | 1.55 V |
| Wrist roll | 21 | 22 | 34 | 0.85 V |

The rest: enable for all five drivers is 13, the gripper servo is 23 and the stop button is 39 (VN). Pins 4 and 5 are free. Leave 0, 2, 12 and 15 alone, because they affect booting.

**Each driver module**

| Module pin | Goes to |
|---|---|
| VM and its GND | 12 V and ground, with a 100 uF capacitor right beside them |
| VIO and its GND | ESP32 3.3 V and ground |
| EN | Pin 13. One 10 k resistor from pin 13 to 3.3 V keeps the motors off while the ESP32 starts |
| MS1, MS2 | 3.3 V, both of them. This sets 16 microsteps |
| PDN, labelled UART or RX on some modules | 3.3 V. **Do not skip this one.** Left low, the driver roughly halves its current when the arm stands still, and the arm can sag or fall (*check your module's drawing*) |
| STEP, DIR | See the joint table |
| A1 A2, B1 B2 | The motor's two coils. Names differ: 1A 1B and 2A 2B on some modules |

**Driver voltage.** With 12 V on, and **no motor connected**, measure from the small screw on the module to ground and turn it to the value in the joint table. This is for modules with 0.11 ohm sense resistors, where volts = amps x 1.41 ([source](https://fysetc.github.io/Silent2209)). If your seller gives another formula, use theirs with the currents from `robot.toml`. That source limits these modules to 1.2 A, and the highest here is 1.1 A.

**Motors.** Find a coil by touching two wires together: the shaft gets harder to turn. If a motor hums without turning, its coils are mixed up. If it turns the wrong way, set `reverse` in `robot.toml` instead of rewiring.

**Sensors.** With the marked face towards you and the legs down, the legs are 5 V, ground, signal from left to right (*check the drawing in the [datasheet](https://www.ti.com/lit/gpn/DRV5023)*). Take its 5 V from the converter. At the board, give each signal a 10 k resistor to **3.3 V, never 5 V**, and a 100 nF capacitor to ground. Solder a small 100 nF capacitor across the sensor's 5 V and ground legs, because the supply wires are long. The sensor switches on when a south pole faces its marked side and ignores the north pole, so test which way round before gluing the magnet in.

**Stop button.** Wire the normally closed contact between pin 39 and ground, with the same 10 k resistor and 100 nF capacitor. Pressing it, or a broken wire, stops the arm.

**Gripper servo.** Red to the converter's 5 V, brown to ground, orange to pin 23. The ESP32 sends 3.3 V, which these servos normally accept. If it twitches, put a 74AHCT125 between them, powered from 5 V. Before fitting its pinion, send `$X`, `M3 S200` and `M3 S800` in the board's terminal: on the last one the shaft should turn anticlockwise seen from the shaft end. If it turns the other way, set `reverse` under `[gripper]` in `robot.toml`.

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

## Power the ESP32 from the converter, not from USB

If the ESP32 loses power, the drivers switch off and the arm falls. So it must run from the converter, through its 5V (VIN) pin, and not depend on a USB cable someone can pull out.

Many dev boards should not get 5 V from USB and the 5V pin at the same time. Use one of these:

- **Wi-Fi**, with no USB cable at all. This is the simplest.
- **USB through an adapter that blocks the 5 V line but passes data.** Ordinary "data blockers" do the opposite, so read the description.

For the first setup, use plain USB with the 12 V supply off.

## Fitting it in the base

The 80 x 100 mm perfboard takes the Jackpot3's place in the same bay and tray. My layout estimate, not yet drawn: the ESP32 across the short side next to the USB cutout, the five drivers in one row under the fan, and the motor plugs along the edge beyond them. Plugged-in modules with heat sinks should stand about 25 mm above the board. The base motor hangs over the middle of it with about 34 mm of room above the board, so keep plugs and tall parts out of the central 45 mm square. Measure your parts before you solder.

## Safety

- **The stop button does not cut power.** It halts the motors and they keep holding the arm up. The rear switch cuts power, and then the arm falls. Park the arm before switching off.
- The supply's mains terminals must be covered, and its metal case earthed.
- Keep the fuse. The supply can push 30 A, enough to set thin wire on fire.
- Never unplug a motor while the power is on. It destroys the driver.

## Bring it up in this order

1. **ESP32 alone, on USB.** Install FluidNC with the [web installer](https://installer.fluidnc.com/), choosing a Wi-Fi version for the ESP32. Upload [`firmware/esp32.yaml`](../firmware/esp32.yaml), named `config.yaml`, and restart. Send `$SS` in the terminal and look for errors. Set up Wi-Fi. Then unplug USB.
2. **Supply, with the ESP32 and drivers out of their sockets.** Check for 12 V at every VM pin, 5 V at the ESP32's 5V pin, and no short from either to ground.
3. **Drivers, without motors.** Plug everything in, switch on and set the driver voltages. Switch off before you plug in any motor.
4. **Sensors.** Send `$Limits` and pass a magnet by each sensor. Each one must change its own axis and nothing else. Send `!` to leave.
5. **One motor on the bench, not in the arm.** Send `$X`, then `$J=G91 Y10 F300`. The shoulder motor should turn 1.75 times. Then check that the shaft stays just as hard to turn after standing still for a few seconds. If it goes softer, the PDN pin is not at 3.3 V.
6. **Direction, with the motors in the arm.** Hold the arm and move each joint 5 degrees the same way. Positive is: base anticlockwise seen from above, shoulder, elbow and tilt bending forward and down, roll anticlockwise seen from behind the hand. Set `reverse` where it is wrong.
7. **First homing.** Fold the arm onto its rests and keep a hand on the rear switch. Each joint should move a few degrees, find its sensor and back off. The base turns up to half a circle.
8. **Temperature.** Hold the arm up for 20 minutes. If a motor gets too hot to touch, turn its driver voltage down a little.

## Limits worth knowing

- The modules hold with the same current they move with, so motors run warmer at rest than with the Jackpot3.
- Joint speeds assume about 200 motor rpm at 12 V. The shoulder is the slowest at 19 degrees per second.
- The motors have no position feedback. If the arm is pushed hard enough to slip, it does not notice. Park and home again.
