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
| 100 nF ceramic capacitor | 6 | One per sensor and one for the stop button |
| A3144 hall switch, TO-92UA | 5 | Homing sensors. Buy 10, they are cheap and easy to break |
| 6 x 3 mm neodymium magnet | 5 | One per joint |
| MG90S servo | 1 | Gripper |
| 470 uF 10 V capacitor | 1 | Across the servo's supply, at the gripper |
| 12 V to 5 V converter, 3 A | 1 | Feeds the ESP32, servo and sensors, at most 60 x 30 x 20 mm |
| 40 x 40 x 10 mm 12 V fan | 1 | Blows along the drivers. Needed, not optional |
| 16 mm latching stop button with a normally closed contact | 1 | Front panel |
| KCD1 rocker switch, 10 A at 12 V | 1 | Back panel |
| GX16-2 plug and socket | 1 pair | 12 V into the base |
| Inline fuse holder and 5 A slow fuse | 1 | At the power supply end of the cable |
| Wire: 18 AWG red and black, 22 AWG 4-core, 26 AWG 3-core | 2 m, 5 m, 5 m | Supply, motors, sensors and servo. Use flexible silicone wire through the joints |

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

**Sensors.** With the marked face towards you and the legs down, an A3144 is 5 V, ground, signal from left to right (*check your part's datasheet*). Take its 5 V from the converter. At the board, give each signal a 10 k resistor to **3.3 V, never 5 V**, and a 100 nF capacitor to ground. The sensor reacts to one pole of the magnet only, so test which way round before gluing it in.

**Stop button.** Wire the normally closed contact between pin 39 and ground, with the same 10 k resistor and 100 nF capacitor. Pressing it, or a broken wire, stops the arm.

**Gripper servo.** Red to the converter's 5 V, brown to ground, orange to pin 23. The ESP32 sends 3.3 V, which these servos normally accept. If it twitches, put a 74AHCT125 between them, powered from 5 V. Before fitting its pinion, send `$X`, `M3 S200` and `M3 S800` in the board's terminal: on the last one the shaft should turn anticlockwise seen from the shaft end. If it turns the other way, set `reverse` under `[gripper]` in `robot.toml`.

## Power the ESP32 from the converter, not from USB

If the ESP32 loses power, the drivers switch off and the arm falls. So it must run from the converter, through its 5V (VIN) pin, and not depend on a USB cable someone can pull out.

Many dev boards should not get 5 V from USB and the 5V pin at the same time. Use one of these:

- **Wi-Fi**, with no USB cable at all. This is the simplest.
- **USB through an adapter that blocks the 5 V line but passes data.** Ordinary "data blockers" do the opposite, so read the description.

For the first setup, use plain USB with the 12 V supply off.

## Fitting it in the base

The 80 x 100 mm perfboard takes the Jackpot3's place in the same bay and tray. My layout estimate, not yet drawn: the ESP32 across the short side next to the USB cutout, the five drivers in one row under the fan, and the motor plugs along the edge beyond them. Plugged-in modules with heat sinks should stand about 25 mm above the board. The base motor hangs over the middle of it with about 29 mm to spare above the board, so keep plugs and tall parts out of the central 45 mm square. Measure your parts before you solder.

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
