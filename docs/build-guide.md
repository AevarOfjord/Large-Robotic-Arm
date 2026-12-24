# Build guide

Nothing here has been built yet. In the CAD model, every screw was checked for grip, seat and room for a straight driver, and every part was slid into place in this order without hitting anything. Real prints vary, so still try each step dry before you tighten or glue.

Open `Large Robotic Arm` in Fusion while you build. Parts have the same names there as the print files, and you can hide covers to see where each screw goes. Each part is its own Fusion file, in the folders 3D print, Bearings, Electronics, Hardware and Motors. If you change and save one, open the assembly and choose Get Latest to update every copy. The STL files do not follow, so export the part again before printing it.

## 1. Print the two test pieces

Both are in `stl/0-test-first`. Print them in the PETG you will use for the arm: dry, and after a flow calibration for that spool. Keep the same settings for the real gears.

### Fit coupon

Try your real parts in `fit_coupon.stl`.

| Feature | Should feel like | If not, change in `cad/shapes.py` |
|---|---|---|
| Big round pocket: 6810 bearing | presses in by hand | `FIT_BEARING` |
| D-shaped hole: motor shaft | firm push | `SHAFT`, `SHAFT_FLAT` |
| Tight 5 mm hole: steel pin | needs a tap or a clamp | `PIN_PRESS` |
| Two holes: M3 screw | one cuts its own thread, one is clearance | `TAP3`, `M3` |
| Three 9 mm holes on the tab: HK0509 needle bearing | the two-dot hole takes it with a firm push and holds it | `NEEDLE_PRESS`: the dots stand for 8.90, 8.95 and 9.00 mm |
| Two wider holes: M3 and M4 inserts | insert sits on top, then melts in | `INSERT3`, `INSERT4` |
| Small shallow pocket: 6x3 magnet | push fit | `MAG` in `cad/arm.py` |
| Notched pocket: DRV5023 hall sensor | lies flush | `hall_pocket` in `cad/arm.py` |

After a change, run `build.py` and `export.py` again.

### Gear test: pick the tightest planets your printer can do

`gear_test.stl` is one gear stage at real size with 12 small planet gears, three in each of four fits. The dots on a gear give its fit number. The planets touch every other gear in the gearbox, so changing them alone sets the play. You need three HK0509 needle bearings and four 5x20 pins. Both are used again in the arm.

![The gear test](gear-test.png)

1. Trim any lip off the first layer. Tap four 5x20 pins into the plate, flush with its underside. You get them back afterwards by tapping them out from below.
2. Push a needle bearing into each of the three fit 1 planets by hand. Stand them on the outer pins and the small gear with the knob on the middle one. Lower the ring over them.
3. Hold the plate and turn the knob through at least five full turns. It should turn evenly with two fingers, with no tight spot.
4. If it binds, move the bearings to fit 2, then 3, then 4. Use the first one that turns evenly. If you cannot decide between two, take the looser one, because the gears grow a little when the motor is warm.

| Fit | Total play at the shoulder | Base and elbow | Wrist tilt | Print these planets |
|---|---|---|---|---|
| 1, tightest | 0.1° | 0.2° | 0.2° | `1-gearboxes-other-fits/fit-1` |
| 2 | 0.2° | 0.4° | 0.4° | `1-gearboxes`, the normal files |
| 3 | 0.3° | 0.5° | 0.5° | `1-gearboxes-other-fits/fit-3` |
| 4, loosest | 0.4° | 0.6° | 0.7° | `1-gearboxes-other-fits/fit-4` |

The play is calculated from the gaps in the design. Your prints will differ, so use the table to compare the fits. At 550 mm reach, 0.4° at the base is about 3 mm at the gripper. If you use fit 1, 3 or 4, leave out the planet files in `1-gearboxes`.

Check that your motor shafts have a flat and stick out about 24 mm.

## 2. Build and test the shoulder first

The shoulder carries the most load, so prove it before printing the rest. It needs about 1.3 kg of plastic, one motor, two 6810 bearings, nine needle bearings, and all these parts are used in the finished arm.

Print the `shoulder_*` files from `1-gearboxes` and `3-shoulder` (with the planets your gear test chose), one `journal_sleeve_6810`, `bearing_spacer_6810_shoulder`, `turret` and `upper_link`.

1. Build the shoulder gearbox (section 5) and screw it into the turret (section 7, steps 3 and 4).
2. Clamp the turret's flat bottom to a bench so that the arm can swing clear of the edge.
3. Bolt on the upper link and hang weight from the centre of its elbow end, 205 mm from the axis.
4. Start with the link level and lift slowly at 1.1 A. Stay clear of the weight.

| Weight at 205 mm | Same as |
|---|---|
| 1 kg | a first try |
| 3.9 kg | the finished arm straight out, empty |
| 4.6 kg | the finished arm straight out with 250 g |

Write down the most it lifts without skipping, and how far the end moves by hand with the motor holding. Then leave 3.9 kg hanging level for an hour and look for cracks, creep or a tilted output. If it cannot lift 3.9 kg, or anything cracks, stop there. The arm needs changes before you print more.

## 3. Buy

Motors and the 12 V supply are left out because you have them. The controller, wiring and power parts are listed in `electronics/`.

| Item | Qty | Where |
|---|---|---|
| 6810 bearing, 50x65x7 | 6 | base, shoulder, elbow |
| 6806 bearing, 30x42x7 | 3 | 2 wrist tilt, 1 wrist roll |
| HK0509 needle bearing, 5x9x9 | 30 | inside every planet gear |
| Steel dowel pin 5x15 | 9 | first gear stage |
| Steel dowel pin 5x20 | 9 | 3 wrist gears, 6 outputs |
| Steel dowel pin 5x25 | 6 | last gear stage, base and elbow |
| Steel dowel pin 5x30 | 3 | last gear stage, shoulder |
| Magnet 6x3 mm | 5 | home sensors |
| TI DRV5023BIQLPGM hall sensor | 5 | home sensors |
| MG90S metal-gear servo | 1 | gripper |
| M4 heat-set insert | 24 | 18 outputs, 6 turret |
| M3 heat-set insert | 13 | 4 tilt output, 3 roll hub, 6 floor |
| M4x20 cap screw | 12 | shoulder and elbow outputs |
| M4 washer, 9 mm across | 12 | under the M4x20 |
| M4x16 cap screw | 6 | base output |
| M4x12 cap screw | 6 | turntable to turret |
| M3x6 | 20 | motors |
| M3x8 | 5 | 3 gripper, 2 controller board |
| M3x8 set screw, no head | 1 | roll hub |
| M3x10 | 9 | 8 upper cover, 1 base stop |
| M3x12 | 23 | 7 shoulder gearbox, 7 tilt cap, 9 turret back |
| M3x16 | 21 | 7 elbow cap, 7 forearm halves, 7 end stops |
| M3x6 countersunk, black | 3 | tilt motor cover |
| M3x8 countersunk, black | 7 | 4 wrist collar, 3 rear panel |
| M3x10 countersunk, black | 18 | 8 gripper lid, 6 base shell to floor, 4 wrist body |
| M3x12 countersunk, black | 13 | 7 shoulder cap, 6 deck |
| M3 washer, 7 mm across | 9 | 7 forearm halves, 2 controller board |
| M3x25 | 10 | 6 tilt gearbox, 4 wrist nose |
| M3x30 | 12 | base and elbow gearboxes |
| M3 nut | 1 | roll hub |
| M5 screw | 4 | floor to bench |
| Plastic-safe grease | small tube | gears |

All M3 and M4 screws are cap head unless noted. The countersunk ones (90° head, ISO 10642) are the screws you can see on the finished arm. Buy them in black steel, so that they match the dark parts. The dowel pins must be **hardened** (DIN 6325 or ISO 8734), because the needle bearings roll straight on them. Soft pins (ISO 2338) wear out. Use the servo's own screws for the servo and pinion. Buy a few spare inserts and screws.

**Optional, for more lift:** a 17HS4023 motor (23 mm long, about 140 g, D-shaped 5 mm shaft) in place of the fifth 17HS4401 at the wrist roll. It weighs half as much at the far end of the arm, which raises the calculated payload from 250 g to 360 g at full stretch. It fits the same parts. It is also weaker, so grip things within about 20 mm of their middle, or they may turn the wrist.

These were compared and kept. 6810 and 6806 are the lightest common bearings with room inside for the output bolts. The MG90S already squeezes with about 18 N, and the stronger MG92B would push the printed fingers past their goal. M3 and M4 inserts, screws and washers are all common sizes.

## 4. Print

Print everything in PETG with a 0.4 mm nozzle and 0.2 mm layers. **Four files need 0.12 mm layers:** `shoulder_carrier_1`, `medium_carrier_1`, `shoulder_output` and `medium_output`. Thinner layers are what brings their strength up to the goal. The motors run hot enough to soften PLA. Files are already the right way up.

- Print only one fit of planets, the one your gear test chose.
- [`print-list.csv`](print-list.csv) gives quantity, layer height, walls and infill for each file. The load tests assume these settings, so do not lower them. A number after `_x` in the name is also the quantity.
- Only `wrist_body`, `grip_body` and `jaw` need supports.
- Read [Colours and finish](#colours-and-finish) first. It says what to print in which colour and where to put the seam.
- `upper_link` and `upper_cover` take up 251x251 mm diagonally, which leaves 2 mm on each side of the 256 mm bed. Turn the brim and skirt off, or they will not fit.
- `base_shell` stands upside down on its top edge, so its thick places grow out of the wall without supports.
- Measure your rear switch before you print `rear_panel`. The hole is 20.2 mm with a small key notch at the top. The notch is worked out from the text of the maker's drawing and has not been checked against a real switch. Allow about 35 mm behind the panel for its plugs.
- Measure your controller board before you print `base_shell`. The base motor's underside hangs 45 mm above the table, so nothing on the middle of the board may stand taller than about 30 mm above it.
- The estimate is 4.3 kg of plastic, so plan for five 1 kg spools.

### Colours and finish

These choices decide whether the arm looks printed or finished.

| Colour | Parts |
|---|---|
| White or light grey | `base_shell`, `turntable`, `turret`, `upper_link`, `fore_upper`, `fore_lower`, `wrist_body`, `nose`, `plug_small`, `plug_wrist` |
| Dark grey or black | `floor`, `deck`, `rear_panel`, `shoulder_cap`, `turret_back`, `elbow_cap`, `tilt_cap`, `tilt_cup`, `tilt_collar`, `motor_flange`, `roll_hub`, `grip_body`, `grip_lid`, `plug_back`, and 2 of the `plug_large` |
| One accent colour, orange in the pictures | `upper_cover`, both `jaw`, and the other 8 `plug_large` |
| Any | everything in `1-gearboxes` and the end stops, because they are hidden |

- Buy all the white from one batch. Two batches rarely match. Matte PETG hides layer lines better than glossy.
- **Seam:** set it to `Aligned` and paint it onto the side nobody sees: the back of the base and turret, the lower edge of the arm parts, the underside of the wrist.
- **Face on the bed:** nearly every visible flat face prints on the bed: `deck`, `rear_panel`, `shoulder_cap`, `turret_back`, `upper_cover`, both forearm halves and `tilt_cup`. A textured plate gives them all the same even grain. Wash it with dish soap first, and do not swap plates halfway.
- **Outer walls:** print the visible parts at 60 mm/s or less on the outer wall. Turn on ironing for `tilt_collar` and the plugs, whose visible side faces up.
- Remove strings with a quick pass of a heat gun. Do not sand the outside: scratched PETG turns pale.
- The plugs are meant to sit level with the surface. Turn each `plug_back` and `plug_small` until its slanted top follows the edge around it, then push it home.

Melt the M3 and M4 inserts in before assembly: 6 M4 in each large output, 6 M4 in the turret floor, 4 M3 in the wrist output, 3 M3 in the roll hub and 6 M3 in the floor tabs. Glue a magnet into each of the five round pockets: turntable underside, both lugs on the upper link, wrist nose underside and the back of the roll hub.

**Check magnet direction first.** The sensor reacts to one pole only, the south pole. Hold the magnet to a powered sensor and mark the side that switches it. That side must face the sensor.

**Solder a 100 nF 0805 capacitor across the 5 V and ground legs of each sensor before you glue it in.** Bend the legs down to the bottom of the groove just behind the sensor body and put the capacitor on top. The groove is 1.6 mm deep at its shallowest, so buy one at most 1.0 mm thick. Nothing may stand proud of the plastic, because the magnet passes close above.

## 5. Gearboxes

Build four: base, shoulder, elbow, wrist tilt. The wrist one has a single stage, so in step 5 leave out the first carrier and in step 7 there are no more planets.

![Shoulder gearbox, exploded](gearbox.png)

1. Screw the motor to the back of the housing with 4 M3x6 from inside. **The wrist housing is different**, because the screw heads cannot pass its gear teeth. Put the 4 screws in the motor first, about 3 turns each. Push the heads through the round ends of the slots from behind, turn the motor to the narrow ends, and tighten.
2. Push the small sun gear onto the shaft, lined up with the flat.
3. Press the steel pins into the carriers so they stick out on the flat side, away from the gear or shaft. Use 5x15 for every first carrier. For the outputs use 5x30 in the shoulder, 5x25 in the base and elbow, and 5x20 in the wrist. Push each pin right home, level with the far side of the disc.
4. Push one needle bearing into each first-stage planet, to the middle, and two into each last-stage planet, level with the end that has no hub. The wrist planets take one each. Press on the stamped, flat end with a vice or clamp, never with a hammer. Put a little grease on the rollers.
5. Grease the teeth of the three first-stage planets and stand them in the housing around the sun, evenly spaced. Lower the first carrier so its pins go into them. The gear on top of it drives the next stage.
6. Push the bearings into the cap from the gear side: bearing, spacer, bearing. Push the output through them from the same side. The shoulder's spacer is the thicker one.
7. Grease the last three planets and stand them around the driving gear in the same way. In the shoulder, base and elbow, the short round hub on each planet faces down, towards the first stage.
8. Lower the cap and output onto the housing so the pins go into the planets. Turn the output a little until everything seats without force.
9. Screw the cap down: M3x12 for the shoulder, M3x30 for base and elbow, M3x25 for the wrist.
10. Turn the output slowly by hand through a full turn. It should feel even. If it binds, print the planets again in the next looser fit. The rest of the gearbox stays the same.

The caps are different: `deck` for the base, `shoulder_cap`, `elbow_cap` and `tilt_cap`. The housings differ too: `medium_gearbox_base` and `medium_gearbox_elbow`.

## 6. Base

1. Before you build the base gearbox, screw the base stop to the deck from below with 1 M3x10 and glue in the base sensor.
2. Bolt the floor to the bench with 4 M5 screws. Tuck one long edge of the board into the two slots, lower the other edge and hold it with 2 M3x8 and M3 washers. Fit the fan and converter.
3. Fit the power socket, switch and USB socket to the rear panel, and the stop button to the front of the shell.
4. Lower the shell onto the floor and screw it in from the sides with 6 countersunk M3x10.
5. Wire the base, then lower the deck and gearbox in and fix it with 6 countersunk M3x12 from the top.
6. Screw on the rear panel with 3 countersunk M3x8. The words on it say what each opening is for.

## 7. Turret and shoulder

1. Bolt the turntable to the turret from underneath with 6 M4x12. You cannot reach these screws later.
2. Put a journal sleeve on the base output. Set the turntable on it, tap in 2 dowels, and fit 6 M4x16 from inside the turret.
3. Glue the sensor into the shoulder cap and lay its lead in the groove. Screw on the shoulder stop with 5 M3x16.
4. Slide the shoulder gearbox into the turret from the front and fix the cap with 7 countersunk M3x12. Tighten every visible screw only until its head is level with the plastic.
5. Leave the turret back off until the cables are in.

## 8. Upper arm

Put a journal sleeve on the shoulder output, then the link. Tap in 2 dowels and fit 6 M4x20 with M4 washers.

## 9. Forearm

1. Glue the sensor into the elbow cap as at the shoulder. Screw the elbow stop on with 2 M3x16 after the gearbox cap, because it covers one of the cap's screws. Screw the elbow gearbox into `fore_upper` with 7 M3x16.
2. Put the wrist gearbox into `fore_lower` and fix its cap with 7 M3x12.
3. The wrist sensor goes into the tilt collar from below, so that nothing shows. Bend its legs down 90° close to the body, solder its capacitor across them on the side under the body, and glue it into the pocket with the marked side up against the thin skin. Lay the lead in the groove of the tilt cap. Screw the collar on with 4 countersunk M3x8. It covers the cap screws.
4. Join the forearm halves with 7 M3x16 and M3 washers, with the motor leads inside.
5. Slide the round cover over the wrist motor and fix it with 3 countersunk M3x6 from the side.
6. Put a journal sleeve on the elbow output and bolt it to the upper link with 2 dowels, 6 M4x20 and M4 washers.

## 10. Wrist and gripper

1. Put the small journal sleeve on the wrist output. Bolt on the wrist body with 4 countersunk M3x10, dropped in and tightened through the 4 holes in its top. Push a `plug_wrist` into each hole.
2. Glue the roll sensor into the motor flange. Bolt the last motor to the flange with 4 M3x6 and slide it into the wrist body.
3. Put the M3 nut in the roll hub, push the hub onto the shaft and tighten its M3x8 set screw against the flat.
4. Run the servo lead through the gripper body and hub, out of the hub's side and back through the slot in the flange. The plug is wider than the hole, so slip the pins out of it first.
5. Press the third 6806 into the nose from behind. Slide the nose over the hub and fix it with 4 M3x25.
6. Screw the gripper body to the hub with 3 M3x8, reaching through the holes in the servo deck. Do this before the servo goes in, because the servo covers the screws.
7. Solder the servo's 470 µF capacitor (10 V, 8 mm across, 12 mm long) to the 5 V and ground wires at the servo end of the lead, with the stripe on ground. Cover both joints with heat-shrink. Pass it through the servo's opening and lay it across the space beside the servo, on the opposite side from the lead. It is meant to go in after the 3 gripper screws and before the servo. A 10 mm wide capacitor is too tight.
8. Fit the servo. **Before you press on the pinion, find out which way it turns.** Send 1000 µs, then 2000 µs. Looking at the shaft, it should turn counter-clockwise. If it turns clockwise, stop: the jaws would open and close the wrong way round.
9. Set the servo to 1000 µs. Press on the pinion and fit the jaws closed.
10. Slide the two lid halves in from the sides, behind the fingers, until they overlap in the middle. They are the same part, one turned over. Fit the 4 corner countersunk M3x10, open the jaws, then fit the 4 middle ones.

## 11. Cables

![The wires and the hidden parts](cables.png)

At each joint the wires lie flat in a hidden ring-shaped space. They run along one face, turn over in a single fold, and come back along the other face. The fold rolls round at half the joint's speed, so nothing stretches. The Cables tab of the 3D model shows it moving.

**Use thin silicone wire.** Ordinary 24 AWG motor cable is too thick to fold inside the elbow and wrist.

| Cable | Wires | Cut to | Runs from the controller to |
|---|---|---|---|
| Base motor | 4 x 24 AWG | 200 mm | base motor, no joint |
| Shoulder motor | 4 x 24 AWG | 570 mm | through the base |
| Elbow motor | 4 x 28 AWG | 1330 mm | through base, shoulder, elbow |
| Wrist tilt motor | 4 x 28 AWG | 1460 mm | through base, shoulder, elbow |
| Wrist roll motor | 4 x 28 AWG | 1520 mm | through base, shoulder, elbow, wrist |
| 5 V and ground | 2 x 28 AWG | 1530 mm | servo and the four sensors beyond the base share this pair |
| Servo signal, roll sensor signal | 1 x 28 AWG each | 1530 mm | wrist |
| Elbow and tilt sensor signals | 1 x 28 AWG each | 1400 mm | forearm |
| Shoulder sensor signal | 1 x 28 AWG | 600 mm | shoulder |
| Servo lead through the roll joint | 3 x 30 AWG | 250 mm | wrist to servo |
| Sensor leads in the printed grooves | 3 x 30 AWG | 200 mm | each sensor to the bundle |

The lengths hold 100 mm to spare, for both ends together. The 28 AWG wire must be the soft silicone kind with many fine strands (0.08 mm), about 1.2 mm across. Measure yours: at more than 1.3 mm it will not fit the shoulder and elbow.

1. Leave the controller plugs off until the end. The wires go through the slots with bare ends.
2. Run everything from the forearm through the slot at the elbow, along the upper link, through the shoulder slot and trough, and down through the turntable.
3. At every joint, put it in the middle of its travel. Lay the wires side by side like a ribbon, with one fold, and tie them just outside both slots so that this much wire is between the ties:

| Joint | Wires | Rows | Wire between the slots |
|---|---|---|---|
| Base | 23 | 2 | 173 mm |
| Shoulder | 18 | 3 | 255 mm |
| Elbow | 18 | 3 | 240 mm |
| Wrist tilt | 8 | 2 | 48 mm |
| Wrist roll | 3 | 1 | 100 mm |

4. With power off, swing each joint slowly from stop to stop and watch the fold. Nothing may pull tight, pinch or cross over. If it does, retie it before you go on.
5. Crimp the plugs on. Check every motor coil with a meter before you connect it.
6. Fit the upper cover with 8 M3x10 and the turret back with 9 M3x12.
7. Push in the printed plugs to hide the screws: 8 orange `plug_large` in the upper cover, 2 dark `plug_large` and 7 `plug_back` in the turret back, and 7 `plug_small` under the forearm. The 4 thin wrist ones are already in.

The folds bend to 2 to 4 mm radius, which is tight. How many moves the wires last is not known, so treat them as a wearing part. If a motor stutters in one position of a joint, suspect a broken wire there and switch off.

## 12. First power-up

1. Support the arm by hand or with a strap.
2. Follow the first power-up steps in `electronics/`, one motor at a time.
3. Check that each joint moves the right way and that its home sensor trips before the hard stop.
4. Move slowly and without a load until every joint has homed several times.
5. During the 20 minute hold in `electronics/`, feel the wire bundle at the elbow. Three motors' wires run side by side there. If it is more than warm, park the arm, switch off and lower the motor current before you go on.
6. Park the arm before you switch off. It sags about 8° onto its stops.
