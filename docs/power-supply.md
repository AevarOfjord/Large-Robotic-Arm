# Power supply enclosure

A box for the 12 V 30 A supply: a vented sleeve around the metal case, and a closed end that holds the mains inlet, the 12 V socket and all the wiring. It is separate from the arm. The controller board stays in the arm's base.

**Status: draft.** It is drawn for a supply of 215 x 115 x 50 mm, the usual size for this type. Yours has not been measured. Nothing has been printed.

![The box](supply.png)

![Lid lifted](supply-inside.png)

> **Mains voltage can kill, and bad wiring can start a fire.** The checks here cover fit and clearances in CAD. They are not a safety approval. If you have not wired mains before, have a qualified electrician do it or check it before you plug it in, and follow your local rules.
>
> **There is a way without mains wiring.** The arm is fused at 5 A, so a sealed 12 V adapter such as the [Mean Well GST120A12](https://uk.rs-online.com/web/p/ac-dc-adapters/8808439) (8.5 A) is enough, and then you do not need this box.

## Before you print

1. Unplugged, measure the metal case and note the terminal labels in order. Put the size in `CASE` at the top of `cad/power.py`. If L, N and earth are on the right when you look at the terminals with the case the right way up, set `MAINS = 1`. Then run `python power.py`.
2. Print `psu_fit_ring` and slide it along the whole supply. It should pass freely, with no more than about 1 mm of play on each side.
3. Print `psu_fit_panel` and try your inlet and 12 V socket in it.

## Print

| File | Filament | Size, mm | About |
|---|---|---|---|
| `psu_sleeve` | PETG, or flame-retardant | 83 x 137 x 241 | 445 g |
| `psu_end` | **flame-retardant** | 83 x 137 x 82 | 195 g |
| `psu_lid` | **flame-retardant** | 122 x 120 x 9 | 50 g |

Use a filament rated UL 94 V-0 for the end and the lid, because they surround the mains wiring. Ordinary PETG and PLA keep burning. One choice is [Prusament PETG V0](https://www.prusa3d.com/product/prusament-petg-v0/) (230 °C nozzle, 80 °C bed). Its UL listing only covers Prusa's own printers, so on an A1 the filament is the same but the rating is not certified. Using it for the sleeve as well is better still.

All files are the right way up and need no supports. Use 4 walls, 0.2 mm layers and 25% infill for the sleeve, 40% for the rest. The sleeve is tall, so use a brim.

## Buy

| Item | Qty | Notes |
|---|---|---|
| IEC C14 inlet with switch and fuse, **screw fixing** | 1 | Rated 10 A 250 V, with a switch that breaks both live and neutral (DPST). Hole about 27.5 x 47.5 mm, screws 40 mm apart, for example [this one](https://amicus.com.sg/products/iec-3-pin-fused-and-neon-switched-chassis-inlet-panel-screw-mounting/) |
| Ceramic slow fuse, 5 x 20 mm, 250 V | 1 | T5A for the inlet |
| Earthed mains lead with a C13 plug | 1 | |
| Mains wire, 1 mm², brown, blue and green/yellow | 0.3 m each | |
| Fully insulated 4.8 mm crimp connectors | 5 | At the inlet. Two of them are for the link between fuse and switch, if yours has separate tabs |
| Insulated ring or fork terminals, M4 | 5 | At the supply |
| GX16-2 plug and socket | 1 more pair | One socket here, one in the arm's base, a plug at each end of the cable |
| M3 heat-set insert | 10 | |
| M3x8 countersunk screw, black | 8 | 4 for the lid, 4 at the sides |
| M3x8 cap screw | 2 | for the inlet |
| Foam tape, 2 mm | short strip | |
| Cable ties | 3 | |

The 5 A blade fuse and its holder are on the list in `electronics/`. They go inside this box, on the 12 V side.

## Assemble, with the mains lead unplugged

1. **Set the supply's voltage first.** Many of these supplies have a small red 110/220 V switch on the side, and the sleeve covers it. Set it to your mains voltage. The wrong setting destroys the supply.
2. Melt in the inserts: 4 in the top of the end piece, 4 in its sides and 2 behind the inlet's screw holes.
3. Slide the supply into the sleeve, terminals outwards. Stick foam tape on the end piece's side columns, where they meet the case, so that the supply cannot rattle.
4. Screw in the inlet and the 12 V socket. Push the end piece into the sleeve and fix it with 2 countersunk M3x8 on each side.
5. **Mains side.** Wire live through the fuse and both poles through the switch, as your inlet's drawing shows. Take live to L, neutral to N and green/yellow to the earth terminal. Leave the earth wire a little longer than the others, so that it would be the last to pull off. Tie the three wires together close to the supply's terminals.
6. **12 V side.** Take V+ through the 5 A fuse holder to the socket, and V- straight to it. Use the same pin for plus as in the arm's base. Keep these wires on their own side of the dividing wall.
7. Tug every wire. Fold the supply's own terminal cover down if it has one.
8. Before the lid goes on, check with a multimeter: under 1 ohm from the plug's earth pin to the metal case, and no connection from live or neutral to the case or to 12 V, with the switch on and off.
9. Hook the lid under the edge of the sleeve and fix it with 4 countersunk M3x8.
10. Plug it into a socket with a residual-current device (RCD). Measure 12 V at the socket, with the right polarity, before you connect the arm.

## Using it

- Unplug the lead before you take the lid off, then wait five minutes. The supply stays charged for a while.
- Stand it on its feet on a hard surface, away from liquids, with 50 mm free above and at both sides.
- It is meant for the arm, which draws at most about 60 W. At that load the supply gives off roughly 13 W of heat, taken from the 82% efficiency [listed for one supply of this type](https://www.bastelgarage.ch/12v-30a-ac-dc-360w-switching-power-supply-s-360-12). Do not use the box at the supply's full 360 W. That would be around 80 W of heat, and it has not been tested.
- On first use, leave it on for an hour and check the sleeve and the air above it by hand. If the sleeve gets more than hand warm, stop using it.
