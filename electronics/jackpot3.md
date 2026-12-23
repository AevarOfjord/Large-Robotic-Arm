# Jackpot3 instead of a plain ESP32

The [Jackpot3](https://www.elecrow.com/jackpot3-cnc-controller.html) is an ESP32 with six TMC2226 motor drivers on one 80 x 100 mm board. It was $76.99 and in stock at Elecrow on 2026-10-24. [V1 Engineering](https://www.v1e.com/products/jackpot3-cnc-controller) showed it sold out on 2026-12-23.

It replaces the ESP32, the driver modules, the perfboard and everything soldered to it. The rest of the [main guide](README.md) still applies, with these differences:

- **Setup.** Set `type = "jackpot3"` under `[board]` in `robot.toml`, and upload [`firmware/jackpot3.yaml`](../firmware/jackpot3.yaml) as `config.yaml`. FluidNC 4.1.1 is the version V1 Engineering [tested](https://docs.v1e.com/electronics/jackpot3/).
- **Power.** The board takes 12 V directly. The converter feeds only the servo and sensors. Join its ground to the board's.
- **Motor current.** It comes from `robot.toml`, with no screws to set, and is lower while the arm stands still.
- **Inputs.** The pull-up resistors are on the board. Connect each sensor signal and the stop button between S and G. Keep the 100 nF capacitors.
- **Gripper.** Use the gpio.27 output with its voltage choice set to 5 V, never to 12 V (*check the label on the board*).

| Joint | Motor plug | Sensor |
|---|---|---|
| Base | X | gpio.25 |
| Shoulder | Y | gpio.33 |
| Elbow | Z | gpio.32 |
| Wrist tilt | A | gpio.35 |
| Wrist roll | B | gpio.34 |

The stop button is gpio.39.
