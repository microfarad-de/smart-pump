# Wokwi Model

Interactive simulation of the controller in VS Code with the [Wokwi](https://wokwi.com) extension. A custom chip (`pump.chip.c`) replaces the MOSFET, the pump with its current shunt and the tank level probe, so that the normal firmware runs unchanged. For automated tests see [test/README.md](../test/README.md).

## Running

Run `make` in the project root, open `diagram.json` in VS Code and start the simulation.

The EEPROM may start blank. The status LED then shows the error pattern (on, briefly off twice per second), and a calibration is needed:

1. Hold SW1 for 5 s, then release it: the status LED blinks with a 1 s period.
2. Hold SW1 for 1 s: the pumping current is stored, the LED blinks faster.
3. Press Dry run, its LED lights up. Hold SW1 for 1 s: the dry run current is stored, the status LED goes off.
4. Press Dry run again to turn it off.

The command `r` in the serial monitor should show about 860 for `I_pump` and 140 for `I_dry`.

## Buttons

Each press turns the condition on or off, the LED next to the button shows that it is on. With all of them off the pump runs normally and the tank is not full. The conditions can also be set before the pump is started. Dry run and Frost turn each other off. SW1 is the button of the controller.

| Button | Key | Simulates | Readings (`s`) | Reaction of the running pump |
|---|---|---|---|---|
| Dry run | D | pump runs dry, 0.6 A | `I_adc` about 140 | off after 1 s, `OFF dry` in the trace log (`t`) |
| Frost | F | pump stalled, e.g. frozen | `I_adc` 1023 | off after 1 s, `OFF frost` |
| Tank full | T | full tank | `L_adc` about 100, otherwise 920 | standby after 1 s; restarts 1 s after the condition is turned off |
| SW1 | S | push button of the controller | | |

The level voltage is calculated from the circuit in the [schematic](../doc/schematic.png): the probe pulse (D8) through the voltage divider R1/R2, and C3 in series with the resistance of the probe. With a dry probe `L_adc_h` is about 950 and `L_adc_l` about 35. With the probe in water, C3 cannot follow the pulse, so both are close to the middle (about 540 and 440) and their difference `L_adc` is small. The resistance of the probe in water (`PROBE_FULL`, 10 kohm) is an assumption, the one of the dry probe is chosen for the 920 counts measured on the real board.

The resistances and voltages are defined at the top of `pump.chip.c`. To try the adjustable frost threshold (command `f`), set `CURRENT_FROST` to 1.085 V (1010 counts) and rebuild the chip: the pump stops with the default threshold and keeps running after `f 1020`.

## Building the Chip

Only needed after changing `pump.chip.c`: the compiled `pump.chip.wasm` is part of the repository. Install [wokwi-cli](https://github.com/wokwi/wokwi-cli) once:

```sh
curl -L https://wokwi.com/ci/install.sh | sh
```

Compile the chip from the project root, then restart the simulation:

```sh
wokwi-cli chip compile wokwi/pump.chip.c
```

The first call downloads the compiler (WASI SDK) to `~/.wokwi` and `wokwi-api.h` to this folder (gitignored). No Wokwi token is needed.

`make` does not rebuild the chip: always commit `pump.chip.c` and `pump.chip.wasm` together.
