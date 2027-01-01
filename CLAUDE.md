# Smart Water Pump Firmware

Controller for a caravan's 12 V water pump: stops when the pump runs dry or the tank is full, tops the tank up in standby. Arduino C++ for an ATmega328P (Arduino Pro Mini, 16 MHz build, 2 KB RAM, 1 KB EEPROM). Current version is in `smart-pump.ino` (`VERSION_MAJOR/MINOR/MAINT`). GPL v3. Operation, LED patterns, calibration procedure and schematic: `README.md`.

## Layout

- `smart-pump.ino` - all firmware logic: state machine (`loop ()`), level probe pulse (`levelPulse`), calibration data in EEPROM (`Nvm`, `nvmValidate`), trace log (`TraceMsg_e`, `goOff`, `traceOff`), CLI commands.
- `src/` - git submodules (Adc, Button, Cli, Led, Nvm, Trace). Do not edit them here; they live in separate repos. Init with `git submodule update --init` (URLs use SSH).
- `arduino-mk/` - submodule, Arduino-Makefile used by `Makefile`. `tools/serial-console` - serial terminal.
- `test/` - system tests: the firmware ELF on a simulated ATmega328P (simavr), see Tests. Not compiled into the firmware.
- `diagram.json`, `wokwi.toml`, `wokwi/` - interactive Wokwi model with a custom chip for pump, shunt and level probe (`wokwi/pump.chip.c`, compiled `.wasm` committed); runs the normal firmware build. See `wokwi/README.md`.
- `release.sh` - stamps version/date into the `.ino` header and zips the source. `make clean` runs `release.sh clean`, which deletes the release zips: use `rm -rf build-*` for a clean build.

## Build

- `make` from the repo root (arduino-mk; `ARDUINO_DIR` is auto-detected from `/Applications/Arduino.app`). Output and the flash/RAM report go to `build-pro-16MHzatmega328/`.
- Uploading needs `MONITOR_PORT` and the custom bootloader (github.com/microfarad-de/bootloader).

## Tests

- `make test` builds the firmware and runs all scenarios in `test/sim/scenarios/` (~10 s). `make -C test system SCENARIOS=... VERBOSE=1` for one scenario with a trace. `make -C test issues` runs `test/sim/scenarios/issues/`: the expected behaviour for known open issues, failing until each is fixed; a fixed issue's scenario moves into `test/sim/scenarios/`.
- Setup: `git submodule update --init test/sim/simavr` and `brew install libelf`. The submodule is the simavr fork `github.com/microfarad-de/simavr`, branch `timer-fixes`; simulator fixes go there as commits, not into this repo.
- Harness: `test/sim/board.c` (simulated hardware), `test/sim/scenario.c` (scenario runner). Command reference, open issues, gotchas and simulation limits: `test/README.md`.
- `make sim`: interactive simulator for the user in the terminal (`test/live/`, needs a tty). Run `make -C test live-test` after changing it or `board.c` (~35 s, operates it in a pseudo terminal). Uses `board.c` and its own model of pump and probe (`test/live/pump.c`), independent of `wokwi/`, which will be phased out. The panel reads `G` from RAM: update the `G_...` offsets and `stateName ()` in `test/live/live.c` when its first fields or the states change.
- Rule: a fix of firmware behaviour gets a scenario that fails without it (check with a mutant firmware built in a scratch copy, `FIRMWARE_ELF=`). After changing firmware code, run `make test` and report the flash/RAM delta.

## Conventions and gotchas

- Cooperative loop with idle sleep between Timer0 ticks (~1 ms per pass); never block. The 8 s watchdog is fed once per pass.
- States come in pairs: `X_E` runs the entry actions once and falls through to `X`. Change the state by assigning the `_E` value. Comparisons rely on the enum order (`G.state < G.CAL_E`, `G.state > G.OFF`), the simulator `make sim` on its numbers. The command `s` prints the names (`stateText ()`), which the test harness checks (`states` in `test/sim/scenario.c`).
- `Button.falling ()` consumes the event: only the first caller in a pass sees it. The release after a long press gives no `falling ()` event.
- One ADC averaging run takes ~65 ms (2 inputs, 16 samples, 2 passes each) and clocks the probe pulse. The level signal is the difference between the readings with the pulse high and low; it rises as the water level falls.
- `iDry`/`iPump` are raw ADC counts against the 1.1 V reference, valid if `iDry` is more than 100 below `iPump`.
- `Nvm.iFrost` (frost threshold, command `f`) is limited to 950..1020. Version 3.0.0 stored the last pump current at this EEPROM address (3.5.0 left it there). The lower limit rejects normal values (about 860 at 12 V), but not a current of 950..1020, e.g. after a stop by the frost protection: check `r` after an update from 3.x.
- 16 bit unsigned arithmetic wraps on the AVR: check differences of ADC values.
- `Nvm` is stored raw in EEPROM at address 0 without a CRC. Changing its layout invalidates the calibration; update `nvmField ()` in `test/sim/board.c` with it.
- Trace log: EEPROM address 64 to 868 (`TRACE_EEPROM_ADDR`, 200 messages, the last byte is the trace level), 1 s time stamps. Changing the address or `TRACE_BUF_SIZE` moves the trace level: update `nvmField ()` in `test/sim/board.c`, and set the level again on the device. Messages are stored as numbers: add new ones at the end of `TraceMsg_e` only, and their text to `traceMsgText ()` (a missing text is a compiler error).
- Log with `Trace.log (level, message[, value])`. Levels (`TraceLevel_e` in the Trace library, command `tl`): `TRACE_ERROR` for errors, `TRACE_INFO` (default) for normal events including all reasons for the off state, `TRACE_DEBUG` for details. The library stores the level, `Nvm.reserved` (its former place) is free.
- `nvmWrite ()` also validates the calibration and can lead to the error state, even during a calibration. For other settings write `Nvm` with `eepromWrite ()` (see `cmdSetFrost`).
- Go to the off state with `goOff (reason)`, not by assigning `OFF_E`, so that the log shows the reason. Writing a message blocks for 14 to 24 ms: log a stop only after `mosfetOff ()` (`trace_timing.scn` checks this).
- No pin is left uninitialized: unused pins are `INPUT_PULLUP` (set at the start of `setup ()`), the analog inputs A2/A3 have no pull-up; `pins.scn` checks every pin.
- Use `F("...")` for strings, also in `Cli.newCmd ()` and `Cli.xprintf ()` (not for command names and `%s` arguments), no `String`, no heap, avoid `float`.
- Every function has a comment header (`/* ... */`) directly above its definition. Keep the column alignment of the function declarations block.

## Docs

Keep `README.md` (operation, LED patterns, calibration) and `test/README.md` accurate when behaviour changes.
