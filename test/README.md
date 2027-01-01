# Regression Tests

System tests that run the firmware on a simulated ATmega328P (simavr), driven by scenario files. Run them from the command line on the Mac:

| Command | What runs | Time |
|---|---|---|
| `make test` (repo root) | builds the firmware, then runs all scenarios in `sim/scenarios/` | ~10 s |
| `make -C test system` | the scenarios against the ELF already built in `build-pro-16MHzatmega328/` | ~9 s |
| `make -C test issues` | the open-issue scenarios in `sim/scenarios/issues/`, which fail until their issue is fixed | < 1 s |
| `make -C test live-test` | the user interface of the [interactive simulator](#interactive-simulator) | ~35 s |

The simulation runs about 200 times faster than real time, and the scenarios run in parallel. The first run also builds simavr.

## Setup (once)

```sh
git submodule update --init test/sim/simavr
brew install libelf
```

The submodule is the simavr fork `github.com/microfarad-de/simavr`, branch `timer-fixes`, shared with the nixie-clock and fridge-controller projects. `test/Makefile` builds it in a copy in `test/build/simavr`. simavr's Makefile may print "Please install avr-gcc": harmless, that is only needed for simavr's own examples.

## How it works

The scenarios run the same `smart-pump.elf` that arduino-mk builds for flashing; nothing is recompiled or stubbed.

1. `test/Makefile` passes the ELF (`FIRMWARE_ELF`) and the scenario files to `build/pump-sim`.
2. `pump-sim` (`sim/scenario.c`) starts one process per scenario, up to one per CPU at a time.
3. Each process loads the ELF into a fresh simulated ATmega328P at 16 MHz (`board_init ()` in `sim/board.c`). The EEPROM starts erased, i.e. not calibrated.
4. The scenario is executed line by line: commands drive the simulation or check its state.

### Pass and fail

A scenario fails at the first `expect` that does not match, `run until` that times out, command error (so a typo cannot let a scenario pass) or crash of the simulated CPU. After the last line every scenario also checks that no unexpected reset (watchdog, crash) happened. `pump-sim`, and with it `make`, exits nonzero if any scenario failed.

### Running

```sh
make -C test system SCENARIOS=sim/scenarios/top_up.scn      # one scenario
make -C test system SCENARIOS=... VERBOSE=1                 # trace every command with the simulated time
make -C test system FIRMWARE_ELF=/path/to/other.elf         # test another build (e.g. an older commit)
```

A failure prints the file, line, simulated time (h:mm:ss.mmm) and what was expected:

```
    calibration_timeout.scn:30: [t=0:25:16.158] state is 3 (off), expected error
FAIL  calibration_timeout.scn (simulated 1516 s in 8.7 s)
```

## Interactive simulator

`make sim` in the repo root builds the firmware and runs it in the terminal, in step with real time and with the same setup as the tests. The panel at the top shows the LEDs, the state and the readings of the firmware and has the buttons, the serial monitor is below:

```
 LED: ●    Pump: ● on     State: PUMP        I_adc: 860     L_adc: 919

 [ Button ] [ Dry run ○ ] [ Frost ○ ] [ Tank full ○ ] [ Reset ] [ Speed x1 ]
```

| Button | Keys | Function |
|---|---|---|
| Button | Ctrl-S | push button of the controller (SW1 in the schematic). In terminals that report the release of a key (kitty keyboard protocol, e.g. iTerm2) Button is held as long as the key, otherwise it is a short press |
| | Ctrl-L | holds Button until the key is pressed again; the panel shows the time |
| Dry run, Frost, Tank full | Ctrl-D, Ctrl-F, Ctrl-T | turn the condition on or off: the pump runs dry (0.6 A), the pump is stalled, the tank is full. They can also be set before the pump is started. Dry run and Frost turn each other off |
| Reset | Ctrl-R | restarts the controller, the EEPROM is kept |
| Speed | Ctrl-X | real time, 10 or 100 times faster; always real time while Button is held, so that a click does not become a long press |
| | Ctrl-C | quit |

- All buttons also work with the mouse, Button is pressed as long as the mouse button is held.
- Everything else that is typed goes to the serial port with Enter (`h` lists the commands). Up and down recall earlier commands, page up and down or the mouse wheel scroll the serial monitor.
- The EEPROM is saved in `test/live/eeprom.bin`, so the calibration and the trace log survive a restart and `make clean`. Delete the file to start with a blank EEPROM, or use another one with `make sim EEPROM=<file>` (path relative to `test/`). The first start needs a calibration: hold Button for 5 s, hold it for 1 s, turn on Dry run, hold Button for 1 s, turn off Dry run.

Files: `live/live.c` (user interface), `live/pump.c` (model of the pump, the shunt and the level probe) and `sim/board.c` (shared with the tests).

The level voltage is calculated from the circuit in the [schematic](../doc/schematic.png): the probe pulse (D8) through the voltage divider R1/R2, and C3 in series with the resistance of the probe. With a dry probe `L_adc_h` is about 950 and `L_adc_l` about 35. With the probe in water, C3 cannot follow the pulse, so both are close to the middle (about 540 and 440) and their difference `L_adc` is small. The resistance of the probe in water (`PROBE_FULL`, 10 kohm) is an assumption, the one of the dry probe is chosen for the 920 counts measured on the real board.

`make -C test live-test` tests the user interface (~35 s, not part of `make test`): `live/test_live.py` operates the simulator in a pseudo terminal with the mouse and the keyboard and checks the screen. It needs Python 3.9 or later, no packages. Run it after changing `live/` or `sim/board.c`.

## Scenarios

| Scenario | Checks |
|---|---|
| `pins.scn` | the configuration of every pin; no pull-up on the analog inputs |
| `boot_blank.scn` | blank EEPROM: banner, error state and its LED pattern, the button does nothing, EEPROM untouched |
| `boot_calibrated.scn` | off state after power-up, dry run threshold, no start by itself |
| `boot_pump_pulse.scn` | the MOSFET gate is never driven or pulled high during the boot (regression test for the fixed pulse of some microseconds) |
| `button_at_boot.scn` | button held while the power is switched on: the pump starts on release, after 5 s the calibration starts |
| `start_stop.scn` | the button starts and stops the pump on release, LED, a press of up to 4.5 s is a normal press |
| `button_debounce.scn` | short pulses are ignored, a bouncing contact gives one press |
| `dry_run.scn` | off after 1 s below the current threshold, shorter drops ignored |
| `dry_threshold.scn` | exact threshold `(I_dry + I_pump) / 2` for two calibrations |
| `dry_run_full.scn` | running dry and a full tank at the same time: off, not standby |
| `real_currents.scn` | the pump currents of the main README as ADC counts: pumping, dry run, blocked output |
| `full_standby.scn` | full tank: standby after 1 s, waves ignored, LED pattern, leaving standby with the button |
| `top_up.scn` | standby restarts the pump 1 s after the level drops; a top-up runs 5 s past the full detection; dry run and button during a top-up |
| `level_threshold.scn` | exact level threshold (700) in both directions, peak to peak measurement with an offset |
| `level_inverted.scn` | a low reading above the high reading counts as a full tank, while pumping and in standby (regression test for the fixed wrap-around of the level signal) |
| `level_pulse.scn` | symmetrical probe pulse in every state |
| `timeout.scn`, `top_up_timeout.scn` | 10 min maximum pump run time, after a start with the button and out of standby |
| `frost.scn` | off after 1 s at 1000 or more, 999 allowed, inrush current ignored, stable off state, standby ends |
| `frost_threshold.scn` | `f` prints or sets the frost threshold (950 to 1020), applied at once and kept over a power-up; any other value, also in EEPROM, selects 1000; no side effect on a running calibration |
| `frost_top_up.scn` | the same during a top-up out of standby; repeated short current peaks do not add up |
| `calibration.scn` | the procedure in the main README: hold times, LED patterns, stored values, reboot, new threshold in use |
| `calibration_invalid.scn` | a difference of 100 or less ends in the error state, 101 is accepted |
| `calibration_no_current.scn` | a pumping current of 100 or less, e.g. with the pump unplugged, ends in the error state (regression test for the fixed wrap-around of `iPump - 100`) |
| `calibration_abort.scn` | abort with a short press at every step, with and without a valid calibration |
| `calibration_timeout.scn` | the calibration ends after 10 min without an action, with and without a valid calibration |
| `calibration_frost_exit.scn` | the frost protection ends a calibration in the error state without a valid calibration (regression test for the fixed missing validation), otherwise in the off state |
| `calibration_entry.scn` | calibration started while pumping and in standby; level ignored, frost protection active |
| `trace_off.scn` | the trace log shows the reason and the pump current of every stop: frost, dry run, button, timeout |
| `trace_events.scn` | trace log: time stamps, power on, pump on, pump current after 5 s, standby, top-up; kept over a power loss; `t <n>` prints the latest messages |
| `trace_calibration.scn`, `trace_error.scn` | trace log: calibration started, both stored currents, completed, aborted; error state |
| `trace_timing.scn` | the pump is switched off before the log is written; nothing is written without an event |
| `trace_level.scn` | `tl` disables the trace log, selects only errors or all events, stored in EEPROM; invalid levels select the default; no side effect on the error state or a running calibration |
| `trace_overflow.scn` | a full log overwrites its oldest messages and leaves the settings before it and the trace level behind it untouched |
| `cli.scn` | `s`, `.`, `r`, `h`, unknown command |
| `cli_nvm.scn` | `n` stores and applies values, prints them without a value to set, an invalid pair stops the pump |
| `cli_nvm_index.scn` | `n` refuses an index outside 0..3 and changes nothing (regression test for the fixed missing check) |
| `power_loss.scn` | after a power loss in any state the pump stays off, calibration kept |
| `power_save.scn` | the CPU sleeps more than 90 % of the time, watchdog enabled with 8 s |
| `led_off_flash.scn` | the 100 ms LED flash when the off state is entered: at power-up, after pumping and out of standby |
| `rollover.scn`, `rollover_calibration.scn` | dry run, frost, full tank, start and end of a top-up, both long presses, pump and calibration timeouts work across the `millis ()` rollover after 49.7 days |

`cli_nvm.scn` also pins today's behaviour that setting valid values with `n` does not leave the error state until a reboot, and `real_currents.scn` that a pump with a blocked output (2.4 A, between the dry run and the frost threshold) runs until the 10 min timeout.

### Open issues (`sim/scenarios/issues/`)

A scenario for a known firmware issue describes the expected behaviour and fails until the issue is fixed. Such scenarios go into `sim/scenarios/issues/`, which is not part of `make test`; run them with `make -C test issues`. When an issue is fixed, its scenario moves into `sim/scenarios/`. Check a new one both ways: it fails on today's firmware at the issue, and it passes on a scratch firmware with a prototype fix.

There are no open issue scenarios at the moment: the five found in version 3.5.0 are fixed in 3.5.1 and are now regular scenarios.

### Validation

The scenarios were validated with 99 planted firmware bugs (timings, `millis ()` rollover, trace log, thresholds and comparisons, state transitions, LED patterns, EEPROM, pin configuration, watchdog, sleep, libraries): all are caught. Line coverage of `smart-pump.ino`: everything except the `default:` branch of the state machine, which cannot be reached.

## Simulated hardware

| Hardware | Simulation |
|---|---|
| Push button D11 | `button down` connects the pin to ground, `button up` leaves it floating: only the firmware's pull-up makes it read high |
| Pump MOSFET D9, LED D10, probe pulse D8 | high only while the pin is an output and driven high; on D9 a pull-up counts as high too; every edge is recorded |
| Pump current A2 | ADC counts (1.1 V reference), one value with the MOSFET on (default 600), one with it off (default 0) |
| Level probe A3 | ADC counts, one value with the probe pulse high (default 920, dry probe), one with it low (default 0) |
| Serial port | 115200 baud, lines sent with CR LF, all output captured |
| EEPROM | starts erased (0xFF), survives `reboot`; writing a byte takes 3.4 ms as on the chip |
| Watchdog | any reset other than `reboot` fails the scenario |

## Scenario commands

One command per line, `#` starts a comment. Durations: `ms`, `s`, `min`, `h` (one unit per value). Text arguments are taken as written, spaces included; put them in double quotes to keep leading spaces.

Drive the simulation:

| Command | Meaning |
|---|---|
| `run <duration>` | simulate |
| `run until pump\|led on\|off [max <duration>]` | simulate until the output has this level (default max 1 min); fails on timeout |
| `run until serial <text> [max <duration>]` | simulate until the serial output since the last `send` or `mark` contains text |
| `press <duration> [<times> <pause>]` | hold the button that long and release it; optionally repeat it, with a pause after each release |
| `button down\|up` | hold or release the button |
| `current <on> [<off>]` | pump current in ADC counts with the MOSFET on / off |
| `level <high> [<low>]` | level probe in ADC counts with the pulse high / low; the firmware uses the difference (above 700: not full) |
| `send <text>` | send a command line |
| `mark` | later `serial`, `pump-starts`, `eeprom-writes` and `sleep` checks look only at what happens from now on |
| `nvm <field> <value>` | patch `iDry`, `iPump`, `iFrost`, `reserved` or `traceLevel` in EEPROM; read by the firmware at boot, so use it before the first `run` or before a `reboot` |
| `reboot` | power-on reset, EEPROM kept |
| `rollover <duration>` | `millis ()` rolls over to 0 after this time. The jump of the counter ends every running time limit: use it in the off state with the button released |
| `print [serial]` | print the outputs (and the serial output); debugging, no check |

Check:

| Command | Passes if |
|---|---|
| `expect pump on\|off` | the MOSFET is on / off now |
| `expect pump-starts <n>` | the MOSFET was switched on n times since the last `mark` |
| `expect eeprom-writes <min> [<max>]` | this many EEPROM bytes were written since the last `mark` |
| `expect eeprom-writes-pumping <min> [<max>]` | the same, only those written with the MOSFET on |
| `expect state <name>` | sends `s`; the state is `error`, `off`, `standby`, `pump`, `cal-pump` or `cal-dry` |
| `expect led on\|off` | the LED is steady for at least 3 s |
| `expect led blink <on ms> <off ms>` | the last complete phases match within 10 % (let two periods pass after a pattern change) |
| `expect level-pulse <min ms> <max ms>` | both phases of the probe pulse are in the range |
| `expect status <key> <min> [<max>]` | sends `s` and checks a value (`MOSFET`, `I_adc`, `L_adc_h`, `L_adc_l`, `L_adc`) |
| `expect config <key> <min> [<max>]` | sends `r` and checks a value (`I_dry`, `I_pump`, `I_thr_dry`, `I_frost`) |
| `expect nvm <field> <min> [<max>]` | the value in EEPROM is in the range |
| `expect serial <text>` / `expect no-serial <text>` | the output since the last `send` or `mark` contains / does not contain text |
| `expect pin <D0..D13\|A0..A5> input\|input-pullup\|output\|output-low` | the pin is configured that way |
| `expect watchdog <ms>` | nominal watchdog timeout (`WDTO_8S` = 8192), 0: off |
| `expect sleep <min %>` | the CPU was asleep at least this share of the time since the last `mark` |

### Adding a scenario

1. Write `sim/scenarios/<feature>.scn`, starting with a comment that says what is checked.
2. Check that it fails when the behaviour it covers is broken: build a mutant firmware in a scratch copy of the repository and run the scenario with `FIRMWARE_ELF=`.

A fix of firmware behaviour gets a scenario (or a changed one) that fails without the fix.

### Gotchas

- The averaged ADC values update every ~65 ms, the level signal every ~130 ms: a "1 s" detection takes 1.0 to 1.2 s. Leave that margin.
- Button debouncing takes ~45 ms for each press and release: wait 100 ms after a `press`.
- Every serial byte wakes the CPU, so serial traffic speeds up the ADC averaging and shortens the current probe pulse. Check `level-pulse` before a query, not right after it.

### Known simulation limits

- The `Nvm` field order, the address of the trace level and the state names printed by `s` are hard-coded in `sim/board.c` (`nvmField ()`) and `sim/scenario.c` (`states`), the offsets of the first fields of `G` and the `G.state` numbers with their names in `live/live.c`; update them with the firmware.
- Not covered: the analog side (probe network, shunt filter, supply), the bootloader and upload, an actual watchdog reset (only its configuration is checked).
