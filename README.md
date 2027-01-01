# Smart Water Pump

<p align="center">
  <img src="doc/enclosure-1.jpeg" width="400"/>
</p>

This repository contains the Arduino firmware for smart water pump controller.

The code has been implemented and tested on an Arduino Pro Mini clone board based on the ATmega328P microcontroller.

This project uses Git submodules. In order to get its full source code, please clone this Git repository to your local workspace, then execute the follwoing command from within the repository's root directory: `git submodule update --init`.

Unless stated otherwise within the source file headers, please feel free to use and distribute this code under the GNU General Public License v3.0.




## Prerequisites

* ATmega328P based Arduino Pro Mini, Arduino Nano or similar model
* Desolder the on board voltage regulator and power LED from the Arduino board
* Custom bootloader from: https://github.com/microfarad-de/bootloader

## Theory of Operation

The smart water pump controller is a convenience feature for caravaning applications.
The caravan's on board water tank is filled using a portable canister.
A 12 Volt water pump is often used to transfer the water from the canister into the on board tank.

The smart pump controller has the following features:
* Automatically deactivate the water pump if it runs dry
* Automatically deactivate the water pump if the caravan tank becomes full
* Top up the caravan tank when the caravan tank water level goes below the full threashold

The controller detects pump dry run condition by measuring its current draw.
The following table shows the approximate current draw of a "Comet Lux-Plus" water pump at 13.0 V:

| State          | Current  |
|----------------|----------|
| Pumping        | 3.7 A    |
| Output blocked | 2.4 A    |
| Dry run        | 0.6 A    |

The controller sends AC voltage pulses across a pair of electrodes plunged into the caravan tank, and measures the resulting voltage drop in order to detect the full tank condition.

Pumping is started and stopped by pressing the push button. The pump will be automatically deactivated if the dry run condition has been detected.

If the full tank condition is detected, the controller will deactivate the pump and go into the standby mode. Whereas the controller will reactivate the water pump if
the water level inside the caravan tank goes below the preset full threshold.

A status LED indicates the operation status through different blinking patterns as shown in the table below:

| Blinking Pattern              | Description                                      |
|-------------------------------|--------------------------------------------------|
| Always on                     | Pumping water                                    |
| Always off                    | Power off state, press button to start pumping   |
| Blink once every 2 s          | Standby state, the pump will start periodically  |
| Inverse blink every 0.5 s     | Error, calibration needed                        |
| Even blink with 1 s period    | Pumping current calibration                      |
| Even blink with 0.5 s period  | Dry run current calibration                      |

## Calibration Procedure

Enter the calibration mode by long-pressing the button during 5 seconds. Make sure that the pump is immersed in water and the output hose is not obstructued. The pump will start and the LED will blink evenly with a 1 second period to indicate the pumping current calibration.

Long-press the button during 1 second to store the current value for the regular pumping operation. The LED blinking period will decrease to 0.5 seconds to indicate the dry run current calibration.

Raise the pump above water level to ensure it is running dry, then long-press the button during 1 second to store the current value. If the calibration procedure was successful, the LED will turn off and the controller will go to the power off state.

If the LED stays constantly lit and briefly turns off twice per second, then calibration procedure has been faulty and needs to be repeated.

## Frost Protection

The pump is turned off if its current reaches the frost threshold for 1 second, which means that it is stalled, e.g. frozen. The threshold is an ADC reading (`I_adc` of the command `s`) and 1000 by default. If the protection triggers although the pump runs normally, e.g. at a high supply voltage, enter `f 1020` in a serial terminal (115200 baud) to raise the threshold. Values from 950 to 1020 are allowed, any other value selects the default. `f` without a value prints the current setting, which is stored in the EEPROM. The command `r` shows it as `I_frost`.

## Trace Log

The controller keeps a log of the last 200 events in its EEPROM, which survives a power loss. Connect a serial terminal (115200 baud) and enter `t` to print it, or `t 20` for the latest 20 events only:

```
  0d 00:00:00  Power on
  0d 00:02:14  PUMP button
  0d 00:02:19  I=861
  0d 00:04:41  STANDBY L=420
  0d 00:31:02  PUMP L=850
  0d 00:31:07  I=934
  0d 00:31:40  OFF frost I=1004
  0d 00:45:10  now
```

A word in capitals is the state that the controller has entered at this time.

The command `tl <level>` sets how much is logged:

| Level | Name | Logged events |
|---|---|---|
| 0 | `OFF` | None, the log is disabled |
| 1 | `ERROR` | Only errors (`ERROR cal invalid`) |
| 2 | `INFO` | All events listed below (default) |
| 3 | `DEBUG` | Also details, currently the same as 2 |

`tl` without a level prints the current setting, e.g. `Trace level = 2 (INFO)`, which is stored in the EEPROM. The command `r` shows it as `Trace level`. The stored events can still be printed while the log is disabled.

The time counts from the last power-up, the last line shows the current time. `I` is the pump current and `L` the tank level, both as ADC readings (`I_adc` and `L_adc` of the command `s`). A smaller `L` means a higher water level.

| Message | Meaning |
|---|---|
| `Power on` | Start of the controller. Without an `OFF` message before it: power loss or reset while in operation |
| `PUMP button` | Pump started with the button |
| `PUMP L=` | Top-up: pump started automatically in the standby state, `L` is the tank level at the start |
| `I=` | Pump current 5 s after the start |
| `STANDBY` | Pump stopped, the tank is full |
| `OFF button` | Stopped with the button |
| `OFF dry` | Dry run: current at or below the threshold (`I_thr_dry` of the command `r`) for 1 s |
| `OFF frost` | Current at or above the frost threshold (`I_frost` of the command `r`) for 1 s: the pump is stalled, e.g. frozen |
| `OFF timeout` | Maximum pump run time or calibration time of 10 minutes |
| `CAL` | Calibration started |
| `CAL pump` | Pumping current stored, `I` is the stored value (`I_pump` of the command `r`) |
| `CAL dry` | Dry run current stored, `I` is the stored value (`I_dry` of the command `r`) |
| `OFF cal done` | Calibration completed |
| `ERROR cal invalid` | No valid calibration, calibration needed |

## Simulator

`make sim` runs the firmware on a simulated ATmega328P (simavr) in the terminal, with LEDs, buttons and the serial monitor. See [test/README.md](test/README.md#interactive-simulator) for the operation and the setup. A graphical model for the Wokwi simulator is in [wokwi](wokwi/README.md).

## Regression Tests

`make test` builds the firmware and runs it on a simulated ATmega328P (simavr) against the scenarios in `test/sim/scenarios`. See [test/README.md](test/README.md) for the setup and the scenario commands.

## Circuit Diagram

The following picture shows the smart pump controller circuit diagram:

<p align="center">
  <img src="doc/schematic.png" width="700"/>
</p>

[schematic.pdf](doc/schematic.pdf)

## PCB Layout

The circuit is assembled on a prototyping stripboard PCB as shown in the follwoing pictures:

<p align="center">
  <img src="doc/pcb-top.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/pcb-bottom.jpeg" width="400"/>
</p>

## Gallery

Following are further pictures of the finished project:
<!--
<p align="center">
  <img src="doc/enclosure-2.jpeg" width="400"/>
</p>
-->
<p align="center">
  <img src="doc/perspective-1.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/perspective-2.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/perspective-3.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/perspective-4.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/final-1.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/final-2.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/final-3.jpeg" width="400"/>
</p>

<p align="center">
  <img src="doc/final-4.jpeg" width="400"/>
</p>



