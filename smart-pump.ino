/*
 * Smart Water Pump
 *
 * Smart water pump controller.
 *
 * This sketch has been implemented and tested on an ATMega328P based Arduino Pro Mini
 * compatible board running on 5V/16MHz.
 *
 * It is recommended to activate the watchdog support on the Arduino bootloader
 * by defining the WATCHDOG_MODS macro. This will reduce the bootloader's power-up
 * delay, thus invalidating the need to hold the power button for around 2 seconds for
 * the system to turn on.
 *
 * This source file is part of the follwoing repository:
 * http://www.github.com/microfarad-de/smart-pump
 *
 * Please visit:
 *   http://www.microfarad.de
 *   http://www.github.com/microfarad-de
 *
 * Copyright (C) 2022 Karim Hraibi (khraibi@gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Version: 4.0.0
 * Date:    January 01, 2027
 */

#define VERSION_MAJOR 4  // Major version
#define VERSION_MINOR 0  // Minor version
#define VERSION_MAINT 0  // Maintenance version


#include <Arduino.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include "src/Adc/Adc.h"
#include "src/Cli/Cli.h"
#include "src/Led/Led.h"
#include "src/Nvm/Nvm.h"
#include "src/Button/Button.h"
#include "src/Trace/Trace.h"



/*
 * Pin assignment
 */
#define NUM_APINS           2  // Number of analog pins in use
#define I_APIN       ADC_PIN2  // Analog pin for sensing the pump current draw
#define LEVEL_APIN   ADC_PIN3  // Analog pin connected to the onboard tank water level probe
#define MOSFET_PIN          9  // Digital output pin controlling the gate of the power MOSFET
#define LED_PIN            10  // Digital output pin controlling the status LED
#define BUTTON_PIN         11  // Digital input pin reading the push button
#define LEVEL_PULSE_PIN     8  // Digital output pin generating pulses for the level probe


/*
 * Configuration parameters
 */
#define SERIAL_BAUD            115200  // Serial communication baud rate
#define ADC_AVG_SAMPLES            16  // Number of ADC samples to be averaged
#define ADC_I_FROST_DEFAULT      1000  // Default ADC current reading threshold for triggering frost protection
#define ADC_I_FROST_MIN           950  // Lowest frost threshold, above any tank level: older versions stored one in Nvm.iFrost
#define ADC_I_FROST_MAX          1020  // Highest frost threshold, a stalled pump must still reach it (ADC maximum: 1023)
#define ADC_LEVEL_HIGH_THR        700  // ADC reading threshold for detecting a full onboard tank (dry: 920)
#define ADC_LEVEL_LOW_THR         700  // ADC reading threshold for detecting a non-full onboard tank (dry: 860 plugged / 830 unplugged)
#define DEBOUNCE_SAMPLES           20  // Button debouncing level (number of samples, one every 2 ms)
#define CAL_PRESS_DURATION       5000  // Long button press duration in ms to enter the calibration mode
#define APPLY_PRESS_DURATION     1000  // Long button press duration in ms to apply the calibration setting
#define MEAS_DURATION            1000  // Pump current measurement duration in ms
#define PUMP_TIMEOUT               10  // Maximum pump run duration in minutes
#define TOP_UP_DELAY                0  // Delay in seconds before restarting the pump after going into the standby state
#define STANDBY_DELAY               5  // Delay in seconds before going into the standby state
#define LEVEL_PULSE_PERIOD        100  // Period in ms of the level probe power pulse
#define TRACE_EEPROM_ADDR          64  // Start address of the trace log in EEPROM, leaves room for Nvm to grow
#define TRACE_BUF_SIZE            200  // Trace log size in messages, 4 bytes each
#define TRACE_CURRENT_DELAY      5000  // Time in ms after the pump start for logging the pump current
#define TRACE_LEVEL_DEFAULT         1  // Default trace level, 0: trace log disabled
#define TRACE_LEVEL_MAX             1  // Highest trace level


/*
 * Trace messages, stored in EEPROM as numbers: add new messages at the end only
 */
enum TraceMsg_e {
  TRC_POWER_ON,
  TRC_PUMP_BUTTON,
  TRC_PUMP_TOP_UP,
  TRC_CURRENT,
  TRC_STANDBY,
  TRC_OFF_BUTTON,
  TRC_OFF_DRY,
  TRC_OFF_FROST,
  TRC_OFF_TIMEOUT,
  TRC_CAL,
  TRC_OFF_CAL,
  TRC_ERROR,
  TRC_CAL_PUMP,
  TRC_CAL_DRY,
  TRC_COUNT
};


/*
 * Return the text of a trace message
 * Kept short to speed up printing, see README.md for the description
 * Capitals: the state that has been entered
 * I: pump current, L: tank level (ADC reading values)
 * No default label, so that a message without a text is a compiler error (requires -Wall)
 */
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wswitch"
const __FlashStringHelper *traceMsgText (uint8_t message) {
  switch ((TraceMsg_e)message) {
    case TRC_POWER_ON:    return F("Power on");
    case TRC_PUMP_BUTTON: return F("PUMP button");
    case TRC_PUMP_TOP_UP: return F("PUMP L=%u");
    case TRC_CURRENT:     return F("I=%u");
    case TRC_STANDBY:     return F("STANDBY L=%u");
    case TRC_OFF_BUTTON:  return F("OFF button I=%u");
    case TRC_OFF_DRY:     return F("OFF dry I=%u");
    case TRC_OFF_FROST:   return F("OFF frost I=%u");
    case TRC_OFF_TIMEOUT: return F("OFF timeout I=%u");
    case TRC_CAL:         return F("CAL");
    case TRC_OFF_CAL:     return F("OFF cal done");
    case TRC_ERROR:       return F("ERROR cal invalid");
    case TRC_CAL_PUMP:    return F("CAL pump I=%u");
    case TRC_CAL_DRY:     return F("CAL dry I=%u");
    case TRC_COUNT:       break;
  }
  return nullptr;
}
#pragma GCC diagnostic pop


/*
 * Trace macros
 * TRACE (level, message) or TRACE (level, message, value): write a message to the trace log
 * if the trace level is at least the given level
 * Wrapped in do { } while (0) so that TRACE (...); is a single statement, also in an
 * if/else without braces
 */
#define TRACE2(level, msg)       do { if (Nvm.traceLevel >= (level)) Trace.log (msg); } while (0)
#define TRACE3(level, msg, val)  do { if (Nvm.traceLevel >= (level)) Trace.log (msg, val); } while (0)
#define GET_MACRO(_1, _2, _3, NAME, ...) NAME
#define TRACE(...) GET_MACRO (__VA_ARGS__, TRACE3, TRACE2) (__VA_ARGS__)


/*
 * Global variables
 */
struct {
  enum {
    ERROR_E, ERROR,
    OFF_E, OFF,
    STANDBY_E, STANDBY,
    PUMP_E, PUMP,
    CAL_E, CAL_I_PUMP, CAL_I_DRY} state = OFF_E;  // Main state
  uint16_t iAdcVal;           // ADC pump current reading value
  uint16_t levelAdcValH = 0;  // ADC water level probe reading value at its high peak
  uint16_t levelAdcValL = 0;  // ADC water level probe reading value at its low peak
  uint16_t levelAdcVal;       // ADC water level probe reading peak to peak
  uint16_t mosfet;            // MOSFET switch state
  uint16_t iThrDry;           // Current threshold for dry run detection
  uint8_t  offReason = TRC_COUNT;  // Trace message for entering the off state, TRC_COUNT: none
  uint16_t offCurrent;        // ADC pump current reading value when the off state was requested
} G;


/*
 * Parameters stored in EEPROM (non-volatile memory)
 */
struct {
  uint16_t iDry;         // ADC reading when the pump is running dry
  uint16_t iPump;        // ADC reading for regular pumping operation
                         // Note: iDry < iPump
  uint16_t traceLevel;   // Trace level, 0: trace log disabled
  uint16_t iFrost;       // ADC reading threshold for triggering frost protection
} Nvm;
static_assert (sizeof (Nvm) <= TRACE_EEPROM_ADDR, "Nvm overlaps with the trace log");


/*
 * Return value of levelPulse()
 */
typedef enum {
  LEVEL_NONE,
  LEVEL_HIGH,
  LEVEL_LOW
} Level_e;


/*
 * Objects
 */
ButtonClass Button;
LedClass    Led;
TraceClass  Trace;


/*
 * Function declarations
 */
Level_e levelPulse  (void);
void    powerSave   (void);
void    goOff       (uint8_t reason);
void    traceOff    (void);
void    nvmRead     (void);
void    nvmWrite    (void);
void    nvmValidate (void);
void    mosfetOff   (void);
void    mosfetOn    (void);
int     cmdShow     (int argc, char **argv);
int     cmdRom      (int argc, char **argv);
int     cmdSetNvm   (int argc, char **argv);
int     cmdSetFrost (int argc, char **argv);
int     cmdTrace    (int argc, char **argv);
int     cmdTraceLvl (int argc, char **argv);
void    printVersion (uint8_t indent);
const __FlashStringHelper *stateText (void);



/*
 * Initialization routine
 */
void setup () {
  // Clear watchdog reset flag
  MCUSR &= ~(1 << WDRF);
  // Enable the watchdog timer
  wdt_enable (WDTO_8S);

  // Configure all unused pins as INPUT_PULLUP to avoid
  // excessive power draw due to toggling floating pins
  // except crystal pins.
  DDRB  = 0x00;
  DDRC  = 0x00;
  DDRD  = 0x00;
  PORTB = 0x3D;   // D8, D10–D13 pull-ups enabled, not D9 (MOSFET gate)
  PORTC = 0x3F;   // A0–A5 pull-ups enabled
  PORTD = 0xFF;   // D0–D7 pull-ups enabled

  pinMode      (A2, INPUT);
  pinMode      (A3, INPUT);
  pinMode      (LED_BUILTIN, OUTPUT);
  digitalWrite (LED_BUILTIN, LOW);
  digitalWrite (MOSFET_PIN, LOW);  // Before pinMode, so that the gate is never driven high
  pinMode      (MOSFET_PIN, OUTPUT);
  pinMode      (LEVEL_PULSE_PIN, OUTPUT);
  digitalWrite (LEVEL_PULSE_PIN, LOW);
  pinMode      (BUTTON_PIN, INPUT_PULLUP);

  Cli.init ( SERIAL_BAUD );
  Serial.println ("");
  Serial.println (F("+ + +  S M A R T  P U M P  + + +"));
  Serial.println ("");
  printVersion (0);
  Serial.println ("");
  Serial.println (F("'h' for help"));
  Cli.newCmd     ("s"   , F("Show real-time readings")                        , cmdShow);
  Cli.newCmd     ("."   , ""                                                  , cmdShow);
  Cli.newCmd     ("r"   , F("Show the system configuration")                  , cmdRom);
  Cli.newCmd     ("n"   , F("Print or set NVM value (arg: [<idx> [<value>]])"), cmdSetNvm);
  Cli.newCmd     ("f"   , F("Print or set frost threshold (arg: [950..1020])"), cmdSetFrost);
  Cli.newCmd     ("t"   , F("Print the trace log (arg: [<latest n>])")        , cmdTrace);
  Cli.newCmd     ("tl"  , F("Print or set trace level (arg: [0..1])")         , cmdTraceLvl);

  AdcPin_t adcPins[NUM_APINS] = {I_APIN, LEVEL_APIN};
  Adc.initialize (ADC_PRESCALER_128, ADC_INTERNAL, ADC_AVG_SAMPLES, NUM_APINS, adcPins);
  Button.initialize (BUTTON_PIN, LOW, DEBOUNCE_SAMPLES);
  Led.initialize (LED_PIN);
  Trace.initialize (TRACE_EEPROM_ADDR, TRACE_BUF_SIZE, TRACE_1S, traceMsgText);

  nvmRead ();
  TRACE (1, TRC_POWER_ON);
}


/*
 * Main loop
 */
void loop () {
  static uint32_t dryMeasTs   = 0;
  static uint32_t levelMeasTs = 0;
  static uint32_t topUpTs     = 0;
  static uint32_t calTs       = 0;
  static uint32_t pumpTs      = 0;
  static uint32_t frostTs     = 0;
  static bool     standby     = false;
  static bool     iLogged     = false;
  Level_e         level;
  uint32_t ts = millis ();

  Cli.getCmd ();
  Button.read ();
  Button.rising ();
  Led.loopHandler ();
  Trace.loopHandler ();

  if ( G.state < G.CAL_E) {
    if (Button.longPress (CAL_PRESS_DURATION)) {
      G.state = G.CAL_E;
    }
  }
  else {
    if (Button.falling ()) {
      goOff (TRC_OFF_BUTTON);
      nvmValidate ();
    }
    if (ts - calTs > PUMP_TIMEOUT * 60000) {
      goOff (TRC_OFF_TIMEOUT);
      nvmValidate ();
    }
  }

  if (Adc.readAll ()) {
    G.iAdcVal = Adc.result[I_APIN];
    level = levelPulse ();
    if (level == LEVEL_HIGH) {
      G.levelAdcValH = Adc.result[LEVEL_APIN];
    }
    else if (level == LEVEL_LOW) {
      G.levelAdcValL = Adc.result[LEVEL_APIN];
    }
    // The difference would wrap around for H < L (unsigned)
    G.levelAdcVal = G.levelAdcValH > G.levelAdcValL ? G.levelAdcValH - G.levelAdcValL : 0;
  }

  // If iAdcVal reaches Nvm.iFrost for MEAS_DURATION,
  // then turn off the pump. If this ends a calibration, then
  // validate the calibration data.
  if (G.iAdcVal < Nvm.iFrost) {
    frostTs = ts;
  }
  else if (ts - frostTs > MEAS_DURATION && G.state > G.OFF) {
    bool cal = G.state >= G.CAL_E;
    goOff (TRC_OFF_FROST);
    if (cal) nvmValidate ();
  }

  switch (G.state) {

    // ERROR: Wrong calibration data, please calibrate
    case G.ERROR_E:
      mosfetOff ();
      Led.blink (-1, 500, 100);
      traceOff ();
      TRACE (1, TRC_ERROR);
      G.state = G.ERROR;
      [[fallthrough]]
    case G.ERROR:
      break;

    // OFF: No pumping until button is pressed
    case G.OFF_E:
      mosfetOff ();
      Led.turnOff ();
      Led.blink (1, 100, 0);
      traceOff ();
      standby = false;
      G.state = G.OFF;
      [[fallthrough]]
    case G.OFF:
      if (Button.falling()) {
        G.state = G.PUMP_E;
      }
      break;

    // STANDBY: Periodically activate pump to top-up the water tank
    case G.STANDBY_E:
      mosfetOff ();
      Led.blink (-1, 100, 1900);
      TRACE (1, TRC_STANDBY, G.levelAdcVal);
      levelMeasTs = ts;
      topUpTs     = ts;
      standby     = true;
      G.state     = G.STANDBY;
      [[fallthrough]]
    case G.STANDBY:
      if (Button.falling()) {
        goOff (TRC_OFF_BUTTON);
      }

      // If levelAdcVal exceeds ADC_LEVEL_LOW_THR for more than MEAS duration,
      // then start pumping. levelAdcVal increases with decreasing water level.
      if (G.levelAdcVal < ADC_LEVEL_LOW_THR || ts - topUpTs < TOP_UP_DELAY * 1000) {
        levelMeasTs = ts;
      }
      else if (ts - levelMeasTs > MEAS_DURATION) {
        G.state = G.PUMP_E;
      }
      break;

    // PUMP: Pumping water
    case G.PUMP_E:
      mosfetOn ();
      Led.turnOn ();
      TRACE (1, standby ? TRC_PUMP_TOP_UP : TRC_PUMP_BUTTON, G.levelAdcVal);
      dryMeasTs   = ts;
      levelMeasTs = ts;
      pumpTs      = ts;
      iLogged     = false;
      G.state     = G.PUMP;
      [[fallthrough]]
    case G.PUMP:
      if (!iLogged && ts - pumpTs > TRACE_CURRENT_DELAY) {
        TRACE (1, TRC_CURRENT, G.iAdcVal);
        iLogged = true;
      }

      if (Button.falling ()) {
        goOff (TRC_OFF_BUTTON);
      }

      if (G.levelAdcVal > ADC_LEVEL_HIGH_THR) {
        levelMeasTs = ts;
      }
      else if (ts - levelMeasTs > (standby ? STANDBY_DELAY * 1000 : MEAS_DURATION)) {
        G.state = G.STANDBY_E;
      }

      if (G.iAdcVal > G.iThrDry) {
        dryMeasTs = ts;
      }
      else if (ts - dryMeasTs > MEAS_DURATION) {
        goOff (TRC_OFF_DRY);
      }

      if (ts - pumpTs > PUMP_TIMEOUT * 60000) {
        goOff (TRC_OFF_TIMEOUT);
      }
      break;

    // CAL: Calibration
    case G.CAL_E:
      mosfetOn ();
      Led.blink (-1, 500, 500);
      TRACE (1, TRC_CAL);
      calTs = ts;
      G.state = G.CAL_I_PUMP;
      [[fallthrough]]

    // Calibrate pumping current
    case G.CAL_I_PUMP:
      if (Button.longPress (APPLY_PRESS_DURATION)) {
        Nvm.iPump = G.iAdcVal;
        Led.blink (-1, 250, 250);
        calTs = ts;
        nvmWrite ();
        TRACE (1, TRC_CAL_PUMP, Nvm.iPump);
        G.state = G.CAL_I_DRY;
      }
      break;

    // Calibrate dry run current
    case G.CAL_I_DRY:
      if (Button.longPress (APPLY_PRESS_DURATION)) {
        Nvm.iDry = G.iAdcVal;
        mosfetOff ();  // Before writing to EEPROM, which would delay the stop
        goOff (TRC_OFF_CAL);
        nvmWrite ();
        TRACE (1, TRC_CAL_DRY, Nvm.iDry);
      }
      break;

    default:
      mosfetOff ();
      Led.turnOff ();
      G.state = G.OFF_E;
      break;

  }

  wdt_reset();
  powerSave();
}


/*
 * Toggle the digital output pin for powering the water level probe
 */
Level_e levelPulse (void) {
  static uint32_t pulseTs = 0;
  static uint8_t  state   = LOW;
  uint32_t ts = millis ();

  if (state == LOW) {
    if (ts - pulseTs > (LEVEL_PULSE_PERIOD / 2)) {
      state   = HIGH;
      digitalWrite (LEVEL_PULSE_PIN, state);
      return LEVEL_LOW;
    }
  }
  else {
    if (ts - pulseTs > LEVEL_PULSE_PERIOD) {
      pulseTs = ts;
      state   = LOW;
      digitalWrite (LEVEL_PULSE_PIN, state);
      return LEVEL_HIGH;
    }
  }

  return LEVEL_NONE;
}


/*
 * Power saving routine
 * Enables CPU sleep mode
 */
void powerSave (void) {
  set_sleep_mode (SLEEP_MODE_IDLE);
  cli ();
  sleep_enable ();  // Enter sleep, wakeup will be triggered by the next Timer 0 interrupt
  sei ();
  sleep_cpu ();
  sleep_disable ();
}


/*
 * Request the off state, remember the reason (trace message) and the pump current
 */
void goOff (uint8_t reason) {
  G.state      = G.OFF_E;
  G.offReason  = reason;
  G.offCurrent = G.iAdcVal;
}


/*
 * Write the reason for the off state to the trace log. This takes about 20 ms, so
 * call it only after the pump has been turned off.
 */
void traceOff (void) {
  if (G.offReason == TRC_COUNT) return;
  TRACE (1, G.offReason, G.offCurrent);
  G.offReason = TRC_COUNT;
}


/*
 * Read EEPROM data
 */
void nvmRead (void) {
  eepromRead (0x0, (uint8_t*)&Nvm, sizeof (Nvm));
  nvmValidate ();
}


/*
 * Write EEPROM data
 */
void nvmWrite (void) {
  eepromWrite (0x0, (uint8_t*)&Nvm, sizeof (Nvm));
  nvmValidate ();
}


/*
 * Validate EEPROM data
 */
void nvmValidate (void) {
  // iPump - 100 would wrap around for iPump < 100 (unsigned)
  if (Nvm.iPump < 100 || Nvm.iDry >= Nvm.iPump - 100) G.state = G.ERROR_E;
  G.iThrDry  = (Nvm.iDry + Nvm.iPump) / 2;
  if (Nvm.traceLevel > TRACE_LEVEL_MAX) Nvm.traceLevel = TRACE_LEVEL_DEFAULT;
  if (Nvm.iFrost < ADC_I_FROST_MIN || Nvm.iFrost > ADC_I_FROST_MAX) Nvm.iFrost = ADC_I_FROST_DEFAULT;
}


/*
 * Turn off pump MOSFET
 */
void mosfetOff (void) {
  G.mosfet = LOW;
  digitalWrite (MOSFET_PIN, G.mosfet);
}


/*
 * Turn on pump MOSFET
 */
void mosfetOn (void) {
  G.mosfet = HIGH;
  digitalWrite (MOSFET_PIN, G.mosfet);
}


/*
 * Return the name of the main state
 * No default label, so that a state without a name is a compiler error (requires -Wall)
 */
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wswitch"
const __FlashStringHelper *stateText (void) {
  switch (G.state) {
    case G.ERROR_E:
    case G.ERROR:      return F("ERROR");
    case G.OFF_E:
    case G.OFF:        return F("OFF");
    case G.STANDBY_E:
    case G.STANDBY:    return F("STANDBY");
    case G.PUMP_E:
    case G.PUMP:       return F("PUMP");
    case G.CAL_E:
    case G.CAL_I_PUMP: return F("CAL pump");
    case G.CAL_I_DRY:  return F("CAL dry");
  }
  return F("?");
}
#pragma GCC diagnostic pop


/*
 * CLI command for displaying the state and the ADC readings
 */
int cmdShow (int argc, char **argv) {
  Cli.xprintf (F("Real-time readings:\r\n"));
  Cli.xprintf (F("  State   = "));
  Cli.xputs   (stateText ());
  Cli.xprintf (F("  MOSFET  = %u\r\n"), G.mosfet);
  Cli.xprintf (F("  I_adc   = %u\r\n"), G.iAdcVal);
  Cli.xprintf (F("  L_adc_h = %u\r\n"), G.levelAdcValH);
  Cli.xprintf (F("  L_adc_l = %u\r\n"), G.levelAdcValL);
  Cli.xprintf (F("  L_adc   = %u\r\n"), G.levelAdcVal);
  Serial.println ("");
  return 0;
}


/*
 * CLI command for displaying the system configuration: calibration data and settings
 */
int cmdRom (int argc, char **argv) {
  Cli.xprintf (F("System configuration:\r\n"));
  Cli.xprintf (F("  I_dry       = %u\r\n"), Nvm.iDry);
  Cli.xprintf (F("  I_pump      = %u\r\n"), Nvm.iPump);
  Cli.xprintf (F("  I_thr_dry   = %u\r\n"), G.iThrDry);
  Cli.xprintf (F("  I_frost     = %u\r\n"), Nvm.iFrost);
  Cli.xprintf (F("  Trace level = %u\r\n"), Nvm.traceLevel);
  printVersion (2);
  Serial.println ("");
  return 0;
}


/*
 * CLI command for printing all NVM values, or for printing or setting one of them
 */
int cmdSetNvm (int argc, char **argv) {
  const uint16_t count = sizeof (Nvm) / sizeof (Nvm.iDry);
  uint16_t *ptr  = (uint16_t *)&Nvm;
  uint16_t first = 0;
  uint16_t last  = count - 1;
  if (argc > 1) {
    first = last = atoi (argv[1]);
    if (first >= count) return 1;
  }
  if (argc > 2) ptr[first] = atoi (argv[2]);
  for (uint16_t idx = first; idx <= last; idx++) {
    Cli.xprintf (F("Nvm[%u] = %u\r\n"), idx, ptr[idx]);
  }
  Serial.println ("");
  // Only after setting a value: validating the calibration data could end a running calibration
  if (argc > 2) nvmWrite ();
  return 0;
}


/*
 * CLI command for printing or setting the frost protection threshold, an invalid value
 * selects the default
 */
int cmdSetFrost (int argc, char **argv) {
  if (argc > 1) {
    Nvm.iFrost = atoi (argv[1]);
    if (Nvm.iFrost < ADC_I_FROST_MIN || Nvm.iFrost > ADC_I_FROST_MAX) Nvm.iFrost = ADC_I_FROST_DEFAULT;
    // Not nvmWrite (): validating the calibration data here could end a running calibration
    eepromWrite (0x0, (uint8_t*)&Nvm, sizeof (Nvm));
  }
  Cli.xprintf (F("I_frost = %u\r\n"), Nvm.iFrost);
  Serial.println ("");
  return 0;
}


/*
 * CLI command for printing the trace log, all messages or only the latest ones
 */
int cmdTrace (int argc, char **argv) {
  Serial.println (F("Trace log:"));
  if (argc > 1) Trace.dump (atoi (argv[1]));
  else          Trace.dump ();
  return 0;
}


/*
 * CLI command for printing or setting the trace level
 */
int cmdTraceLvl (int argc, char **argv) {
  if (argc > 1) {
    Nvm.traceLevel = atoi (argv[1]);
    if (Nvm.traceLevel > TRACE_LEVEL_MAX) Nvm.traceLevel = TRACE_LEVEL_DEFAULT;
    // Not nvmWrite (): validating the calibration data here could end a running calibration
    eepromWrite (0x0, (uint8_t*)&Nvm, sizeof (Nvm));
  }
  Cli.xprintf (F("Trace level = %u\r\n"), Nvm.traceLevel);
  Serial.println ("");
  return 0;
}


/*
 * Print version info
 */
#define STRINGIFY(x) #x
#define QUOTE(x) STRINGIFY(x)
void printVersion (uint8_t indent)
{
  for (uint8_t i = 0; i < indent; i++) {
    Serial.print(" ");
  }
  Serial.println(F("V " QUOTE(VERSION_MAJOR) "." QUOTE(VERSION_MINOR) "." QUOTE(VERSION_MAINT)));
}


