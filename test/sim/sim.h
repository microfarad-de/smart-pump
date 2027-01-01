/*
 * Smart Water Pump system test harness: shared declarations
 *
 * The harness runs the unmodified firmware ELF on a simulated ATmega328P
 * (simavr) and models the hardware around it:
 *   board.c    - simavr setup, pump and its current, level probe, button, LED, serial port, EEPROM
 *   scenario.c - scenario file parser and runner (main)
 *
 * This source file is part of the Smart Water Pump Arduino firmware
 * found under http://www.github.com/microfarad-de/smart-pump
 *
 * Copyright (C) 2026 Karim Hraibi (khraibi at gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef __SIM_H
#define __SIM_H

#include <stdint.h>
#include <stddef.h>
#include "sim_avr.h"

#define SIM_FREQUENCY 16000000UL  // ATmega328P clock (BOARD_SUB = 16MHzatmega328 in the Makefile)

/* Digital outputs of the firmware, all on port B */
enum { OUT_LEVEL_PULSE, OUT_PUMP, OUT_LED, OUT_COUNT };

/* ---- board.c ---- */
int         board_init (const char *elfPath);          // fresh chip with the firmware loaded; 0 on success
uint64_t    board_cycle (void);                        // simulated CPU cycles since power-up (across resets)
uint64_t    board_ms (void);                           // simulated milliseconds since power-up
int         board_run_until (uint64_t cycle);          // simulate up to board_cycle () == cycle; 0 ok, -1 CPU crashed or stopped
void        board_button (int pressed);                // push button: 1 = D11 connected to ground
void        board_current (int on, int off);           // pump current (ADC counts) with the MOSFET on and off
void        board_level (int high, int low);           // level probe (ADC counts) with the probe pulse high and low
int         board_out (int out);                       // output is driven high now
uint64_t    board_out_ms_since_edge (int out);         // time since the last edge (ms)
void        board_out_phases (int out, uint64_t *onMs, uint64_t *offMs);  // durations of the last complete high and low phases
long        board_pump_starts (void);                  // times the MOSFET was switched on since power-up
void        board_serial_send (const char *line);      // queue a line (plus CR LF) for the serial input
size_t      board_serial_mark (void);                  // current end of the serial output
const char *board_serial_output (void);                // all serial output since power-up (NUL terminated)
enum { PIN_INPUT, PIN_INPUT_PULLUP, PIN_OUTPUT };
int         board_pin_mode (const char *pin);          // D0..D13, A0..A5: PIN_INPUT/_PULLUP/_OUTPUT, -1 unknown
int         board_pin_high (const char *pin);          // PORTx bit of the pin
int         board_watchdog_ms (void);                  // nominal watchdog reset timeout, 0 if it is off
uint64_t    board_sleep_cycles (void);                 // CPU cycles spent asleep since power-up
long        board_eeprom_writes (int pumping);         // EEPROM bytes written since power-up; pumping: only those with the MOSFET on
int         board_nvm_write (const char *name, uint16_t value);  // patch an Nvm field in EEPROM (0 ok)
int         board_nvm_read (const char *name, uint16_t *value);  // read an Nvm field from EEPROM (0 ok)
int         board_millis_rollover (uint32_t ms);       // let millis () roll over in ms milliseconds (0 ok)
void        board_reboot (void);                       // power-on reset keeping the EEPROM
int         board_unexpected_resets (void);            // resets other than board_reboot () (watchdog, crash)

/* Only used by the interactive simulator (test/live) */
#define     BOARD_EEPROM_SIZE 1024
enum { ANALOG_CURRENT = 2, ANALOG_LEVEL = 3 };         // A2, A3
void        board_analog_hook (void (*hook)(void));    // called after every output edge and reset, sets the analog inputs instead of board_current/_level
void        board_analog (int channel, float volts);   // voltage at an analog input
uint8_t    *board_eeprom (void);                       // live EEPROM content, NULL on error
int         board_symbol (const char *name);           // RAM address of a firmware variable, -1 unknown
uint16_t    board_ram16 (int address);                 // 16 bit value in RAM

#endif // __SIM_H
