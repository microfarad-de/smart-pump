/*
 * Smart Water Pump interactive simulator: runs the Wokwi chip wokwi/pump.chip.c
 *
 * Implements the Wokwi chip API and connects the pins of the chip to the simulated
 * board (test/sim/board.c): MOSFET and PULSE are outputs of the firmware, CURRENT and
 * LEVEL its analog inputs. The buttons and LEDs of the chip belong to the user interface.
 *
 * This source file is part of the Smart Water Pump Arduino firmware
 * found under http://www.github.com/microfarad-de/smart-pump
 *
 * Copyright (C) 2027 Karim Hraibi (khraibi at gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../sim/sim.h"
#include "wokwi-api.h"
#include "chip.h"

#define MAX_PINS 16

static struct {
  const char        *name;
  uint32_t           value;    // digital level
  float              volts;    // analog output
  pin_watch_config_t watch;
} pins[MAX_PINS];
static int            pinCount;
static timer_config_t timer;
static uint64_t       timerCycles, timerNext;  // period and next call in CPU cycles, period 0: stopped


/* Find a pin of the chip, a wrong name is a programming error */
static pin_t pinFind (const char *name) {
  for (int i = 0; i < pinCount; i++) {
    if (!strcmp (pins[i].name, name)) return i;
  }
  fprintf (stderr, "the chip has no pin %s\n", name);
  exit (2);
}


/* Change the level of an input pin and report the edge to the chip */
static void pinSet (pin_t pin, uint32_t value) {
  if (pins[pin].value == value) return;
  pins[pin].value = value;
  if (pins[pin].watch.pin_change && (pins[pin].watch.edge & (value ? RISING : FALLING))) {
    pins[pin].watch.pin_change (pins[pin].watch.user_data, pin, value);
  }
}


/* ---- Wokwi chip API ---- */

pin_t pin_init (const char *name, uint32_t mode) {
  if (pinCount == MAX_PINS) {
    fprintf (stderr, "too many chip pins\n");
    exit (2);
  }
  pins[pinCount].name  = name;
  pins[pinCount].value = mode == INPUT_PULLUP || mode == OUTPUT_HIGH;
  return pinCount++;
}

uint32_t pin_read (pin_t pin) {
  return pins[pin].value;
}

void pin_write (pin_t pin, uint32_t value) {
  pins[pin].value = value;
}

bool pin_watch (pin_t pin, const pin_watch_config_t *config) {
  pins[pin].watch = *config;
  return true;
}

void pin_dac_write (pin_t pin, float voltage) {
  pins[pin].volts = voltage;
  board_analog (!strcmp (pins[pin].name, "CURRENT") ? ANALOG_CURRENT : ANALOG_LEVEL, voltage);
}

/* Only one timer, the chip needs no more */
timer_t timer_init (const timer_config_t *config) {
  timer = *config;
  return 0;
}

/* Only repeating timers */
void timer_start (timer_t id, uint32_t micros, bool repeat) {
  (void)id;
  (void)repeat;
  timerCycles = (uint64_t)micros * (SIM_FREQUENCY / 1000000);
  timerNext   = board_cycle () + timerCycles;
}

uint64_t get_sim_nanos (void) {
  return board_cycle () * 1000 / (SIM_FREQUENCY / 1000000);
}


/* ---- Connection to the board ---- */

/*
 * Called by board.c after every edge of a firmware output and after a reset, which
 * clears the analog inputs of simavr: write them again even if the chip did not
 */
static void onOutputs (void) {
  pinSet (pinFind ("MOSFET"), (uint32_t)board_out (OUT_PUMP));
  pinSet (pinFind ("PULSE"), (uint32_t)board_out (OUT_LEVEL_PULSE));
  board_analog (ANALOG_CURRENT, pins[pinFind ("CURRENT")].volts);
  board_analog (ANALOG_LEVEL, pins[pinFind ("LEVEL")].volts);
}

void chip_start (void) {
  chip_init ();
  board_analog_hook (onOutputs);
}

int chip_run_until (uint64_t cycle) {
  while (timerCycles && timerNext <= cycle) {
    if (board_run_until (timerNext)) return -1;
    timer.callback (timer.user_data);
    timerNext += timerCycles;
  }
  return board_run_until (cycle);
}

void chip_button (const char *pin, int down) {
  pinSet (pinFind (pin), down ? LOW : HIGH);
}

int chip_out (const char *pin) {
  return (int)pins[pinFind (pin)].value;
}
