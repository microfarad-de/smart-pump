/*
 * Smart Water Pump interactive simulator: Wokwi chip API on the host
 *
 * The part of the Wokwi chip API that wokwi/pump.chip.c uses, implemented in chip.c.
 * It allows to compile the chip for the simavr based simulator.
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

#ifndef __WOKWI_API_H
#define __WOKWI_API_H

#include <stdbool.h>
#include <stdint.h>

enum { LOW, HIGH };
enum { INPUT, OUTPUT, INPUT_PULLUP, INPUT_PULLDOWN, ANALOG, OUTPUT_LOW = 16, OUTPUT_HIGH };
enum { RISING = 1, FALLING, BOTH };

typedef int32_t pin_t;

typedef struct {
  void *user_data;
  uint32_t edge;
  void (*pin_change) (void *user_data, pin_t pin, uint32_t value);
} pin_watch_config_t;

typedef struct {
  void *user_data;
  void (*callback) (void *user_data);
} timer_config_t;

#define timer_t chip_timer_t  // POSIX also has a timer_t
typedef uint32_t timer_t;

void     chip_init (void);  // implemented by the chip

pin_t    pin_init (const char *name, uint32_t mode);
uint32_t pin_read (pin_t pin);
void     pin_write (pin_t pin, uint32_t value);
bool     pin_watch (pin_t pin, const pin_watch_config_t *config);
void     pin_dac_write (pin_t pin, float voltage);
timer_t  timer_init (const timer_config_t *config);
void     timer_start (timer_t timer, uint32_t micros, bool repeat);
uint64_t get_sim_nanos (void);

#endif // __WOKWI_API_H
