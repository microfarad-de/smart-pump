/*
 * Smart Water Pump interactive simulator: model of the pump and the level probe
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

#ifndef __PUMP_H
#define __PUMP_H

#include <stdint.h>

/* Conditions: the pump runs dry, the pump is stalled (e.g. frozen), the tank is full */
enum { PUMP_DRY, PUMP_FROST, PUMP_FULL, PUMP_CONDITIONS };

void pump_init (void);                 // connect the model to the board, call after board_init ()
int  pump_run_until (uint64_t cycle);  // board_run_until () with the model
void pump_toggle (int condition);      // turn a condition on or off, dry and frost turn each other off
int  pump_condition (int condition);   // condition is on

#endif // __PUMP_H
