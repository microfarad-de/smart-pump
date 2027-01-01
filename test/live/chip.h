/*
 * Smart Water Pump interactive simulator: pump chip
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

#ifndef __CHIP_H
#define __CHIP_H

#include <stdint.h>

void chip_start (void);                        // start the chip and connect it to the board, call after board_init ()
int  chip_run_until (uint64_t cycle);          // board_run_until () including the timer of the chip
void chip_button (const char *pin, int down);  // push button to ground at a pin of the chip
int  chip_out (const char *pin);               // level of an output pin of the chip

#endif // __CHIP_H
