/*
 * Smart Water Pump interactive simulator: model of the pump and the level probe
 *
 * Generates the two analog inputs of the firmware from its outputs (test/sim/board.c):
 * the pump current flows while the MOSFET is on, and the level voltage follows the probe
 * pulse through the circuit in doc/schematic.png.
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

#include <math.h>
#include "../sim/sim.h"
#include "pump.h"

// Voltage at the current sense input in V: pump current * 0.25 ohm, see the table in the
// main README.md. The firmware measures against 1.1 V: counts = V / 1.1 * 1024
#define CURRENT_PUMP    0.925f  // 3.7 A, 861 counts
#define CURRENT_DRY     0.15f   // 0.6 A, 139 counts
#define CURRENT_FROST   1.25f   // 5 A, above the ADC maximum: 1023 counts

// Level probe circuit:
//
//   probe pulse (D8) --- R1 ---+--- level input (A3)
//                              |
//                              +--- R2 --- GND
//                              |
//                              +--- C3 --- probe resistance --- GND
#define VCC             5.0f
#define R1              1.0e6f
#define R2              270.0e3f
#define C3              470.0e-9f
#define PROBE_EMPTY     2.8e6f  // Dry probe in ohm, chosen for the 920 counts measured on the real board
#define PROBE_FULL      10.0e3f // Probe in water in ohm, assumption

#define STEP_CYCLES     (SIM_FREQUENCY / 1000)  // Time step for updating the level voltage: 1 ms

static int      conditions[PUMP_CONDITIONS];
static int      pulseHigh;   // state of the probe pulse since the last update
static float    capVolts;    // voltage across C3
static uint64_t lastCycle;   // time of the last update
static uint64_t nextStep;    // time of the next periodic update


/* Set the current input according to the MOSFET and the conditions */
static void updateCurrent (void) {
  float volts = 0;
  if (board_out (OUT_PUMP)) {
    if      (conditions[PUMP_FROST]) volts = CURRENT_FROST;
    else if (conditions[PUMP_DRY])   volts = CURRENT_DRY;
    else                             volts = CURRENT_PUMP;
  }
  board_analog (ANALOG_CURRENT, volts);
}


/*
 * Calculate the level voltage. R1 and R2 act as a source with the voltage source and the
 * resistance rSource, which charges C3 through the probe resistance.
 * Call it before changing the tank condition: the time since the last call is
 * calculated with the old probe resistance.
 */
static void updateLevel (void) {
  const float rSource = R1 * R2 / (R1 + R2);
  const float high    = VCC * R2 / (R1 + R2);
  float rProbe  = conditions[PUMP_FULL] ? PROBE_FULL : PROBE_EMPTY;
  float source  = pulseHigh ? high : 0;
  float seconds = (float)(board_cycle () - lastCycle) / SIM_FREQUENCY;

  // Charge C3 with the state of the pulse since the last call
  capVolts += (source - capVolts) * (1 - expf (-seconds / ((rSource + rProbe) * C3)));
  lastCycle = board_cycle ();

  // Input voltage with the present state of the pulse
  pulseHigh = board_out (OUT_LEVEL_PULSE);
  source    = pulseHigh ? high : 0;
  board_analog (ANALOG_LEVEL, capVolts + (source - capVolts) * rProbe / (rSource + rProbe));
}


/* Called by board.c after every edge of a firmware output and after a reset */
static void updateAll (void) {
  updateCurrent ();
  updateLevel ();
}


void pump_init (void) {
  lastCycle = board_cycle ();
  nextStep  = lastCycle + STEP_CYCLES;
  board_analog_hook (updateAll);
}


int pump_run_until (uint64_t cycle) {
  while (nextStep <= cycle) {
    if (board_run_until (nextStep)) return -1;
    updateLevel ();
    nextStep += STEP_CYCLES;
  }
  return board_run_until (cycle);
}


void pump_toggle (int condition) {
  updateLevel ();
  conditions[condition] = !conditions[condition];
  // A pump cannot run dry and be stalled at the same time: the latest one wins
  if (conditions[condition]) {
    if (condition == PUMP_DRY)   conditions[PUMP_FROST] = 0;
    if (condition == PUMP_FROST) conditions[PUMP_DRY]   = 0;
  }
  updateAll ();
}


int pump_condition (int condition) {
  return conditions[condition];
}
