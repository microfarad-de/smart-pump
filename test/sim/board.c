/*
 * Smart Water Pump system test harness: simulated board
 *
 * Pin mapping (see smart-pump.ino and doc/schematic.png):
 *   D8  = PB0  level probe pulse, through R1/R2 and C3 to the probe
 *   D9  = PB1  gate of the pump MOSFET
 *   D10 = PB2  status LED
 *   D11 = PB3  push button to ground (internal pull-up)
 *   A2         pump current (shunt voltage), internal 1.1 V reference
 *   A3         level probe voltage, internal 1.1 V reference
 *   D0/D1      serial port (115200 baud)
 *
 * The analog inputs follow the outputs: the pump only draws current while the MOSFET
 * is on, and the probe voltage depends on the probe pulse.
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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim.h"
#include "sim_elf.h"
#include "sim_cycle_timers.h"
#include "avr_ioport.h"
#include "avr_uart.h"
#include "avr_adc.h"
#include "avr_eeprom.h"

#define EEPROM_SIZE   1024
#define BUTTON_BIT    3        // D11 = PB3
#define ADC_CURRENT   2        // A2
#define ADC_LEVEL     3        // A3
#define ADC_REF_MV    1100     // internal reference
#define ADC_MAX       1023
#define SERIAL_BYTE_CYCLES (SIM_FREQUENCY / 5000)  // 0.2 ms per input byte, slower than 115200 baud

/* ATmega328P registers in the data space */
#define REG_DDRB      0x24
#define REG_PORTB     0x25
#define REG_DDRC      0x27
#define REG_DDRD      0x2A
#define REG_EECR      0x3F
#define REG_WDTCSR    0x60

/* Simulator and time */
static avr_t   *avr;
static uint64_t cycleOffset;      // simulated cycles before the last reset (avr_reset clears avr->cycle)
static uint64_t lastCycle;        // avr->cycle after the previous instruction, to detect a reset
static int      resets, expectedResets;  // all resets, and those caused by board_reboot()
static uint64_t sleepCycles;      // cycles spent asleep
static long     eepromWrites, eepromWritesPumping;  // bytes written since power-up, and those with the MOSFET on
static int      eepromBusy;       // a byte was being programmed after the previous instruction
static uint16_t millisAddr;      // RAM address of the Arduino core's millis () counter, 0 if unknown
static elf_firmware_t fw;         // firmware with its symbols

/* Inputs, re-applied after every reset (avr_reset clears the simulated peripherals) */
static int      buttonPressed;
static int      currentOn, currentOff;  // ADC counts on A2 with the MOSFET on / off
static int      levelHigh, levelLow;    // ADC counts on A3 with the probe pulse high / low
static void   (*analogHook) (void);     // sets the analog inputs instead of the values above, NULL: not used

/* Outputs, see enum OUT_... (the value is the port B bit) */
typedef struct {
  int      level;
  uint64_t edgeCycle;             // cycle of the last edge
  uint64_t onCycles, offCycles;   // durations of the last complete high and low phases
  long     starts;                // rising edges since power-up
} Output;
static Output   outputs[OUT_COUNT];
static const int outBit[OUT_COUNT] = { 0, 1, 2 };  // D8, D9, D10
static uint8_t  lastDriven;       // port B outputs that were high after the previous instruction

/* Serial port */
static char    *serialOut;        // everything the firmware sent, NUL terminated
static size_t   serialLen, serialCap;
static char     serialIn[256];    // bytes queued for the firmware
static size_t   serialInHead, serialInTail;
static int      serialFeeding;    // feeder cycle timer registered


/* Simulated time since power-up, continuing across resets */
uint64_t board_cycle (void) { return cycleOffset + avr->cycle; }
uint64_t board_ms (void)    { return board_cycle () / (SIM_FREQUENCY / 1000); }

/* End-of-scenario invariant (checked by scenario.c) */
int      board_unexpected_resets (void) { return resets - expectedResets; }

uint64_t board_sleep_cycles (void) { return sleepCycles; }


/* Called by simavr for every byte the firmware transmits on the serial port */
static void uartHook (struct avr_irq_t *irq, uint32_t value, void *param) {
  (void)irq;
  (void)param;
  if (serialLen + 2 > serialCap) {
    serialCap *= 2;
    serialOut = realloc (serialOut, serialCap);
    if (!serialOut) { fprintf (stderr, "out of memory\n"); exit (2); }
  }
  serialOut[serialLen++] = (char)value;
  serialOut[serialLen] = 0;
}


/*
 * Cycle timer: hand the next queued byte to the UART receiver, one byte per
 * SERIAL_BYTE_CYCLES. Returns the absolute cycle of the next call, 0 when the
 * queue is empty.
 */
static avr_cycle_count_t serialFeed (avr_t *a, avr_cycle_count_t when, void *param) {
  (void)param;
  if (serialInHead == serialInTail) {
    serialFeeding = 0;
    return 0;
  }
  avr_raise_irq (avr_io_getirq (a, AVR_IOCTL_UART_GETIRQ ('0'), UART_IRQ_INPUT), (uint8_t)serialIn[serialInTail]);
  serialInTail = (serialInTail + 1) % sizeof serialIn;
  return when + SERIAL_BYTE_CYCLES;
}


/* Start the serial feeder if bytes are queued and it is not running */
static void serialStart (void) {
  if (serialFeeding || serialInHead == serialInTail) return;
  serialFeeding = 1;
  avr_cycle_timer_register (avr, SERIAL_BYTE_CYCLES, serialFeed, NULL);
}


/*
 * Replaces simavr's default sleep callback, which waits in real time until the wall
 * clock catches up with the simulated time. The firmware sleeps between Timer0 ticks
 * (SLEEP_MODE_IDLE): only count the time asleep and return at once.
 */
static void noSleep (avr_t *a, avr_cycle_count_t howLong) {
  (void)a;
  sleepCycles += howLong;
}


/* Apply a voltage of the given ADC counts (internal reference) to an analog input */
static void applyAdc (int channel, int counts) {
  // rounded up to the next mV, which simavr converts back to exactly this count
  uint32_t mv = ((uint32_t)counts * ADC_REF_MV + ADC_MAX - 1) / ADC_MAX;
  avr_raise_irq (avr_io_getirq (avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC0 + channel), mv);
}


/* Analog inputs as they result from the current state of the outputs */
static void applyAnalog (void) {
  if (analogHook) { analogHook (); return; }
  applyAdc (ADC_CURRENT, outputs[OUT_PUMP].level ? currentOn : currentOff);
  applyAdc (ADC_LEVEL, outputs[OUT_LEVEL_PULSE].level ? levelHigh : levelLow);
}


/*
 * Drive the button input D11. Pressed: the pin is connected to ground. Released: it
 * floats and only the firmware's pull-up makes it read high. simavr re-applies an
 * internal pull-up on every PORTB write (LED, MOSFET, probe pulse), so the low level
 * is set as an "external" pin state, which simavr keeps.
 */
static void applyButton (void) {
  avr_ioport_external_t ext = { .name = 'B', .mask = buttonPressed ? (1 << BUTTON_BIT) : 0, .value = 0 };
  avr_ioctl (avr, AVR_IOCTL_IOPORT_SET_EXTERNAL ('B'), &ext);
  int pullup = (avr->data[REG_PORTB] >> BUTTON_BIT) & 1;
  avr_raise_irq (avr_io_getirq (avr, AVR_IOCTL_IOPORT_GETIRQ ('B'), BUTTON_BIT), buttonPressed ? 0 : pullup);
}


/*
 * Record the edges of the outputs after an instruction. A pin counts as high if it is
 * driven high (DDRB and PORTB set). The MOSFET gate must not have a pull-up either (with
 * R5 it lifts the gate close to the threshold voltage), so there PORTB alone counts.
 * The analog inputs follow the outputs.
 */
static void trackOutputs (void) {
  uint8_t driven = avr->data[REG_PORTB] & (avr->data[REG_DDRB] | (1 << outBit[OUT_PUMP]));
  if (driven == lastDriven) return;
  lastDriven = driven;
  uint64_t c = board_cycle ();
  for (int i = 0; i < OUT_COUNT; i++) {
    Output *o = &outputs[i];
    int now = (driven >> outBit[i]) & 1;
    if (now == o->level) continue;
    if (now) { o->offCycles = c - o->edgeCycle; o->starts++; }
    else       o->onCycles  = c - o->edgeCycle;
    o->edgeCycle = c;
    o->level = now;
  }
  applyAnalog ();
}


/* Count the EEPROM bytes written: EEPE is set for the programming time of each byte */
static void trackEeprom (void) {
  int busy = (avr->data[REG_EECR] >> 1) & 1;
  if (busy && !eepromBusy) {
    eepromWrites++;
    if (outputs[OUT_PUMP].level) eepromWritesPumping++;
  }
  eepromBusy = busy;
}

long board_eeprom_writes (int pumping) {
  return pumping ? eepromWritesPumping : eepromWrites;
}


/*
 * Drive the inputs with the stored values and restart the serial feeder. Needed after
 * every reset: avr_reset() clears the simulated port inputs and the cycle timers.
 */
static void applyInputs (void) {
  trackOutputs ();
  applyAnalog ();
  applyButton ();
  serialFeeding = 0;
  serialStart ();
}


/*
 * Create a fresh ATmega328P at 16 MHz, load the firmware ELF into its flash, hook the
 * serial port and apply the idle inputs: button released, dry level probe, normal pump
 * current. EEPROM starts erased (0xFF), i.e. not calibrated. Called once per scenario
 * (each in its own process).
 * Returns 0 on success, -1 if the ELF cannot be read or simavr lacks the core.
 */
int board_init (const char *elfPath) {
  memset (&fw, 0, sizeof fw);
  if (elf_read_firmware (elfPath, &fw)) {
    fprintf (stderr, "cannot read firmware %s\n", elfPath);
    return -1;
  }
  avr = avr_make_mcu_by_name ("atmega328p");
  if (!avr) {
    fprintf (stderr, "simavr has no atmega328p core\n");
    return -1;
  }
  avr_init (avr);
  avr->sleep = noSleep;
  avr->log = LOG_WARNING;
  avr_load_firmware (avr, &fw);
  for (uint32_t i = 0; i < fw.symbolcount; i++) {
    if (!strcmp (fw.symbol[i]->symbol, "timer0_millis")) millisAddr = (uint16_t)fw.symbol[i]->addr;
  }
  avr->frequency = SIM_FREQUENCY;
  avr->vcc = avr->avcc = avr->aref = 5000;

  avr_irq_register_notify (avr_io_getirq (avr, AVR_IOCTL_UART_GETIRQ ('0'), UART_IRQ_OUTPUT), uartHook, NULL);

  // keep simavr from echoing the serial output to the console
  uint32_t flags = 0;
  avr_ioctl (avr, AVR_IOCTL_UART_GET_FLAGS ('0'), &flags);
  flags &= ~AVR_UART_FLAG_STDIO;
  avr_ioctl (avr, AVR_IOCTL_UART_SET_FLAGS ('0'), &flags);

  serialCap = 65536;
  serialOut = malloc (serialCap);
  if (!serialOut) return -1;
  serialOut[0] = 0;
  currentOn = 600;
  levelHigh = 920;
  applyInputs ();
  return 0;
}


/*
 * Simulate until board_cycle() reaches cycle; avr_run() executes one instruction (or one
 * sleep step) per call and runs the cycle timers (peripherals, serial feeder) due by then.
 * A reset is detected by avr->cycle going backwards: the cycle count is carried over
 * so the simulated time keeps increasing, and the inputs are applied again.
 * Returns 0, or -1 if the CPU crashed or stopped.
 */
int board_run_until (uint64_t cycle) {
  while (board_cycle () < cycle) {
    int state = avr_run (avr);
    if (state == cpu_Done || state == cpu_Crashed) {
      fprintf (stderr, "    CPU stopped (state %d) at %.3f s, pc 0x%04x\n",
               state, board_cycle () / (double)SIM_FREQUENCY, avr->pc);
      return -1;
    }
    if (avr->cycle < lastCycle) {  // avr_reset() sets the cycle counter to 0 (watchdog)
      cycleOffset += lastCycle;
      resets++;
      applyInputs ();
    }
    lastCycle = avr->cycle;
    trackOutputs ();
    trackEeprom ();
  }
  return 0;
}


/*
 * Set the millis () counter so that it rolls over to 0 in ms milliseconds, as it does after
 * 49.7 days. The counter is changed while the CPU sleeps, when no code is using it.
 * Returns 0 ok, -1 counter not found in the ELF, CPU stopped or not sleeping within 100 ms.
 */
int board_millis_rollover (uint32_t ms) {
  uint64_t end = board_cycle () + SIM_FREQUENCY / 10;
  if (!millisAddr) return -1;
  while (avr->state != cpu_Sleeping) {
    if (board_cycle () >= end || board_run_until (board_cycle () + 1)) return -1;
  }
  uint32_t value = 0u - ms;
  for (int i = 0; i < 4; i++) avr->data[millisAddr + i] = (uint8_t)(value >> (8 * i));
  return 0;
}


/* Push button SW1 */
void board_button (int pressed) {
  buttonPressed = pressed;
  applyButton ();
}


/* Pump current in ADC counts, with the MOSFET on and off */
void board_current (int on, int off) {
  currentOn = on;
  currentOff = off;
  applyAnalog ();
}


/* Level probe voltage in ADC counts, with the probe pulse high and low */
void board_level (int high, int low) {
  levelHigh = high;
  levelLow = low;
  applyAnalog ();
}


/* Outputs */
int board_out (int out) {
  return outputs[out].level;
}

uint64_t board_out_ms_since_edge (int out) {
  return (board_cycle () - outputs[out].edgeCycle) / (SIM_FREQUENCY / 1000);
}

void board_out_phases (int out, uint64_t *onMs, uint64_t *offMs) {
  *onMs  = outputs[out].onCycles  / (SIM_FREQUENCY / 1000);
  *offMs = outputs[out].offCycles / (SIM_FREQUENCY / 1000);
}

long board_pump_starts (void) {
  return outputs[OUT_PUMP].starts;
}


/* Queue a command line for the firmware's serial input, terminated with CR LF */
void board_serial_send (const char *line) {
  char buf[200];
  snprintf (buf, sizeof buf, "%s\r\n", line);
  for (const char *p = buf; *p; p++) {
    size_t next = (serialInHead + 1) % sizeof serialIn;
    if (next == serialInTail) break;  // queue full: drop the rest
    serialIn[serialInHead] = *p;
    serialInHead = next;
  }
  serialStart ();
}


/* Serial output: everything the firmware sent since power-up, and its current length */
size_t board_serial_mark (void) {
  return serialLen;
}

const char *board_serial_output (void) {
  return serialOut;
}


/*
 * Find the DDRx address and bit of an Arduino pin:
 * D0..D7 = PD0..7, D8..D13 = PB0..5, A0..A5 = PC0..5 (A6/A7 are analog only).
 * Returns 0, or -1 for an unknown pin name.
 */
static int pinLookup (const char *pin, int *ddr, int *bit) {
  char *end;
  long n = strtol (pin[0] ? pin + 1 : pin, &end, 10);
  if (!pin[0] || !pin[1] || *end || n < 0) return -1;
  if (pin[0] == 'D' && n <= 7)       { *ddr = REG_DDRD; *bit = (int)n; }
  else if (pin[0] == 'D' && n <= 13) { *ddr = REG_DDRB; *bit = (int)n - 8; }
  else if (pin[0] == 'A' && n <= 5)  { *ddr = REG_DDRC; *bit = (int)n; }
  else return -1;
  return 0;
}


/* Level of the pin's PORTx bit, which follows DDRx in the data space; -1 for an unknown pin */
int board_pin_high (const char *pin) {
  int ddr, bit;
  if (pinLookup (pin, &ddr, &bit)) return -1;
  return (avr->data[ddr + 1] >> bit) & 1;
}


/* Pin configuration: PIN_INPUT, PIN_INPUT_PULLUP, PIN_OUTPUT, or -1 for an unknown pin */
int board_pin_mode (const char *pin) {
  int ddr, bit;
  if (pinLookup (pin, &ddr, &bit)) return -1;
  if ((avr->data[ddr] >> bit) & 1) return PIN_OUTPUT;
  return board_pin_high (pin) ? PIN_INPUT_PULLUP : PIN_INPUT;
}


/* Nominal watchdog timeout from WDTCSR (16 ms << prescaler, 9 = "8 s"); 0 if resets are off */
int board_watchdog_ms (void) {
  uint8_t v = avr->data[REG_WDTCSR];
  if (!(v & 0x08)) return 0;                     // WDE
  return 16 << ((v & 7) | ((v >> 2) & 8));       // WDP3 is bit 5
}


/* Pointer into the live simulated EEPROM (writes take effect at once); NULL on error */
static uint8_t *eepromLive (void) {
  avr_eeprom_desc_t d = { .ee = NULL, .offset = 0, .size = EEPROM_SIZE };
  if (avr_ioctl (avr, AVR_IOCTL_EEPROM_GET, &d) != 0) return NULL;
  return d.ee;
}


uint8_t *board_eeprom (void) {
  return eepromLive ();
}


/* Let hook set the analog inputs with board_analog (), e.g. from a model of the circuit */
void board_analog_hook (void (*hook) (void)) {
  analogHook = hook;
  applyAnalog ();
}


/* Voltage at an analog input */
void board_analog (int channel, float volts) {
  avr_raise_irq (avr_io_getirq (avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC0 + channel), (uint32_t)(volts * 1000 + 0.5f));
}


/* RAM address of a global variable of the firmware, -1 if the ELF has no such symbol */
int board_symbol (const char *name) {
  for (uint32_t i = 0; i < fw.symbolcount; i++) {
    if (!strcmp (fw.symbol[i]->symbol, name)) return (uint16_t)fw.symbol[i]->addr;
  }
  return -1;
}


/* 16 bit value in the RAM of the firmware */
uint16_t board_ram16 (int address) {
  return (uint16_t)(avr->data[address] | (avr->data[address + 1] << 8));
}


/*
 * Address and size of a setting in EEPROM; NULL if unknown. Update it when Nvm or the
 * trace log changes (smart-pump.ino):
 * - fields of the Nvm struct at address 0, 2 bytes each, little endian, no CRC
 * - trace level, 1 byte behind the trace log of the Trace library: start address 64, index
 *   (2 bytes), 200 messages (4 bytes each), wrap-around count (2 bytes)
 */
static uint8_t *nvmField (const char *name, int *size) {
  static const struct { const char *name; int addr; int size; } fields[] = {
    { "iDry", 0, 2 }, { "iPump", 2, 2 }, { "iFrost", 4, 2 }, { "reserved", 6, 2 },
    { "traceLevel", 64 + 2 + 200 * 4 + 2, 1 },
  };
  uint8_t *ee = eepromLive ();
  for (size_t i = 0; ee && i < sizeof fields / sizeof fields[0]; i++) {
    if (strcmp (fields[i].name, name)) continue;
    *size = fields[i].size;
    return ee + fields[i].addr;
  }
  return NULL;
}


/* Patch a setting in EEPROM; the firmware reads it at boot only. 0 ok, -1 unknown name */
int board_nvm_write (const char *name, uint16_t value) {
  int size;
  uint8_t *p = nvmField (name, &size);
  if (!p) return -1;
  p[0] = (uint8_t)value;
  if (size == 2) p[1] = (uint8_t)(value >> 8);
  return 0;
}


/* Read a setting from EEPROM. 0 ok, -1 unknown name */
int board_nvm_read (const char *name, uint16_t *value) {
  int size;
  uint8_t *p = nvmField (name, &size);
  if (!p) return -1;
  *value = (uint16_t)(size == 2 ? p[0] | (p[1] << 8) : p[0]);
  return 0;
}


/*
 * Power-on reset that keeps the EEPROM (scenario command "reboot"). avr_reset() clears
 * the cycle counter, IO registers and cycle timers; the EEPROM is saved and restored
 * around it to be safe, and the reset is counted as expected (not a watchdog or crash).
 */
void board_reboot (void) {
  uint8_t buf[EEPROM_SIZE];
  uint8_t *ee = eepromLive ();
  if (ee) memcpy (buf, ee, EEPROM_SIZE);
  cycleOffset += avr->cycle;
  expectedResets++;
  resets++;
  avr_reset (avr);
  lastCycle = avr->cycle;
  ee = eepromLive ();
  if (ee) memcpy (ee, buf, EEPROM_SIZE);
  applyInputs ();
}
