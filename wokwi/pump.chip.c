/*
 * Wokwi custom chip: water pump, current shunt and tank level probe
 *
 * Lets the unmodified firmware run in Wokwi. The chip sees the MOSFET gate and the level
 * probe pulse and generates the two analog signals. Three push buttons select the
 * situation, each press turns it on or off, an LED shows that it is on:
 *   DRY:   the pump runs dry
 *   FROST: the pump is stalled, e.g. frozen
 *   FULL:  the tank is full
 * All off: normal pumping, the tank is not full. DRY and FROST turn each other off.
 *
 * Build: see README.md in this folder
 */

#include "wokwi-api.h"
#include <math.h>
#include <stdlib.h>

// Voltage at the current sense input in V: pump current * 0.25 ohm, see the table in the
// main README.md. The firmware measures against 1.1 V: counts = V / 1.1 * 1024
#define CURRENT_OFF     0.0f
#define CURRENT_PUMP    0.925f  // 3.7 A, 861 counts
#define CURRENT_DRY     0.15f   // 0.6 A, 139 counts
#define CURRENT_FROST   1.25f   // 5 A, above the ADC maximum: 1023 counts

// Level probe circuit, see doc/schematic.png:
//
//   PULSE (D8) --- R1 ---+--- LEVEL (A3)
//                        |
//                        +--- R2 --- GND
//                        |
//                        +--- C3 --- probe resistance --- GND
#define VCC             5.0f
#define R1              1.0e6f
#define R2              270.0e3f
#define C3              470.0e-9f
#define PROBE_EMPTY     2.8e6f  // Dry probe in ohm, chosen for the 920 counts measured on the real board
#define PROBE_FULL      10.0e3f // Probe in water in ohm, assumption
#define STEP_US         1000    // Time step for updating the level voltage in us


// Situations
enum { DRY, FROST, FULL, NUM_SITUATIONS };

typedef struct {
  pin_t mosfet;                  // Input: MOSFET gate, high: pump on
  pin_t pulse;                   // Input: level probe pulse
  pin_t current;                 // Analog output: pump current
  pin_t level;                   // Analog output: level probe
  pin_t button[NUM_SITUATIONS];  // Inputs: push buttons to ground
  pin_t led[NUM_SITUATIONS];     // Outputs: LEDs, high: situation is on
  bool  on[NUM_SITUATIONS];      // Situation is on
  bool  pulseHigh;               // State of the probe pulse since the last update
  float vCap;                    // Voltage across C3 in V
  uint64_t lastNs;               // Time of the last update in ns
} chip_state_t;


/*
 * Set the pump current output according to the MOSFET gate and the selected situations
 */
static void updateCurrent (chip_state_t *chip) {
  float current = CURRENT_OFF;

  if (pin_read (chip->mosfet)) {
    if      (chip->on[FROST]) current = CURRENT_FROST;
    else if (chip->on[DRY])   current = CURRENT_DRY;
    else                      current = CURRENT_PUMP;
  }
  pin_dac_write (chip->current, current);
}


/*
 * Calculate the level probe voltage. R1 and R2 act as a source with the voltage vSrc and the
 * resistance rSrc, which charges C3 through the probe resistance.
 * Call it before changing chip->on[FULL]: the time since the last call is calculated
 * with the old probe resistance.
 */
static void updateLevel (chip_state_t *chip) {
  const float rSrc = R1 * R2 / (R1 + R2);
  float    rProbe = chip->on[FULL] ? PROBE_FULL : PROBE_EMPTY;
  float    vSrc   = chip->pulseHigh ? VCC * R2 / (R1 + R2) : 0.0f;
  uint64_t now    = get_sim_nanos ();
  float    dt     = (float)(now - chip->lastNs) * 1.0e-9f;

  // Charge C3 with the state of the pulse since the last call
  chip->vCap  += (vSrc - chip->vCap) * (1.0f - expf (-dt / ((rSrc + rProbe) * C3)));
  chip->lastNs = now;

  // Output voltage with the present state of the pulse
  chip->pulseHigh = pin_read (chip->pulse);
  vSrc = chip->pulseHigh ? VCC * R2 / (R1 + R2) : 0.0f;
  pin_dac_write (chip->level, chip->vCap + (vSrc - chip->vCap) * rProbe / (rSrc + rProbe));
}


/*
 * Called by Wokwi when the MOSFET gate changes
 */
static void onMosfetChange (void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  (void)value;
  updateCurrent ((chip_state_t *)user_data);
}


/*
 * Called by Wokwi when the probe pulse changes
 */
static void onPulseChange (void *user_data, pin_t pin, uint32_t value) {
  (void)pin;
  (void)value;
  updateLevel ((chip_state_t *)user_data);
}


/*
 * Called by Wokwi every STEP_US
 */
static void onTimer (void *user_data) {
  updateLevel ((chip_state_t *)user_data);
}


/*
 * Called by Wokwi when a button is pressed: turn its situation on or off
 */
static void onButtonPress (void *user_data, pin_t pin, uint32_t value) {
  chip_state_t *chip = (chip_state_t *)user_data;
  (void)value;
  updateLevel (chip);
  for (int i = 0; i < NUM_SITUATIONS; i++) {
    if (pin == chip->button[i]) chip->on[i] = !chip->on[i];
  }
  // A pump cannot run dry and be stalled at the same time: the latest one wins
  if (pin == chip->button[DRY]   && chip->on[DRY])   chip->on[FROST] = false;
  if (pin == chip->button[FROST] && chip->on[FROST]) chip->on[DRY]   = false;

  for (int i = 0; i < NUM_SITUATIONS; i++) {
    pin_write (chip->led[i], chip->on[i] ? HIGH : LOW);
  }
  updateCurrent (chip);
  updateLevel (chip);
}


/*
 * Called by Wokwi once at the start of the simulation
 */
void chip_init (void) {
  static const char *buttonNames[NUM_SITUATIONS] = { "DRY", "FROST", "FULL" };
  static const char *ledNames[NUM_SITUATIONS]    = { "DRY_LED", "FROST_LED", "FULL_LED" };
  chip_state_t *chip = calloc (1, sizeof (chip_state_t));

  const pin_watch_config_t mosfetWatch = {
    .user_data  = chip,
    .edge       = BOTH,
    .pin_change = onMosfetChange,
  };
  const pin_watch_config_t pulseWatch = {
    .user_data  = chip,
    .edge       = BOTH,
    .pin_change = onPulseChange,
  };
  const pin_watch_config_t buttonWatch = {
    .user_data  = chip,
    .edge       = FALLING,
    .pin_change = onButtonPress,
  };
  const timer_config_t levelTimer = {
    .user_data = chip,
    .callback  = onTimer,
  };

  // The pull-downs keep the pump and the probe off until the firmware drives the pins
  chip->mosfet  = pin_init ("MOSFET", INPUT_PULLDOWN);
  chip->pulse   = pin_init ("PULSE", INPUT_PULLDOWN);
  chip->current = pin_init ("CURRENT", ANALOG);
  chip->level   = pin_init ("LEVEL", ANALOG);
  pin_watch (chip->mosfet, &mosfetWatch);
  pin_watch (chip->pulse, &pulseWatch);

  for (int i = 0; i < NUM_SITUATIONS; i++) {
    chip->button[i] = pin_init (buttonNames[i], INPUT_PULLUP);
    chip->led[i]    = pin_init (ledNames[i], OUTPUT_LOW);
    pin_watch (chip->button[i], &buttonWatch);
  }

  updateCurrent (chip);
  updateLevel (chip);
  timer_start (timer_init (&levelTimer), STEP_US, true);
}
