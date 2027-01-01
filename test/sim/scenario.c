/*
 * Smart Water Pump system test harness: scenario runner
 *
 * Usage: pump-sim [-v] [-j jobs] <firmware.elf> <scenario.scn>...
 * Each scenario runs in its own process on a freshly powered-up simulator with
 * blank EEPROM; up to <jobs> scenarios (default: number of CPUs) run in parallel.
 * Exit code 0 if all scenarios pass. See test/README.md for the commands.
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
#include <time.h>
#include <stdarg.h>
#include <unistd.h>
#include <sys/wait.h>
#include "sim.h"

#define MAX_TOKENS     24
#define MAX_JOBS       32
#define CYCLES_PER_MS  (SIM_FREQUENCY / 1000)
#define POLL_MS        5      // "run until" polling interval
#define REPLY_MAX_MS   1000   // time allowed for a reply to "s" or "r"
#define LED_STEADY_MS  3000   // longer than any blink phase

static int      verbose;     // -v: print every command with the simulated time
static size_t   serialMark;  // serial output position at the last "send" or "mark": checks look from here
static long     startsMark;  // pump starts at the last "mark"
static uint64_t cycleMark, sleepMark;  // time and time asleep at the last "mark"
static long     writesMark[2];  // EEPROM bytes written at the last "mark": all, with the pump on


/* Position in the scenario file, for error messages, and the raw line for text arguments */
typedef struct {
  const char *file;
  int         line;
  const char *raw;                 // the line as written (comment removed)
  int         tokStart[MAX_TOKENS];  // offset of each token in raw
  int         tokEnd[MAX_TOKENS];    // offset after each token
} Ctx;


/* Names of the states in the scenarios and in the reply to "s" (stateText () in smart-pump.ino) */
static const struct { const char *name; const char *text; } states[] = {
  { "error", "ERROR" }, { "off", "OFF" }, { "standby", "STANDBY" }, { "pump", "PUMP" },
  { "cal-pump", "CAL pump" }, { "cal-dry", "CAL dry" },
};


/* Simulated time since power-up as "h:mm:ss.mmm" */
static void simTime (char *out, size_t n) {
  uint64_t ms = board_ms ();
  snprintf (out, n, "%llu:%02llu:%02llu.%03llu", (unsigned long long)(ms / 3600000),
            (unsigned long long)(ms / 60000 % 60), (unsigned long long)(ms / 1000 % 60),
            (unsigned long long)(ms % 1000));
}


/*
 * Report a failed command: "file:line: [t=...] message" (printf arguments).
 * Always returns -1, which ends the scenario.
 */
__attribute__ ((format (printf, 2, 3)))
static int fail (const Ctx *c, const char *fmt, ...) {
  char t[32];
  va_list ap;
  simTime (t, sizeof t);
  printf ("    %s:%d: [t=%s] ", c->file, c->line, t);
  va_start (ap, fmt);
  vprintf (fmt, ap);
  va_end (ap);
  printf ("\n");
  return -1;
}


/* "250ms", "5s", "3min", "1h" -> milliseconds; -1 on error */
static long long parseDuration (const char *s) {
  char *end;
  double v = strtod (s, &end);
  if (end == s || v < 0) return -1;
  if (!strcmp (end, "ms"))  return (long long)v;
  if (!strcmp (end, "s"))   return (long long)(v * 1000);
  if (!strcmp (end, "min")) return (long long)(v * 60000);
  if (!strcmp (end, "h"))   return (long long)(v * 3600000);
  return -1;
}


/* Decimal integer; returns 0 and sets *v, -1 if s is not a number */
static int parseInt (const char *s, long *v) {
  char *end;
  *v = strtol (s, &end, 10);
  return (end == s || *end) ? -1 : 0;
}


/* "<min> [<max>]" in the last one or two arguments, from argv[i] on; 0 ok, -1 on error */
static int parseRange (int argc, char **argv, int i, long *lo, long *hi) {
  if (argc != i + 1 && argc != i + 2) return -1;
  if (parseInt (argv[i], lo)) return -1;
  *hi = *lo;
  return argc == i + 2 ? parseInt (argv[i + 1], hi) : 0;
}


/* "on" -> 1, "off" -> 0, otherwise -1 */
static int parseOnOff (const char *s) {
  return !strcmp (s, "on") ? 1 : !strcmp (s, "off") ? 0 : -1;
}


/*
 * The text of tokens from..to-1 as written in the scenario line, spaces included,
 * without surrounding double quotes: the text of "send" and "expect serial".
 */
static void joinText (const Ctx *c, int from, int to, char *out, size_t n) {
  size_t len = (size_t)(c->tokEnd[to - 1] - c->tokStart[from]);
  if (len >= n) len = n - 1;
  memcpy (out, c->raw + c->tokStart[from], len);
  out[len] = 0;
  if (len >= 2 && out[0] == '"' && out[len - 1] == '"') {
    memmove (out, out + 1, len - 2);
    out[len - 2] = 0;
  }
}


/* Simulate ms milliseconds; 0, or -1 if the CPU stopped */
static int runMs (long long ms) {
  return board_run_until (board_cycle () + (uint64_t)ms * CYCLES_PER_MS);
}


/* Serial output since the last "send" or "mark" contains text */
static int serialHas (const char *text) {
  return strstr (board_serial_output () + serialMark, text) != NULL;
}


/* Queue a line for the firmware and look for replies after it */
static void sendLine (const char *line) {
  serialMark = board_serial_mark ();
  board_serial_send (line);
}


/*
 * Send a query ("s" or "r"), wait for the complete reply (it ends with an empty line)
 * and copy the text after "= " of the line "  <key> = <text>" (any spacing before the '=').
 * The mark for the serial checks of the scenario is kept.
 * Returns 0 ok, -2 no complete reply (or CPU stopped), -3 key not found.
 */
static int queryText (const char *cmd, const char *key, char *out, size_t size) {
  size_t mark = serialMark;
  sendLine (cmd);
  const char *reply;
  uint64_t end = board_cycle () + (uint64_t)REPLY_MAX_MS * CYCLES_PER_MS;
  int rv = -3;
  while (!strstr (board_serial_output () + serialMark, "\r\n\r\n")) {
    if (board_cycle () >= end || runMs (1)) { serialMark = mark; return -2; }
  }
  reply = board_serial_output () + serialMark;
  for (const char *p = reply; p; p = strchr (p, '\n')) {
    p += strspn (p, "\r\n ");
    size_t n = strlen (key);
    if (strncmp (p, key, n)) continue;
    const char *eq = p + n + strspn (p + n, " ");
    if (eq[0] != '=' || eq[1] != ' ') continue;
    snprintf (out, size, "%.*s", (int)strcspn (eq + 2, "\r\n"), eq + 2);
    rv = 0;
    break;
  }
  serialMark = mark;
  return rv;
}


/* Like queryText (), for a number; returns -3 also if the text is not a number */
static int queryValue (const char *cmd, const char *key, long *value) {
  char text[32];
  int  rv = queryText (cmd, key, text, sizeof text);
  if (rv) return rv;
  return parseInt (text, value) ? -3 : 0;
}


/* Check of "expect status|config <key> <min> [<max>]" */
static int expectQuery (const Ctx *c, const char *cmd, int argc, char **argv) {
  long lo, hi, value;
  if (argc < 4 || parseRange (argc, argv, 3, &lo, &hi)) return fail (c, "usage: expect %s <key> <min> [<max>]", argv[1]);
  int rv = queryValue (cmd, argv[2], &value);
  if (rv == -2) return fail (c, "no reply to '%s'", cmd);
  if (rv) return fail (c, "the reply to '%s' has no value \"%s\"", cmd, argv[2]);
  if (verbose) printf ("    %s = %ld\n", argv[2], value);
  if (value >= lo && value <= hi) return 0;
  return fail (c, "%s is %ld, expected %ld..%ld", argv[2], value, lo, hi);
}


/*
 * run <duration>
 * run until pump on|off | led on|off | serial <text>  [max <duration>]
 */
static int cmdRun (const Ctx *c, int argc, char **argv) {
  static const char usage[] = "usage: run <duration> | run until pump on|off | led on|off | serial <text> [max <duration>]";
  char text[512];

  if (argc == 2) {
    long long ms = parseDuration (argv[1]);
    if (ms < 0) return fail (c, "bad duration '%s'", argv[1]);
    return runMs (ms);
  }
  if (argc < 4 || strcmp (argv[1], "until")) return fail (c, usage);

  int n = argc;
  long long max = 60000;
  if (n >= 6 && !strcmp (argv[n - 2], "max")) {
    max = parseDuration (argv[n - 1]);
    if (max < 0) return fail (c, "bad duration '%s'", argv[n - 1]);
    n -= 2;
  }
  uint64_t end = board_cycle () + (uint64_t)max * CYCLES_PER_MS;

  int out = !strcmp (argv[2], "pump") ? OUT_PUMP : !strcmp (argv[2], "led") ? OUT_LED : -1;
  if (out >= 0) {
    int want = parseOnOff (argv[3]);
    if (n != 4 || want < 0) return fail (c, usage);
    while (board_out (out) != want) {
      if (board_cycle () >= end) return fail (c, "timeout waiting for %s %s", argv[2], argv[3]);
      if (runMs (POLL_MS)) return -1;
    }
    return 0;
  }
  if (!strcmp (argv[2], "serial")) {
    joinText (c, 3, n, text, sizeof text);
    while (!serialHas (text)) {
      if (board_cycle () >= end) return fail (c, "timeout waiting for serial output \"%s\"", text);
      if (runMs (POLL_MS)) return -1;
    }
    return 0;
  }
  return fail (c, usage);
}


/* expect ...: the checkpoints */
static int cmdExpect (const Ctx *c, int argc, char **argv) {
  const char *what = argc >= 2 ? argv[1] : "";
  char text[512];
  long lo, hi;
  uint64_t on, off;

  if (argc == 3 && !strcmp (what, "pump")) {
    int want = parseOnOff (argv[2]);
    if (want < 0) return fail (c, "usage: expect pump on|off");
    if (board_out (OUT_PUMP) == want) return 0;
    return fail (c, "expected pump %s", argv[2]);
  }

  // MOSFET switch-on edges since the last "mark" (or power-up)
  if (argc == 3 && !strcmp (what, "pump-starts")) {
    if (parseInt (argv[2], &lo)) return fail (c, "usage: expect pump-starts <n>");
    long n = board_pump_starts () - startsMark;
    if (n == lo) return 0;
    return fail (c, "%ld pump starts since the last mark, expected %ld", n, lo);
  }

  // EEPROM bytes written since the last "mark" (or power-up): all, or only those with the pump on
  if (argc >= 3 && (!strcmp (what, "eeprom-writes") || !strcmp (what, "eeprom-writes-pumping"))) {
    int pumping = !strcmp (what, "eeprom-writes-pumping");
    if (parseRange (argc, argv, 2, &lo, &hi)) return fail (c, "usage: expect %s <min> [<max>]", what);
    long n = board_eeprom_writes (pumping) - writesMark[pumping];
    if (n >= lo && n <= hi) return 0;
    return fail (c, "%ld EEPROM bytes written%s since the last mark, expected %ld..%ld", n, pumping ? " with the pump on" : "", lo, hi);
  }

  if (argc == 3 && !strcmp (what, "state")) {
    const char *want = NULL;
    for (size_t i = 0; i < sizeof states / sizeof states[0]; i++) {
      if (!strcmp (states[i].name, argv[2])) want = states[i].text;
    }
    if (!want) return fail (c, "unknown state '%s'", argv[2]);
    if (queryText ("s", "State", text, sizeof text)) return fail (c, "no state in the reply to 's'");
    if (!strcmp (text, want)) return 0;
    return fail (c, "state is \"%s\", expected \"%s\"", text, want);
  }

  // expect led on|off: steady for at least 3 s; expect led blink <on ms> <off ms>: +-10%
  if (argc == 3 && !strcmp (what, "led")) {
    int want = parseOnOff (argv[2]);
    if (want < 0) return fail (c, "usage: expect led on|off | led blink <on ms> <off ms>");
    if (board_out (OUT_LED) == want && board_out_ms_since_edge (OUT_LED) >= LED_STEADY_MS) return 0;
    return fail (c, "expected led steady %s", argv[2]);
  }
  if (argc == 5 && !strcmp (what, "led") && !strcmp (argv[2], "blink")) {
    if (parseInt (argv[3], &lo) || parseInt (argv[4], &hi)) return fail (c, "usage: expect led blink <on ms> <off ms>");
    board_out_phases (OUT_LED, &on, &off);
    if ((long)board_out_ms_since_edge (OUT_LED) <= (lo > hi ? lo : hi) * 1.1 &&
        on >= lo * 0.9 && on <= lo * 1.1 && off >= hi * 0.9 && off <= hi * 1.1) return 0;
    return fail (c, "led blinks %llu ms on / %llu ms off (or stopped)", (unsigned long long)on, (unsigned long long)off);
  }

  // expect level-pulse <min ms> <max ms>: both phases of the probe pulse are in the range
  if (argc == 4 && !strcmp (what, "level-pulse")) {
    if (parseRange (argc, argv, 2, &lo, &hi)) return fail (c, "usage: expect level-pulse <min ms> <max ms>");
    board_out_phases (OUT_LEVEL_PULSE, &on, &off);
    if ((long)board_out_ms_since_edge (OUT_LEVEL_PULSE) <= hi &&
        (long)on >= lo && (long)on <= hi && (long)off >= lo && (long)off <= hi) return 0;
    return fail (c, "level pulse is %llu ms high / %llu ms low (or stopped)", (unsigned long long)on, (unsigned long long)off);
  }

  if (argc >= 3 && (!strcmp (what, "serial") || !strcmp (what, "no-serial"))) {
    joinText (c, 2, argc, text, sizeof text);
    int want = !strcmp (what, "serial");
    if (serialHas (text) == want) return 0;
    return fail (c, "serial output %s \"%s\"", want ? "does not contain" : "contains", text);
  }

  if (!strcmp (what, "status")) return expectQuery (c, "s", argc, argv);
  if (!strcmp (what, "config")) return expectQuery (c, "r", argc, argv);

  if (argc >= 4 && !strcmp (what, "nvm")) {
    uint16_t value;
    if (parseRange (argc, argv, 3, &lo, &hi)) return fail (c, "usage: expect nvm <field> <min> [<max>]");
    if (board_nvm_read (argv[2], &value)) return fail (c, "unknown nvm field '%s' (see nvmField () in board.c)", argv[2]);
    if (value >= lo && value <= hi) return 0;
    return fail (c, "nvm %s in EEPROM is %u, expected %ld..%ld", argv[2], value, lo, hi);
  }

  // expect pin <pin> input|input-pullup|output|output-low
  if (argc == 4 && !strcmp (what, "pin")) {
    static const char *names[] = { "input", "input-pullup", "output" };
    int mode = board_pin_mode (argv[2]);
    if (mode < 0) return fail (c, "unknown pin '%s' (D0..D13, A0..A5)", argv[2]);
    if (!strcmp (argv[3], names[mode])) return 0;
    if (!strcmp (argv[3], "output-low") && mode == PIN_OUTPUT && !board_pin_high (argv[2])) return 0;
    return fail (c, "expected pin %s to be %s, it is %s%s", argv[2], argv[3], names[mode],
                 mode == PIN_OUTPUT && board_pin_high (argv[2]) ? " (high)" : "");
  }

  if (argc == 3 && !strcmp (what, "watchdog")) {
    if (parseInt (argv[2], &lo)) return fail (c, "usage: expect watchdog <nominal ms>");
    if (board_watchdog_ms () == lo) return 0;
    return fail (c, "watchdog timeout is %d ms, expected %ld", board_watchdog_ms (), lo);
  }

  // expect sleep <min %>: share of the time since the last "mark" the CPU was asleep
  if (argc == 3 && !strcmp (what, "sleep")) {
    if (parseInt (argv[2], &lo)) return fail (c, "usage: expect sleep <min %%>");
    uint64_t total = board_cycle () - cycleMark;
    double share = total ? 100.0 * (double)(board_sleep_cycles () - sleepMark) / (double)total : 0;
    if (verbose) printf ("    asleep %.1f %%\n", share);
    if (share >= lo) return 0;
    return fail (c, "asleep %.1f %% of the time since the last mark, expected at least %ld %%", share, lo);
  }

  return fail (c, "usage: expect pump on|off | pump-starts <n> | eeprom-writes[-pumping] <min> [<max>] | state <name> | led on|off | led blink <on> <off> | "
                  "level-pulse <min> <max> | serial <text> | no-serial <text> | status <key> <min> [<max>] | "
                  "config <key> <min> [<max>] | nvm <field> <min> [<max>] | pin <pin> <mode> | watchdog <ms> | sleep <min %%>");
}


/* current|level <a> [<b>]: ADC counts 0..1023; b defaults to 0. 0 ok, -1 on error */
static int parseCounts (int argc, char **argv, long *a, long *b) {
  *b = 0;
  if (argc < 2 || argc > 3 || parseInt (argv[1], a) || (argc == 3 && parseInt (argv[2], b))) return -1;
  return *a < 0 || *a > 1023 || *b < 0 || *b > 1023 ? -1 : 0;
}


/*
 * Execute one scenario command (argv[0]) with its arguments; the command reference is
 * in test/README.md. Commands either drive the simulation (run, press, current, ...)
 * or check its state (expect ...; run until ... max is a check too).
 * Returns 0 to continue with the next line, -1 if the scenario fails here.
 */
static int execute (const Ctx *c, int argc, char **argv) {
  const char *cmd = argv[0];
  char text[512];
  long a, b;

  if (!strcmp (cmd, "run"))    return cmdRun (c, argc, argv);
  if (!strcmp (cmd, "expect")) return cmdExpect (c, argc, argv);

  // button down|up; press <duration> [<times> <pause>]: down, simulate, up, optionally repeated
  if (!strcmp (cmd, "button")) {
    if (argc != 2 || (strcmp (argv[1], "down") && strcmp (argv[1], "up"))) return fail (c, "usage: button down|up");
    board_button (!strcmp (argv[1], "down"));
    return 0;
  }
  if (!strcmp (cmd, "press")) {
    long long ms = argc == 2 || argc == 4 ? parseDuration (argv[1]) : -1;
    long long pause = argc == 4 ? parseDuration (argv[3]) : 0;
    long times = 1;
    if (ms < 0 || pause < 0 || (argc == 4 && parseInt (argv[2], &times))) return fail (c, "usage: press <duration> [<times> <pause>]");
    while (times-- > 0) {
      board_button (1);
      if (runMs (ms)) return -1;
      board_button (0);
      if (runMs (pause)) return -1;
    }
    return 0;
  }

  // current <on> [<off>]: ADC counts of the pump current with the MOSFET on / off
  if (!strcmp (cmd, "current")) {
    if (parseCounts (argc, argv, &a, &b)) return fail (c, "usage: current <on 0..1023> [<off 0..1023>]");
    board_current ((int)a, (int)b);
    return 0;
  }

  // level <high> [<low>]: ADC counts of the level probe with the probe pulse high / low
  if (!strcmp (cmd, "level")) {
    if (parseCounts (argc, argv, &a, &b)) return fail (c, "usage: level <high 0..1023> [<low 0..1023>]");
    board_level ((int)a, (int)b);
    return 0;
  }

  // send <text>: a command line for the CLI; later serial checks look at the output after it
  if (!strcmp (cmd, "send")) {
    if (argc < 2) return fail (c, "usage: send <command line>");
    joinText (c, 1, argc, text, sizeof text);
    sendLine (text);
    return 0;
  }

  // mark: later serial, pump-starts and sleep checks look only at what happens from now on
  if (!strcmp (cmd, "mark")) {
    if (argc != 1) return fail (c, "usage: mark");
    serialMark = board_serial_mark ();
    startsMark = board_pump_starts ();
    cycleMark  = board_cycle ();
    sleepMark  = board_sleep_cycles ();
    writesMark[0] = board_eeprom_writes (0);
    writesMark[1] = board_eeprom_writes (1);
    return 0;
  }

  // nvm <field> <value>: patch the EEPROM, read by the firmware at the next boot
  if (!strcmp (cmd, "nvm")) {
    if (argc != 3 || parseInt (argv[2], &a) || a < 0 || a > 65535) return fail (c, "usage: nvm <field> <0..65535>");
    if (board_nvm_write (argv[1], (uint16_t)a)) return fail (c, "unknown nvm field '%s' (see nvmField () in board.c)", argv[1]);
    return 0;
  }

  if (!strcmp (cmd, "reboot")) {
    if (argc != 1) return fail (c, "usage: reboot");
    board_reboot ();
    return 0;
  }

  // rollover <duration>: millis () rolls over after this time (use it in the off state)
  if (!strcmp (cmd, "rollover")) {
    long long ms = argc == 2 ? parseDuration (argv[1]) : -1;
    if (ms <= 0 || ms > 86400000) return fail (c, "usage: rollover <duration up to 24h>");
    if (board_millis_rollover ((uint32_t)ms)) return fail (c, "cannot set the millis () counter");
    return 0;
  }

  // print: debugging aid, no check
  if (!strcmp (cmd, "print")) {
    uint64_t on, off, pon, poff;
    board_out_phases (OUT_LED, &on, &off);
    board_out_phases (OUT_LEVEL_PULSE, &pon, &poff);
    simTime (text, sizeof text);
    printf ("    %s:%d: [t=%s] pump %d (%ld starts), led %d (last %llu/%llu ms), level pulse %llu/%llu ms\n",
            c->file, c->line, text, board_out (OUT_PUMP), board_pump_starts (), board_out (OUT_LED),
            (unsigned long long)on, (unsigned long long)off, (unsigned long long)pon, (unsigned long long)poff);
    if (argc == 2 && !strcmp (argv[1], "serial")) printf ("%s\n", board_serial_output () + serialMark);
    return 0;
  }

  return fail (c, "unknown command '%s'", cmd);
}


/*
 * Run one scenario file on a fresh simulator: execute its lines until the end or the
 * first failure ('#' starts a comment), then check the invariant of every scenario
 * (no unexpected reset). Prints one "ok"/"FAIL" line with the simulated and wall-clock
 * time. Returns 0 if the scenario passed.
 */
static int runScenario (const char *elf, const char *path) {
  FILE *f = fopen (path, "r");
  if (!f) {
    printf ("FAIL  %s (cannot open)\n", path);
    return -1;
  }
  if (board_init (elf)) {
    fclose (f);
    printf ("FAIL  %s (cannot start simulator)\n", path);
    return -1;
  }

  const char *name = strrchr (path, '/') ? strrchr (path, '/') + 1 : path;
  clock_t t0 = clock ();
  char line[512], raw[512];
  Ctx c;
  memset (&c, 0, sizeof c);
  c.file = name;
  c.raw  = raw;
  int rv = 0;

  while (rv == 0 && fgets (line, sizeof line, f)) {
    c.line++;
    char *hash = strchr (line, '#');
    if (hash) *hash = 0;
    memcpy (raw, line, sizeof raw);
    char *argv[MAX_TOKENS];
    int argc = 0;
    for (char *tok = strtok (line, " \t\r\n"); tok && argc < MAX_TOKENS; tok = strtok (NULL, " \t\r\n")) {
      c.tokStart[argc] = (int)(tok - line);
      c.tokEnd[argc]   = c.tokStart[argc] + (int)strlen (tok);
      argv[argc++] = tok;
    }
    if (argc == 0) continue;
    if (verbose) {
      char t[32];
      simTime (t, sizeof t);
      printf ("    %s:%d: [t=%s] %s\n", name, c.line, t, argv[0]);
    }
    rv = execute (&c, argc, argv);
  }
  fclose (f);

  // invariant checked after every scenario
  if (rv == 0 && board_unexpected_resets ()) {
    rv = fail (&c, "unexpected reset(s): %d", board_unexpected_resets ());
  }

  double wall = (double)(clock () - t0) / CLOCKS_PER_SEC;
  printf ("%s  %s (simulated %.0f s in %.1f s)\n", rv ? "FAIL" : "ok  ", name, board_ms () / 1000.0, wall);
  return rv;
}


/* simavr logger: drop its info and debug output ("Loaded N bytes of Flash data") */
static void quietLogger (avr_t *avr, const int level, const char *format, va_list ap) {
  (void)avr;
  if (level <= LOG_WARNING) vfprintf (stderr, format, ap);
}


/* Scenario in a child process, its output collected in a temporary file */
typedef struct {
  pid_t pid;
  FILE *out;
} Job;


/* Wait for any running scenario, copy its output to stdout; returns 0 if it passed */
static int finishJob (Job pool[], int poolSize) {
  int status = 0;
  pid_t pid = wait (&status);
  for (int s = 0; s < poolSize; s++) {
    if (pool[s].pid != pid) continue;
    rewind (pool[s].out);
    char buf[4096];
    size_t n;
    while ((n = fread (buf, 1, sizeof buf, pool[s].out)) > 0) fwrite (buf, 1, n, stdout);
    fclose (pool[s].out);
    pool[s].pid = 0;
    break;
  }
  return WIFEXITED (status) && WEXITSTATUS (status) == 0 ? 0 : -1;
}


/*
 * pump-sim [-v] [-j jobs] <firmware.elf> <scenario.scn>...
 * Runs every scenario in its own child process (fork), at most <jobs> at a time.
 * A child's output goes to a temporary file and is printed when it finishes, so the
 * output of parallel scenarios does not interleave. Exit code 0 if all passed,
 * 1 if any failed, 2 on a usage or system error.
 */
int main (int argc, char **argv) {
  int jobs = (int)sysconf (_SC_NPROCESSORS_ONLN);
  int opt;
  while ((opt = getopt (argc, argv, "vj:")) != -1) {
    if (opt == 'v') verbose = 1;
    else if (opt == 'j') jobs = atoi (optarg);
    else return 2;
  }
  if (argc - optind < 2) {
    fprintf (stderr, "usage: %s [-v] [-j jobs] <firmware.elf> <scenario.scn>...\n", argv[0]);
    return 2;
  }
  if (jobs < 1) jobs = 1;
  if (jobs > MAX_JOBS) jobs = MAX_JOBS;
  setvbuf (stdout, NULL, _IOLBF, 0);  // show progress per scenario also when piped
  avr_global_logger_set (quietLogger);

  const char *elf = argv[optind];
  int total = argc - optind - 1, failed = 0, next = 0, running = 0;
  Job pool[MAX_JOBS];
  memset (pool, 0, sizeof pool);
  time_t t0 = time (NULL);

  // each scenario runs in its own process: a fresh simulator, and the scenarios run in parallel
  while (next < total || running > 0) {
    if (next < total && running < jobs) {
      int slot = 0;
      while (pool[slot].pid) slot++;
      FILE *out = tmpfile ();
      if (!out) { perror ("tmpfile"); return 2; }
      fflush (stdout);
      pid_t pid = fork ();
      if (pid < 0) { perror ("fork"); return 2; }
      if (pid == 0) {
        dup2 (fileno (out), STDOUT_FILENO);
        dup2 (fileno (out), STDERR_FILENO);
        int rv = runScenario (elf, argv[optind + 1 + next]);
        fflush (stdout);
        fflush (stderr);
        _exit (rv ? 1 : 0);
      }
      pool[slot].pid = pid;
      pool[slot].out = out;
      next++;
      running++;
    }
    else {
      if (finishJob (pool, jobs)) failed++;
      running--;
    }
  }

  printf ("\n%d scenarios, %d passed, %d failed (%ld s)\n", total, total - failed, failed, (long)(time (NULL) - t0));
  return failed ? 1 : 0;
}
