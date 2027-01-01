/*
 * Smart Water Pump interactive simulator: terminal user interface
 *
 * Runs the unmodified firmware on the simulated board of the system tests in step with
 * real time, with a model of the pump and the level probe (pump.c). The terminal shows the
 * LEDs and buttons at the top and the serial monitor below. See test/README.md for the
 * operation.
 *
 * Usage: pump-live <firmware.elf> [<EEPROM file>]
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

#include <ctype.h>
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include "../sim/sim.h"
#include "pump.h"

#define FRAME_MS        33     // Time between two screen updates
#define CLICK_MS        150    // Length of a button press from the keyboard in simulated ms, longer than the debouncing
#define MAX_LAG_MS      250    // Simulated time is dropped if the computer is slower than this
#define EEPROM_SAVE_MS  1000   // Interval for saving the EEPROM if it has changed
#define PANEL_ROWS      8      // Height of the panel
#define BUTTON_ROW      5      // Row of the buttons, counted from 1, their keys are below
#define MIN_ROWS        (PANEL_ROWS + 4)
#define MAX_ROWS        200
#define ROW_SIZE        1024   // Bytes per row including control codes
#define LOG_LINES       5000   // Lines kept in the serial monitor
#define INPUT_SIZE      60     // Longest serial command
#define HISTORY         50     // Commands kept for the up and down keys

#define RESET   "\033[0m"
#define BOLD    "\033[1m"
#define HINT    "\033[36m"     // Cyan: readable on dark and light backgrounds, gray is not
#define RED     "\033[1;91m"
#define GREEN   "\033[1;92m"
#define YELLOW  "\033[1;93m"
#define BLUE    "\033[1;94m"
#define INVERSE "\033[7m"

/* Buttons of the panel, in the order of the screen; the row must fit into 80 columns */
enum { BTN_SW1, BTN_DRY, BTN_FROST, BTN_FULL, BTN_RESET, BTN_SPEED, BTN_COUNT };

static const struct {
  const char *label;
  const char *key;    // shown below the button
  const char *color;  // color of the LED, NULL: button without a condition
  int condition;      // condition that the button turns on and off, see pump.h
} buttons[BTN_COUNT] = {
  { "Button",    "^S", NULL,   0 },
  { "Dry run",   "^D", YELLOW, PUMP_DRY },
  { "Frost",     "^F", BLUE,   PUMP_FROST },
  { "Tank full", "^T", GREEN,  PUMP_FULL },
  { "Reset",     "^R", NULL,   0 },
  { "Speed",     "^X", NULL,   0 },
};
static int buttonCol[BTN_COUNT], buttonWidth[BTN_COUNT];  // position on the screen, counted from 1

static const int speeds[] = { 1, 10, 100 };
static int       speed;                 // index

/* Offsets of the values in the global variable G of smart-pump.ino, all 16 bit */
enum { G_STATE = 0, G_I = 2, G_L = 8 };
static int varG;                        // RAM address, -1 unknown

/* SW1 in the schematic: push button of the controller, "Button" on the screen */
static int      swMouse, swKey, swHold; // held with the mouse, with ^S, with ^L until it is pressed again
static uint64_t swClickEnd;             // end of a press from the keyboard in simulated ms, 0: none
static int      swDown;                 // level given to the board
static uint64_t swDownMs;               // simulated time of the last press
static int      mouseButton = -1;       // button held with the mouse, -1: none

/* Serial monitor */
static char    *logLines[LOG_LINES];
static int      logCount;
static char     logLast[256];           // line that is not complete yet
static size_t   logLastLen;
static size_t   serialPos;              // serial output handled so far
static int      scrollBack;             // lines scrolled up, 0: latest lines

/* Input line */
static char     input[INPUT_SIZE + 1];
static size_t   inputLen;
static char     history[HISTORY][INPUT_SIZE + 1];
static int      historyCount, historyPos;

/*
 * Keyboard protocol of some terminals that also reports the release of a key, see
 * https://sw.kovidgoyal.net/kitty/keyboard-protocol; other terminals ignore it
 */
#define KEYBOARD_EVENTS 2                  // flag: report the release; 1: unique codes for the keys
#define KEYBOARD_ON     "\033[>3u\033[?u"  // set both flags, then ask for them
#define KEYBOARD_OFF    "\033[<u"
enum { KEY_PRESS = 1, KEY_REPEAT, KEY_RELEASE };
static int      keyRelease;             // the terminal reports the release

/* Terminal */
static struct termios savedTerm;
static int      termActive;
static char     screen[MAX_ROWS][ROW_SIZE];  // rows as last drawn
static int      screenRows, screenCols;
static volatile sig_atomic_t quit;

static const char *eepromFile;
static uint8_t     eepromSaved[BOARD_EEPROM_SIZE];


/* ---- Terminal ---- */

/* Write control codes or text, a full terminal buffer is not an error */
static void termWrite (const char *s, size_t n) {
  while (n) {
    ssize_t w = write (STDOUT_FILENO, s, n);
    if (w < 0 && errno != EINTR && errno != EAGAIN) return;
    if (w > 0) { s += w; n -= (size_t)w; }
  }
}

static void termPuts (const char *s) {
  termWrite (s, strlen (s));
}

/* Restore the terminal, also called at exit */
static void termEnd (void) {
  if (!termActive) return;
  termActive = 0;
  // mouse off, line wrapping on, cursor on, normal screen
  termPuts (KEYBOARD_OFF "\033[?1006l\033[?1000l\033[?7h\033[?25h" RESET "\033[?1049l");
  tcsetattr (STDIN_FILENO, TCSAFLUSH, &savedTerm);
}

static void onSignal (int sig) {
  (void)sig;
  quit = 1;
}

/* Every key is delivered at once and without echo, mouse buttons are reported */
static int termBegin (void) {
  if (!isatty (STDIN_FILENO) || !isatty (STDOUT_FILENO) || tcgetattr (STDIN_FILENO, &savedTerm)) {
    fprintf (stderr, "pump-live needs a terminal\n");
    return -1;
  }
  struct termios t = savedTerm;
  t.c_iflag &= ~(tcflag_t)(IXON | ICRNL | INLCR | IGNCR | ISTRIP);
  t.c_lflag &= ~(tcflag_t)(ICANON | ECHO | ISIG | IEXTEN);
  t.c_cc[VMIN]  = 0;
  t.c_cc[VTIME] = 0;
  atexit (termEnd);
  signal (SIGINT, onSignal);
  signal (SIGTERM, onSignal);
  signal (SIGHUP, onSignal);
  termActive = 1;
  tcsetattr (STDIN_FILENO, TCSAFLUSH, &t);
  termPuts ("\033[?1049h\033[2J\033[?7l\033[?25l\033[?1000h\033[?1006h" KEYBOARD_ON);
  return 0;
}


/* ---- Serial monitor ---- */

/* Finish the current line of the serial monitor */
static void logNewLine (void) {
  if (logCount == LOG_LINES) {
    free (logLines[0]);
    memmove (logLines, logLines + 1, (LOG_LINES - 1) * sizeof logLines[0]);
    logCount--;
  }
  logLast[logLastLen] = 0;
  logLines[logCount] = strdup (logLast);
  if (!logLines[logCount]) exit (2);
  logCount++;
  logLastLen = 0;
  if (scrollBack) scrollBack++;  // keep the visible lines in place
}

static void logChar (char c) {
  if (c == '\n') logNewLine ();
  else if (c >= ' ' && c < 127) {
    if (logLastLen == sizeof logLast - 1) logNewLine ();
    logLast[logLastLen++] = c;
  }
}

/* Message of the simulator itself, on a line of its own */
static void logMessage (const char *format, ...) {
  char buf[200];
  va_list args;
  va_start (args, format);
  vsnprintf (buf, sizeof buf, format, args);
  va_end (args);
  if (logLastLen) logNewLine ();
  for (const char *p = buf; *p; p++) logChar (*p);
  logNewLine ();
}

/* Take over the new serial output of the firmware */
static void logUpdate (void) {
  size_t end = board_serial_mark ();
  const char *out = board_serial_output ();
  while (serialPos < end) logChar (out[serialPos++]);
}


/* ---- EEPROM file ---- */

static void eepromLoad (void) {
  uint8_t *ee = board_eeprom ();
  uint8_t  buf[BOARD_EEPROM_SIZE];
  FILE    *f = fopen (eepromFile, "rb");
  if (!ee) return;
  if (f) {
    if (fread (buf, 1, sizeof buf, f) == sizeof buf) memcpy (ee, buf, sizeof buf);
    else logMessage ("[%s is not a valid EEPROM file, starting with a blank EEPROM]", eepromFile);
    fclose (f);
  }
  memcpy (eepromSaved, ee, sizeof eepromSaved);
}

/* Save the EEPROM if it has changed, through a second file so that it is never incomplete */
static void eepromSave (void) {
  static int failed;
  char       tmp[1024];
  uint8_t   *ee = board_eeprom ();
  if (!ee || failed || !memcmp (ee, eepromSaved, sizeof eepromSaved)) return;
  snprintf (tmp, sizeof tmp, "%s.tmp", eepromFile);
  FILE *f  = fopen (tmp, "wb");
  int   ok = f && fwrite (ee, 1, BOARD_EEPROM_SIZE, f) == BOARD_EEPROM_SIZE;
  if (f && fclose (f)) ok = 0;
  if (ok && !rename (tmp, eepromFile)) memcpy (eepromSaved, ee, sizeof eepromSaved);
  else {
    failed = 1;
    logMessage ("[cannot write %s, the EEPROM is not saved]", eepromFile);
  }
}


/* ---- Buttons ---- */

/* Give the state of SW1 to the board */
static void swUpdate (void) {
  int down = swMouse || swKey || swHold || swClickEnd;
  if (down == swDown) return;
  swDown = down;
  if (down) swDownMs = board_ms ();
  board_button (down);
}

/* Short press of SW1 from the keyboard */
static void swClick (void) {
  swHold     = 0;
  swClickEnd = board_ms () + CLICK_MS;
  swUpdate ();
}

/* Hold SW1 until the next call */
static void swToggleHold (void) {
  swHold     = !swHold;
  swClickEnd = 0;
  swUpdate ();
}

/* SW1 goes down or up, held is swMouse or swKey */
static void swEvent (int *held, int down) {
  // A very short click is extended, the firmware would ignore it (debouncing)
  if (!down && *held && board_ms () < swDownMs + CLICK_MS) swClickEnd = swDownMs + CLICK_MS;
  *held  = down;
  swHold = 0;
  swUpdate ();
}

/* A button of the panel goes down or up */
static void buttonEvent (int b, int down) {
  if (b == BTN_SW1) {
    swEvent (&swMouse, down);
    return;
  }
  if (!down) return;
  if (buttons[b].color) pump_toggle (buttons[b].condition);
  else if (b == BTN_RESET) {
    logUpdate ();
    logMessage ("[reset]");
    board_reboot ();
  }
  else if (b == BTN_SPEED) speed = (speed + 1) % (int)(sizeof speeds / sizeof speeds[0]);
}

/* Press and release a button from the keyboard */
static void buttonClick (int b) {
  if (b == BTN_SW1) { swClick (); return; }
  buttonEvent (b, 1);
  buttonEvent (b, 0);
}

/* Mouse report: button code, column, row, press or release */
static void mouseEvent (int code, int col, int row, int down) {
  if (code == 64 && down) scrollBack += 3;
  if (code == 65 && down) scrollBack -= 3;
  if (code & ~3) return;  // wheel, movement or a modifier key
  if (!down) {
    if (mouseButton >= 0) buttonEvent (mouseButton, 0);
    mouseButton = -1;
    return;
  }
  if (row != BUTTON_ROW || mouseButton >= 0) return;
  for (int b = 0; b < BTN_COUNT; b++) {
    if (col >= buttonCol[b] && col < buttonCol[b] + buttonWidth[b]) {
      mouseButton = b;
      buttonEvent (b, 1);
    }
  }
}


/* ---- Keyboard ---- */

/* Show a command of the history in the input line */
static void historyMove (int step) {
  int pos = historyPos + step;
  if (pos < 0 || pos > historyCount) return;
  historyPos = pos;
  strcpy (input, pos < historyCount ? history[pos] : "");
  inputLen = strlen (input);
}

/* Send the input line to the firmware */
static void inputSend (void) {
  input[inputLen] = 0;
  logUpdate ();
  logMessage ("> %s", input);
  board_serial_send (input);
  if (inputLen && (!historyCount || strcmp (history[historyCount - 1], input))) {
    if (historyCount == HISTORY) {
      memmove (history, history + 1, (HISTORY - 1) * sizeof history[0]);
      historyCount--;
    }
    strcpy (history[historyCount++], input);
  }
  historyPos = historyCount;
  inputLen   = 0;
  input[0]   = 0;
  scrollBack = 0;
}

/* Key that is a single character */
static void charKey (unsigned char c) {
  switch (c) {
    case 'S' & 0x1f: buttonClick (BTN_SW1);   break;
    case 'L' & 0x1f: swToggleHold ();         break;
    case 'D' & 0x1f: buttonClick (BTN_DRY);   break;
    case 'F' & 0x1f: buttonClick (BTN_FROST); break;
    case 'T' & 0x1f: buttonClick (BTN_FULL);  break;
    case 'R' & 0x1f: buttonClick (BTN_RESET); break;
    case 'X' & 0x1f: buttonClick (BTN_SPEED); break;
    case 'C' & 0x1f: quit = 1;                break;
    case 'U' & 0x1f: inputLen = 0;            break;
    case '\r': case '\n': inputSend ();       break;
    case 127: case '\b': if (inputLen) inputLen--; break;
    default:
      if (c >= ' ' && c < 127 && inputLen < INPUT_SIZE) input[inputLen++] = (char)c;
  }
  input[inputLen] = 0;
}

/* Key with a unique code (KEYBOARD_ON): all Ctrl keys, other keys depending on the terminal */
static void codeKey (int code, int shift, int ctrl, int event) {
  if (code == 's' && event == KEY_RELEASE) {  // Ctrl may have been released before
    if (swKey) swEvent (&swKey, 0);
  }
  else if (event == KEY_RELEASE || code > 127) return;
  else if (ctrl) {
    if (event != KEY_PRESS) return;
    if (code == 's' && keyRelease) swEvent (&swKey, 1);
    else                           charKey ((unsigned char)(code & 0x1f));
  }
  else charKey ((unsigned char)(shift ? toupper (code) : code));
}

/*
 * Key or mouse report that is a control sequence, without the leading ESC.
 * Keys: ESC [ code ; modifiers + 1 : event final character, missing numbers are 1
 */
static void sequenceKey (const char *s) {
  int  code = 1, col, row, modifiers = 1, event = KEY_PRESS;
  char end;
  if (sscanf (s, "[<%d;%d;%d%c", &code, &col, &row, &end) == 4) {
    mouseEvent (code, col, row, end == 'M');
    return;
  }
  if (sscanf (s, "[?%d%c", &code, &end) == 2) {  // reply to the query in termBegin ()
    if (end == 'u') keyRelease = (code & KEYBOARD_EVENTS) != 0;
    return;
  }
  sscanf (s, "[%d;%d:%d", &code, &modifiers, &event);
  end = s[strlen (s) - 1];
  if (end == 'u') codeKey (code, (modifiers - 1) & 1, (modifiers - 1) & 4, event);
  if (event == KEY_RELEASE) return;
  if (end == 'A') historyMove (-1);
  if (end == 'B') historyMove (1);
  if (end == '~' && code == 5) scrollBack += 10;
  if (end == '~' && code == 6) scrollBack -= 10;
}

/*
 * Length of the control sequence at the start of s (ESC first), 0 if it is incomplete.
 * ESC [ parameters final character, or ESC O character, otherwise ESC alone.
 */
static size_t sequenceLength (const char *s, size_t n) {
  if (n < 2) return 0;
  if (s[1] == 'O') return n < 3 ? 0 : 3;
  if (s[1] != '[') return 1;
  for (size_t i = 2; i < n; i++) {
    if (s[i] >= 0x40 && s[i] <= 0x7e) return i + 1;
  }
  return 0;
}

/* Read the keyboard and the mouse */
static void readKeys (void) {
  static char   buf[512];
  static size_t len;
  size_t  pos = 0;
  ssize_t n   = read (STDIN_FILENO, buf + len, sizeof buf - len);
  if (n <= 0) {
    len = 0;  // nothing followed: drop an incomplete sequence, e.g. the ESC key
    return;
  }
  len += (size_t)n;
  while (pos < len) {
    if (buf[pos] != '\033') { charKey ((unsigned char)buf[pos++]); continue; }
    size_t l = sequenceLength (buf + pos, len - pos);
    if (!l) break;
    if (l > 1) {
      char seq[64];
      snprintf (seq, sizeof seq, "%.*s", (int)(l - 1), buf + pos + 1);
      sequenceKey (seq);
    }
    pos += l;
  }
  len -= pos;
  memmove (buf, buf + pos, len);
  if (len == sizeof buf) len = 0;
}


/* ---- Screen ---- */

/* Draw a row if it has changed */
static void drawRow (int row, const char *text) {
  char pos[32];
  if (row > screenRows || !strcmp (screen[row - 1], text)) return;
  snprintf (screen[row - 1], ROW_SIZE, "%s", text);
  snprintf (pos, sizeof pos, "\033[%d;1H", row);
  termPuts (pos);
  termPuts (text);
  termPuts (RESET "\033[K");
}

/* Append formatted text to a row */
static void add (char *row, const char *format, ...) __attribute__ ((format (printf, 2, 3)));
static void add (char *row, const char *format, ...) {
  size_t  len = strlen (row);
  va_list args;
  va_start (args, format);
  vsnprintf (row + len, ROW_SIZE - len, format, args);
  va_end (args);
}

/* LED as a colored dot */
static void addLed (char *row, int on, const char *color) {
  add (row, "%s%s" RESET, on ? color : "", on ? "●" : "○");
}

/* Name of the state of the firmware (G.state) */
static const char *stateName (int state) {
  static const char *names[] = {
    "ERROR", "ERROR", "OFF", "OFF", "STANDBY", "STANDBY", "PUMP", "PUMP", "CAL", "CAL pump", "CAL dry"
  };
  return state < (int)(sizeof names / sizeof names[0]) ? names[state] : "?";
}

/* Row 1: title, simulated time and how long SW1 has been held */
static void drawTitle (void) {
  char     row[ROW_SIZE] = BOLD " Smart Water Pump simulator" RESET;
  uint64_t s = board_ms () / 1000;
  add (row, "    Time: %llud %02llu:%02llu:%02llu", (unsigned long long)(s / 86400),
       (unsigned long long)(s / 3600 % 24), (unsigned long long)(s / 60 % 60), (unsigned long long)(s % 60));
  if (swDown) {
    add (row, "    " INVERSE " Button held %.1f s " RESET, (double)(board_ms () - swDownMs) / 1000);
  }
  drawRow (1, row);
}

/* Row 3: LEDs, state and readings */
static void drawStatus (void) {
  char row[ROW_SIZE] = " LED: ";
  int  pump = board_out (OUT_PUMP);
  addLed (row, board_out (OUT_LED), RED);
  add (row, "    Pump: ");
  addLed (row, pump, BLUE);
  add (row, " %-3s", pump ? "on" : "off");
  if (varG >= 0) {
    add (row, "    State: " BOLD "%-8s" RESET "    I_adc: %-4u    L_adc: %u",
         stateName (board_ram16 (varG + G_STATE)), board_ram16 (varG + G_I), board_ram16 (varG + G_L));
  }
  drawRow (3, row);
}

/* Buttons and their keys, aligned with the labels */
static void drawButtons (void) {
  char row[ROW_SIZE] = " ", keys[ROW_SIZE] = HINT "   ";
  int  col = 2;
  for (int b = 0; b < BTN_COUNT; b++) {
    char label[40];
    int  held = b == BTN_SW1 ? swDown : mouseButton == b;
    if (b == BTN_SPEED) snprintf (label, sizeof label, "Speed x%d", speeds[speed]);
    else                snprintf (label, sizeof label, "%s", buttons[b].label);
    buttonCol[b]   = col;
    buttonWidth[b] = (int)strlen (label) + 4 + (buttons[b].color ? 2 : 0);
    add (row, "%s[ %s%s", held ? INVERSE : "", label, buttons[b].color ? " " : "");
    if (buttons[b].color) {
      addLed (row, pump_condition (buttons[b].condition), buttons[b].color);
      if (held) add (row, INVERSE);
    }
    add (row, " ]" RESET " ");
    add (keys, "%-*s", buttonWidth[b] + 1, buttons[b].key);
    col += buttonWidth[b] + 1;
  }
  drawRow (BUTTON_ROW, row);
  drawRow (BUTTON_ROW + 1, keys);
}

/* Rows below the panel: serial monitor and input line */
static void drawSerial (void) {
  char row[ROW_SIZE];
  int  rows  = screenRows - PANEL_ROWS - 1;
  int  total = logCount + (logLastLen ? 1 : 0);
  int  max   = total > rows ? total - rows : 0;
  if (scrollBack > max) scrollBack = max;
  if (scrollBack < 0)   scrollBack = 0;
  int first = max - scrollBack;
  logLast[logLastLen] = 0;
  for (int i = 0; i < rows; i++) {
    int line = first + i;
    const char *text = line < logCount ? logLines[line] : line < total ? logLast : "";
    int own = text[0] == '[' || text[0] == '>';  // line of the simulator, not of the firmware
    snprintf (row, sizeof row, "%s %s", own ? HINT : "", text);
    drawRow (PANEL_ROWS + 1 + i, row);
  }
  snprintf (row, sizeof row, BOLD " > " RESET "%s" INVERSE " " RESET, input);
  drawRow (screenRows, row);
}

/* Draw everything that has changed */
static void draw (void) {
  struct winsize w;
  char row[ROW_SIZE];
  if (ioctl (STDOUT_FILENO, TIOCGWINSZ, &w) || !w.ws_row || !w.ws_col) { w.ws_row = 24; w.ws_col = 80; }
  if (w.ws_row > MAX_ROWS) w.ws_row = MAX_ROWS;
  if (w.ws_row != screenRows || w.ws_col != screenCols) {
    screenRows = w.ws_row;
    screenCols = w.ws_col;
    memset (screen, 0, sizeof screen);
    termPuts (RESET "\033[2J");
  }
  if (screenRows < MIN_ROWS) {
    drawRow (1, "Window too small");
    return;
  }
  drawTitle ();
  drawStatus ();
  drawButtons ();
  drawRow (PANEL_ROWS - 1, keyRelease ?
           HINT " Hold Button: mouse button or ^S, or ^L to press and ^L to release     Quit: ^C" :
           HINT " Hold Button: mouse button, or ^L to press and ^L to release     Quit: ^C");
  const char *title = scrollBack ? "Serial monitor (scrolled, PgDn) " : "Serial monitor ";
  int fill = screenCols - 2 - (int)strlen (title);
  snprintf (row, sizeof row, " " BOLD "%s" RESET, title);
  for (int i = 0; i < fill && strlen (row) < ROW_SIZE - 8; i++) add (row, "─");
  drawRow (PANEL_ROWS, row);
  drawSerial ();
}


/* ---- Main loop ---- */

static uint64_t wallMs (void) {
  struct timespec t;
  clock_gettime (CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}

/* Simulate the given time in steps of 1 ms. Returns -1 if the CPU stopped. */
static int simulate (uint64_t ms) {
  uint64_t start = wallMs ();
  while (ms--) {
    if (pump_run_until (board_cycle () + SIM_FREQUENCY / 1000)) return -1;
    if (swClickEnd && board_ms () >= swClickEnd) {
      swClickEnd = 0;
      swUpdate ();
    }
    if (wallMs () - start > MAX_LAG_MS) break;  // too slow: drop the rest, stay responsive
  }
  return 0;
}

/* simavr logger: its output would disturb the screen, a stopped CPU is reported by main () */
static void quietLogger (struct avr_t *avr, const int level, const char *format, va_list args) {
  (void)avr;
  (void)level;
  (void)format;
  (void)args;
}

int main (int argc, char **argv) {
  if (argc < 2 || argc > 3) {
    fprintf (stderr, "usage: %s <firmware.elf> [<EEPROM file>]\n", argv[0]);
    return 2;
  }
  eepromFile = argc > 2 ? argv[2] : "pump-eeprom.bin";
  avr_global_logger_set (quietLogger);
  if (board_init (argv[1])) return 2;
  eepromLoad ();
  pump_init ();
  varG = board_symbol ("G");
  if (termBegin ()) return 2;

  uint64_t last = wallMs (), saved = last;
  int      resets = 0, stopped = 0;
  while (!quit && !stopped) {
    struct pollfd p = { .fd = STDIN_FILENO, .events = POLLIN };
    uint64_t now = wallMs ();
    if (now - last < FRAME_MS) poll (&p, 1, (int)(FRAME_MS - (now - last)));
    readKeys ();
    now = wallMs ();
    uint64_t ms = now - last;
    last = now;
    if (ms > MAX_LAG_MS) ms = MAX_LAG_MS;  // e.g. after the computer was asleep
    // Real time while the user holds SW1: otherwise a click would be a long press
    stopped = simulate (ms * (uint64_t)(swMouse || swKey || swHold ? 1 : speeds[speed])) != 0;
    logUpdate ();
    if (board_unexpected_resets () != resets) {
      resets = board_unexpected_resets ();
      logMessage ("[unexpected reset of the controller, e.g. by the watchdog]");
    }
    if (now - saved >= EEPROM_SAVE_MS) {
      saved = now;
      eepromSave ();
    }
    draw ();
  }
  eepromSave ();
  termEnd ();
  if (stopped) {
    fprintf (stderr, "the simulated CPU has stopped (crash)\n");
    return 1;
  }
  return 0;
}
