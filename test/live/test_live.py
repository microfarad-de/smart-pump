#!/usr/bin/env python3
#
# Smart Water Pump interactive simulator: test of the user interface
#
# Runs pump-live in a pseudo terminal, operates it with the mouse and the keyboard and
# checks what is shown on the screen. Needs only the Python standard library.
#
# Usage: test_live.py <pump-live> <firmware.elf>     (or: make -C test live-test)
#
# This source file is part of the Smart Water Pump Arduino firmware
# found under http://www.github.com/microfarad-de/smart-pump
#
# Copyright (C) 2027 Karim Hraibi (khraibi at gmail.com)
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#

import codecs
import fcntl
import os
import pty
import re
import select
import signal
import struct
import sys
import tempfile
import termios
import time

ROWS, COLS = 40, 100

# Rows of the panel, see live.c
TITLE, STATUS, BUTTONS, DIVIDER = 1, 3, 5, 8

# Time to wait after the end of a long press of Button before the next press. The firmware acts
# on a long press while the button is still held, so its reaction does not show that the
# button has been released, and it ignores a release of less than 40 ms (debouncing).
DEBOUNCE = 0.3


def ctrl(letter):
    """Character sent by the Ctrl key together with a letter"""
    return chr(ord(letter) & 0x1F)


class Simulator:
    """pump-live in a pseudo terminal, with a minimal emulation of the screen"""

    def __init__(self, binary, elf, eeprom):
        self.cells = {}        # row -> text
        self.row = self.col = 1
        self.pending = ""      # incomplete control sequence
        self.raw = ""          # everything received
        self.decoder = codecs.getincrementaldecoder("utf-8")()
        self.pid, self.fd = pty.fork()
        if self.pid == 0:
            os.execv(binary, [binary, elf, eeprom])
        self.resize(ROWS, COLS)

    def resize(self, rows, cols):
        self.rows = rows
        fcntl.ioctl(self.fd, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))

    def receive(self, timeout):
        """Process the output that arrives within the timeout, False after the end"""
        if select.select([self.fd], [], [], timeout)[0]:
            try:
                data = os.read(self.fd, 65536)
            except OSError:
                return False
            if not data:
                return False
            text = self.decoder.decode(data)
            self.raw += text
            self.display(text)
        return True

    def display(self, text):
        """Emulate the few control sequences that live.c uses"""
        text = self.pending + text
        self.pending = ""
        i = 0
        while i < len(text):
            if text[i] == "\033":
                match = re.match(r"\033\[[<-?0-9;]*[@-~]", text[i:])
                if not match:
                    self.pending = text[i:]
                    return
                seq = match.group(0)
                if seq.endswith("H"):
                    self.row, self.col = map(int, seq[2:-1].split(";"))
                elif seq.endswith("K"):
                    self.cells[self.row] = self.line(self.row)[: self.col - 1]
                elif seq == "\033[2J":
                    self.cells = {}
                i += len(seq)
                continue
            line = self.line(self.row).ljust(self.col - 1)
            self.cells[self.row] = line[: self.col - 1] + text[i] + line[self.col :]
            self.col += 1
            i += 1

    def line(self, row):
        return self.cells.get(row, "")

    def text(self):
        return "\n".join(self.line(r).rstrip() for r in range(1, self.rows + 1))

    def run(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and self.receive(0.02):
            pass

    def wait(self, condition, seconds=5.0):
        """Run until the condition is met, False after the given time"""
        end = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > end or not self.receive(0.02):
                return False
        return True

    def type(self, text):
        os.write(self.fd, text.encode())

    def mouse(self, label, down):
        """Press or release the left mouse button on a button of the panel"""
        col = self.line(BUTTONS).index("[ " + label) + 3
        self.type(f"\033[<0;{col};{BUTTONS}{'M' if down else 'm'}")

    def click(self, label, seconds=0.15):
        self.mouse(label, True)
        self.run(seconds)
        self.mouse(label, False)

    def exit_status(self):
        """Read the remaining output and return the exit status of the process"""
        while self.receive(1.0):
            pass
        return os.waitstatus_to_exitcode(os.waitpid(self.pid, 0)[1])


failures = 0


def check(sim, what, ok):
    global failures
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures += 1
        print("\n".join("      | " + line for line in sim.text().splitlines()))


def expect(sim, what, row, *texts, seconds=5.0):
    """Wait until all texts are shown in a row, or anywhere if row is None"""

    def shown():
        where = sim.text() if row is None else sim.line(row)
        return all(t in where for t in texts)

    check(sim, what, sim.wait(shown, seconds))


def test_operation(sim, eeprom):
    # The first start of a new binary can take several seconds on macOS
    expect(sim, "start: banner and error state", None, "S M A R T", "State: ERROR", seconds=30)
    dark = sim.wait(lambda: "LED: ○" in sim.line(STATUS), 2)
    check(sim, "status LED blinks", dark and sim.wait(lambda: "LED: ●" in sim.line(STATUS), 2))

    # Calibration with the mouse and with the keyboard
    sim.mouse("Button", True)
    expect(sim, "Button held with the mouse", TITLE, "Button held")
    sim.run(5.3)
    sim.mouse("Button", False)
    expect(sim, "long press starts the calibration", STATUS, "State: CAL pump", "Pump: ● on")
    sim.run(DEBOUNCE)
    sim.click("Button", 1.3)
    sim.run(DEBOUNCE)
    expect(sim, "pumping current stored", STATUS, "State: CAL dry")
    sim.click("Dry run")
    expect(sim, "dry run turned on with the mouse", BUTTONS, "Dry run ●")
    sim.run(0.5)
    sim.type(ctrl("L"))
    sim.run(1.4)
    sim.type(ctrl("L"))
    sim.run(DEBOUNCE)
    expect(sim, "dry run current stored, Button held with ^L", STATUS, "State: OFF")
    sim.type(ctrl("D"))
    expect(sim, "dry run turned off with ^D", BUTTONS, "Dry run ○")
    sim.type("r\r")
    expect(sim, "serial command", None, "I_pump      = 860", "I_dry       = 139")

    # Start and stop, conditions
    sim.type(ctrl("S"))
    expect(sim, "^S starts the pump", STATUS, "State: PUMP", "I_adc: 860")
    sim.type(ctrl("S"))
    expect(sim, "^S stops the pump", STATUS, "State: OFF", "Pump: ○ off")
    sim.run(0.5)
    sim.click("Button")
    expect(sim, "short click starts the pump", STATUS, "State: PUMP")
    sim.type(ctrl("F"))
    expect(sim, "frost stops the pump", STATUS, "State: OFF")
    sim.type(ctrl("D"))
    expect(sim, "dry run turns frost off", BUTTONS, "Dry run ●", "Frost ○")
    sim.type(ctrl("D"))
    sim.run(0.5)
    sim.type(ctrl("S"))
    expect(sim, "pump started again", STATUS, "State: PUMP")
    sim.type(ctrl("T"))
    expect(sim, "full tank leads to standby", STATUS, "State: STANDBY")
    sim.run(1)
    sim.type(ctrl("T"))
    expect(sim, "top-up", STATUS, "State: PUMP")
    sim.type("t 4\r")
    expect(sim, "trace log", None, "OFF frost I=1023", "STANDBY L=", "PUMP L=")

    # Input line
    sim.type("\033[A")
    expect(sim, "up key recalls the last command", sim.rows, "> t 4")
    sim.type("x\x7f" + ctrl("U"))
    check(sim, "input line cleared", sim.wait(lambda: sim.line(sim.rows).strip() == ">"))
    sim.type("\033")
    sim.run(0.2)
    sim.type("s\r")
    expect(sim, "ESC key does no harm", None, "Real-time readings:")

    # Fast-forward
    sim.type(ctrl("X") + ctrl("X"))
    expect(sim, "100 times faster", BUTTONS, "Speed x100")
    expect(sim, "pump timeout after 10 min", STATUS, "State: OFF", seconds=20)
    sim.type("t 1\r")
    expect(sim, "timeout in the trace log", None, "OFF timeout")
    sim.click("Button")
    expect(sim, "a click is no long press at 100 times", STATUS, "State: PUMP", seconds=2)
    sim.mouse("Button", True)
    sim.mouse("Button", False)
    expect(sim, "very short click", STATUS, "State: OFF", seconds=2)
    sim.type(ctrl("X"))
    expect(sim, "real time again", BUTTONS, "Speed x1 ")

    # Serial monitor, reset, window size
    sim.type("h\rh\rh\rh\r")
    sim.run(1)
    sim.type("\033[5~")
    expect(sim, "page up scrolls back", DIVIDER, "scrolled")
    sim.type("\033[<65;5;20M" * 10)
    check(sim, "mouse wheel scrolls down", sim.wait(lambda: "scrolled" not in sim.line(DIVIDER)))
    sim.type(ctrl("R"))
    expect(sim, "reset", None, "[reset]", "+ + +  S M A R T")
    sim.resize(24, 80)
    expect(sim, "smaller window", 24, " >")
    sim.type(ctrl("L"))
    expect(sim, "Button held in the small window", TITLE, "Button held")
    width = max(len(sim.line(r).rstrip()) for r in range(1, 25))
    check(sim, f"fits into 80 columns ({width})", width <= 80)
    sim.type(ctrl("L"))
    sim.run(0.3)

    sim.type(ctrl("C"))
    check(sim, "^C quits", sim.exit_status() == 0)
    check(sim, "terminal restored", sim.raw.endswith("\033[?1049l") and "\033[?1000l" in sim.raw)
    check(sim, "EEPROM file written", os.path.exists(eeprom) and os.path.getsize(eeprom) == 1024)


def test_restart(sim):
    expect(sim, "calibration kept", STATUS, "State: OFF")
    sim.type("t\r")
    expect(sim, "trace log kept", None, "OFF timeout")
    os.kill(sim.pid, signal.SIGTERM)
    check(sim, "SIGTERM quits", sim.exit_status() == 0)
    check(sim, "terminal restored after SIGTERM", sim.raw.endswith("\033[?1049l"))


def test_key_release(sim):
    """Terminal that reports the release of a key: ^S holds Button as long as the key is held"""

    def key(letter, event=1, modifiers=5):
        sim.type(f"\033[{ord(letter)};{modifiers}:{event}u")

    expect(sim, "calibrated", STATUS, "State: OFF", seconds=30)
    check(sim, "asks for the release reports", "\033[>3u\033[?u" in sim.raw)
    sim.type("\033[?3u")
    expect(sim, "release reports in use", DIVIDER - 1, "mouse button or ^S")
    key("s")
    key("s", 3)
    expect(sim, "very short ^S starts the pump", STATUS, "State: PUMP")
    sim.run(DEBOUNCE)
    key("s")
    key("s", 3, 1)
    expect(sim, "^S stops the pump, Ctrl released first", STATUS, "State: OFF")
    sim.run(DEBOUNCE)
    key("s")
    expect(sim, "^S held", TITLE, "Button held")
    for _ in range(53):
        key("s", 2)
        sim.run(0.1)
    check(sim, "key repeat does not release", "Button held" in sim.line(TITLE))
    key("s", 3)
    check(sim, "^S released", sim.wait(lambda: "held" not in sim.line(TITLE)))
    expect(sim, "long press starts the calibration", STATUS, "State: CAL pump")
    sim.type("\033[?0u")
    expect(sim, "release reports off", DIVIDER - 1, "mouse button, or ^L")
    sim.type("\033[?3u")

    # The other Ctrl keys and the input line
    for letter, label in (("d", "Dry run"), ("f", "Frost"), ("t", "Tank full")):
        key(letter)
        key(letter, 3)
        expect(sim, f"^{letter.upper()} as a key report", BUTTONS, label + " ●")
    key("x")
    key("x", 3)
    expect(sim, "^X as a key report", BUTTONS, "Speed x10 ")
    key("l")
    key("l", 2)
    key("l", 3)
    sim.run(0.2)
    expect(sim, "^L holds Button", TITLE, "Button held")
    key("l")
    check(sim, "^L releases Button", sim.wait(lambda: "held" not in sim.line(TITLE)))
    sim.type("s\r")
    expect(sim, "serial command", None, "Real-time readings:")
    sim.type("\033[1;1:1A\033[1;1:3A")
    expect(sim, "up key with release", sim.rows, "> s")
    key("u")
    check(sim, "^U clears the input line", sim.wait(lambda: sim.line(sim.rows).strip() == ">"))
    key("r")
    key("r", 3)
    expect(sim, "^R as a key report", None, "[reset]")
    sim.resize(24, 80)
    sim.run(0.5)
    width = max(len(sim.line(r).rstrip()) for r in range(1, 25))
    check(sim, f"fits into 80 columns ({width})", width <= 80)
    key("c")
    check(sim, "^C as a key report quits", sim.exit_status() == 0)
    check(sim, "release reports turned off", "\033[<u" in sim.raw)


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: test_live.py <pump-live> <firmware.elf>")
    binary, elf = sys.argv[1:]
    with tempfile.TemporaryDirectory() as folder:
        eeprom = os.path.join(folder, "eeprom.bin")
        test_operation(Simulator(binary, elf, eeprom), eeprom)
        test_restart(Simulator(binary, elf, eeprom))
        test_key_release(Simulator(binary, elf, eeprom))
    print("all checks passed" if not failures else f"{failures} checks failed")
    sys.exit(1 if failures else 0)


main()
