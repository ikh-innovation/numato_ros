#!/usr/bin/env python
"""Pseudo-terminal emulation of a Numato Lab 32 channel USB GPIO module.

Used by the numato_ros tests. The device answers like the real firmware: it echoes the
command, terminates the echo with "\\n\\r", prints the payload (if any) followed by "\\n\\r"
and ends every answer with the ">" prompt. Faults can be injected to exercise the driver's
error handling, and the device can be "unplugged" (the pty is hung up and the symlink removed)
and "replugged".
"""
import os
import select
import threading
import time
import tty

PROMPT = '>'


def index_to_pin(index):
    """Inverse of the driver's pin_to_index: '0'-'9' -> 0-9, 'A'-'V' -> 10-31."""
    if index.isdigit():
        return int(index)
    return ord(index.upper()) - 55


class FakeNumato(object):
    """Fake Numato device served on a pty that is reachable through ``link_path``."""

    # Fault modes
    OK = 'ok'
    GARBAGE = 'garbage'      # readall payload is 8 non-hex characters
    SILENT = 'silent'        # nothing is answered
    BAD_ECHO = 'bad_echo'    # the echo does not match the command
    SHORT = 'short'          # readall payload is too short
    NO_PROMPT = 'no_prompt'  # the answer never ends with the prompt
    SLOW = 'slow'            # the answer is delayed by ``slow_delay`` seconds

    def __init__(self, link_path, pins=0):
        self.link_path = link_path
        self.lock = threading.Lock()
        self.pins = pins            # 32 bit mask returned by "gpio readall"
        self.glitches = []          # masks returned once each by the next "gpio readall"s
        self.fault = self.OK
        self.slow_delay = 0.0
        self.commands = []          # every command received, in order
        self.readall_count = 0
        self.master = None
        self.slave = None
        self.thread = None
        self.running = False

    # ---------------------------------------------------------------- lifecycle
    def plug(self):
        """Create the pty, the symlink and start serving."""
        master, slave = os.openpty()
        tty.setraw(slave)
        self.master, self.slave = master, slave
        link_dir = os.path.dirname(self.link_path)
        if link_dir and not os.path.isdir(link_dir):
            os.makedirs(link_dir)
        self._remove_link()
        os.symlink(os.ttyname(slave), self.link_path)
        self.running = True
        self.thread = threading.Thread(target=self._serve)
        self.thread.daemon = True
        self.thread.start()

    def unplug(self):
        """Hang up the pty (the driver sees EIO) and remove the symlink."""
        self.running = False
        self._remove_link()
        if self.thread is not None:
            self.thread.join(2.0)
        for fd in (self.master, self.slave):
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self.master = self.slave = None

    def _remove_link(self):
        try:
            os.unlink(self.link_path)
        except OSError:
            pass

    # ---------------------------------------------------------------- state
    def set_pin(self, pin, value):
        with self.lock:
            if value:
                self.pins |= (1 << pin)
            else:
                self.pins &= ~(1 << pin)

    def set_fault(self, fault, slow_delay=0.0):
        with self.lock:
            self.fault = fault
            self.slow_delay = slow_delay

    def add_glitch(self, mask):
        with self.lock:
            self.glitches.append(mask)

    def get_commands(self):
        with self.lock:
            return list(self.commands)

    def clear_commands(self):
        with self.lock:
            del self.commands[:]

    def output_commands(self):
        """Only the "gpio set/clear" commands as (action, pin) tuples."""
        result = []
        for cmd in self.get_commands():
            parts = cmd.split()
            if len(parts) == 3 and parts[0] == 'gpio' and parts[1] in ('set', 'clear'):
                result.append((parts[1], index_to_pin(parts[2])))
        return result

    # ---------------------------------------------------------------- server
    def _serve(self):
        buf = ''
        while self.running:
            try:
                ready, _, _ = select.select([self.master], [], [], 0.05)
                if not ready:
                    continue
                data = os.read(self.master, 1024)
            except (OSError, ValueError, select.error):
                break
            if not data:
                continue
            buf += data
            while '\r' in buf:
                line, buf = buf.split('\r', 1)
                self._handle(line)

    def _handle(self, line):
        with self.lock:
            self.commands.append(line)
            fault = self.fault
            delay = self.slow_delay
            payload = None
            parts = line.split()
            if line == 'gpio readall':
                self.readall_count += 1
                mask = self.glitches.pop(0) if self.glitches else self.pins
                payload = '%08x' % mask
            elif len(parts) == 3 and parts[0] == 'gpio' and parts[1] in ('set', 'clear'):
                pin = index_to_pin(parts[2])
                if parts[1] == 'set':
                    self.pins |= (1 << pin)
                else:
                    self.pins &= ~(1 << pin)

        if fault == self.SILENT:
            return
        echo = line
        if fault == self.BAD_ECHO:
            echo = 'gpio xyz'
        if payload is not None and fault == self.GARBAGE:
            payload = 'zzzzzzzz'
        if payload is not None and fault == self.SHORT:
            payload = payload[:3]
        answer = echo + '\n\r'
        if payload is not None:
            answer += payload + '\n\r'
        if fault != self.NO_PROMPT:
            answer += PROMPT
        if fault == self.SLOW:
            time.sleep(delay)
        try:
            os.write(self.master, answer)
        except OSError:
            pass
