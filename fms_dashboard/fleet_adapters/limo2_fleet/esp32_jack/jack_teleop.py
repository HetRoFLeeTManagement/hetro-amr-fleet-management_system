#!/usr/bin/env python3
"""jack_teleop.py - keyboard control of the screw-jack motor (ESP32 + BTS7960).

EXPERIMENTAL, 2026-10-06. Uses Esp32Jack from jack_serial.py and the v2 firmware as is.
2026-10-07: takes jack.lock (refused while jack_server runs) and sets the saved jack state
to UNKNOWN on the first move - free driving moves the jack by an unknown amount. Afterwards
check the jack and run: jack_ctl.py set-state 0|1

    ./jack_teleop.py              # auto-detect the ESP32 port
    ./jack_teleop.py --port /dev/ttyUSB0 --duty 30 --invert

Keys
    w / Up arrow      run CW   (keeps running until stop; ESP32 cuts off after 10 s)
    s / Down arrow    run CCW
    d                 reverse direction (while running: stop, then the other way)
    + / = / Right     PWM +5 %          - / Left   PWM -5 %
    1..9 / 0          PWM 10..90 % / 100 %
    space / x         STOP
    q / Ctrl+C        STOP and quit (the motor is always stopped on exit)
"""

import argparse
import os
import select
import sys
import termios
import threading
import time
import tty

import serial

from jack_serial import Esp32Jack, JackError, DEFAULT_DUTY, mark_manual
import jack_state as js

STEP = 5
MIN_DUTY = 5

HELP = ("keys: w/Up=CW  s/Down=CCW  d=reverse  +/-/Left/Right=PWM±5  1-9/0=PWM 10-100  "
        "space=STOP  q/Ctrl+C=quit")


class Teleop:
    def __init__(self, jack, duty):
        self.jack = jack
        self.duty = max(MIN_DUTY, min(100, duty))
        self.running = None          # None, 'CW' or 'CCW' (as the user sees it)
        self.last = ''               # last line from the ESP32
        self.alive = True
        self.lock = threading.Lock()

    # -- display ----------------------------------------------------------------
    def show(self):
        state = f'RUN {self.running}' if self.running else 'STOPPED'
        bar = '#' * (self.duty // 5) + '.' * (20 - self.duty // 5)
        line = f'\r\x1b[2K  [{state:^8}]  PWM {self.duty:3d}% [{bar}]   esp32: {self.last}'
        with self.lock:
            sys.stdout.write(line)
            sys.stdout.flush()

    # -- ESP32 replies (reader thread) ----------------------------------------------
    def reader(self):
        while self.alive and self.jack.ser.is_open:
            try:
                text = self.jack.readline()
            except (serial.SerialException, OSError):
                self.last = 'SERIAL LINK LOST'
                self.running = None
                self.show()
                return
            if not text:
                continue
            self.last = text
            if text.startswith('DONE'):        # timed out (10 s cap) or stopped
                self.running = None
            elif text.startswith('ERR'):
                self.running = None if 'busy' not in text else self.running
            self.show()

    # -- commands -----------------------------------------------------------------
    def run(self, direction):
        if self.running == direction:
            return
        if self.running:
            self.jack.send('STOP')
            time.sleep(0.05)
        self.jack.send(f'{self.jack.direction(direction)} 0 {self.duty}')   # 0 = until STOP
        self.running = direction

    def stop(self):
        self.jack.send('STOP')
        self.running = None

    def set_duty(self, duty):
        self.duty = max(MIN_DUTY, min(100, duty))
        self.jack.send(f'SPEED {self.duty}')     # applies immediately if running
        self.show()

    def key(self, k):
        if k in ('w', 'W', 'UP'):
            self.run('CW')
        elif k in ('s', 'S', 'DOWN'):
            self.run('CCW')
        elif k in ('d', 'D'):
            self.run('CCW' if self.running == 'CW' else 'CW')
        elif k in (' ', 'x', 'X'):
            self.stop()
        elif k in ('+', '=', 'RIGHT'):
            self.set_duty(self.duty + STEP)
        elif k in ('-', '_', 'LEFT'):
            self.set_duty(self.duty - STEP)
        elif k.isdigit():
            self.set_duty(100 if k == '0' else int(k) * 10)
        elif k in ('q', 'Q'):
            return False
        self.show()
        return True


def read_key(fd):
    """One key press from a cbreak terminal; arrow keys come back as UP/DOWN/LEFT/RIGHT."""
    ch = os.read(fd, 1).decode(errors='ignore')
    if ch == '\x1b':
        if select.select([fd], [], [], 0.02)[0]:
            seq = os.read(fd, 2).decode(errors='ignore')
            return {'[A': 'UP', '[B': 'DOWN', '[C': 'RIGHT', '[D': 'LEFT'}.get(seq, '')
        return ''
    return ch


def main():
    ap = argparse.ArgumentParser(description='keyboard control of the screw-jack motor')
    ap.add_argument('--port', help='serial port (default: auto, never the lidar)')
    ap.add_argument('--duty', type=int, default=30, help='starting PWM %% (default 30)')
    ap.add_argument('--invert', action='store_true', help='swap CW and CCW')
    a = ap.parse_args()

    if not sys.stdin.isatty():
        print('run this in a terminal (needs the keyboard)', file=sys.stderr)
        return 1

    lock = js.JackLock('jack_teleop')
    try:
        lock.acquire()
    except js.JackBusy as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    js.recover('jack_teleop')
    print(f'saved jack state: {js.read_state()} (becomes UNKNOWN on the first move)')
    print('connecting to the ESP32 (it reboots when the port opens)...')
    try:
        jack = Esp32Jack(a.port, invert=a.invert)
    except (JackError, serial.SerialException) as e:
        lock.release()
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        lock.release()
        print('\ncancelled before connecting - motor was never started')
        return 130
    mark_manual(jack, 'jack_teleop')

    tele = Teleop(jack, a.duty)
    jack.send(f'SPEED {tele.duty}')
    print(f'connected to {jack.port}' + ('  (CW/CCW inverted)' if a.invert else ''))
    print(HELP)
    threading.Thread(target=tele.reader, daemon=True).start()

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)            # keys arrive one by one; Ctrl+C still raises KeyboardInterrupt
        tele.show()
        while True:
            if select.select([fd], [], [], 0.1)[0]:
                if not tele.key(read_key(fd)):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        tele.alive = False
        try:
            jack.send('STOP')
        except (serial.SerialException, OSError):
            pass
        jack.close()                 # sends STOP again, then closes the port
        lock.release()
        print('\nmotor stopped, port closed')
        if js.read_state() == js.UNKNOWN:
            print('jack state is UNKNOWN - check the jack, then: ./jack_ctl.py set-state 0|1')
    return 0


if __name__ == '__main__':
    sys.exit(main())
