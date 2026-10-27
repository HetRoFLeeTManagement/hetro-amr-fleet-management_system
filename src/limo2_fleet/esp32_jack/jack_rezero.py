#!/usr/bin/env python3
"""jack_rezero.py - bring the screw jack back to the bottom by hand, then record state 0.

2026-10-07 (v2, hold-to-move). For when the saved state is UNKNOWN and the jack sits
somewhere in the middle. Never runs a full timed sequence.

    ssh -t agilex@192.168.0.141 '~/esp32_jack/jack_rezero.py'
    (stop jack_server first - it owns the ESP32; this tool says so if it is running)

Keys
    hold Down arrow (or s)   jack DOWN (CCW) at 60 % - stops when you let go
    hold Up arrow   (or w)   jack UP   (CW)  at 60 % - stops when you let go
    space                    stop now
    Ctrl+C / q               stop and quit -> asks "fully DOWN?"  Enter = yes -> state 0

How "let go" works: a terminal reports key presses only, never releases. A held key
auto-repeats, so the motor runs while repeats keep coming and stops ~0.2 s after they
stop. The first repeat comes only after the keyboard's repeat delay (~0.5 s), so a short
tap moves the jack for ~0.6 s. The ESP32 still stops any run after 10 s by itself.
"""

import os
import select
import signal
import sys
import termios
import threading
import time
import tty

import serial

from jack_serial import Esp32Jack, JackError, mark_manual
import jack_state as js

DUTY = 60                 # fixed, as the full sequences
FIRST_REPEAT_S = 0.6      # wait this long for the first auto-repeat after a press
HOLD_GAP_S = 0.2          # once repeating: this long without a repeat = key released


def read_key(fd):
    ch = os.read(fd, 1).decode(errors='ignore')
    if ch == '\x1b':
        if select.select([fd], [], [], 0.02)[0]:
            return {'[A': 'UP', '[B': 'DOWN'}.get(os.read(fd, 2).decode(errors='ignore'), '')
        return ''
    return {'w': 'UP', 'W': 'UP', 's': 'DOWN', 'S': 'DOWN'}.get(ch, ch)


class Rezero:
    def __init__(self, jack):
        self.jack = jack
        self.moving = None          # None / 'UP' / 'DOWN'
        self.since = 0.0
        self.total = {'UP': 0.0, 'DOWN': 0.0}
        self.last = ''
        self.alive = True
        self.out = threading.Lock()

    def reader(self):
        while self.alive and self.jack.ser.is_open:
            try:
                text = self.jack.readline()
            except (serial.SerialException, OSError):
                self.last, self.moving = 'SERIAL LINK LOST', None
                return
            if text:
                # Only the ESP32's own 10 s cap ends a run behind our back. 'DONE STOPPED'
                # answers OUR stop - after a quick direction change it arrives while the
                # NEW run is going, and must not clear self.moving (release detection).
                if text.startswith('DONE MAX_TIME'):
                    self._account()
                    self.moving = None
                if not text.startswith('OK'):
                    self.last = text
                self.show()

    def _account(self):
        if self.moving:
            self.total[self.moving] += time.monotonic() - self.since

    def start(self, d):
        if self.moving == d:
            return
        if self.moving:
            self.stop()
        self.jack.send(f'{"CW" if d == "UP" else "CCW"} 0 {DUTY}')   # 0 = until STOP
        self.moving, self.since = d, time.monotonic()

    def stop(self):
        self._account()
        self.jack.send('STOP')
        self.moving = None

    def show(self):
        state = f'MOVING {self.moving}' if self.moving else 'stopped'
        with self.out:
            sys.stdout.write(f'\r\x1b[2K  [{state:^11}]  PWM {DUTY}%   ran up {self.total["UP"]:.1f}s '
                             f'/ down {self.total["DOWN"]:.1f}s   {self.last}')
            sys.stdout.flush()


def main():
    if not sys.stdin.isatty():
        print('run this in a terminal:  ssh -t agilex@192.168.0.141 ~/esp32_jack/jack_rezero.py',
              file=sys.stderr)
        return 1
    lock = js.JackLock('jack_rezero')
    try:
        lock.acquire()
    except js.JackBusy as e:
        print(f'ERROR: {e}\n  stop the jack server first, e.g. on limo2:  '
              f'kill -INT $(pgrep -f "[j]ack_server.py")', file=sys.stderr)
        return 1
    js.recover('jack_rezero')
    print(f'saved jack state: {js.read_state()}')
    print('connecting to the ESP32 (it reboots when the port opens)...')
    try:
        jack = Esp32Jack()
    except (JackError, serial.SerialException) as e:
        lock.release()
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    mark_manual(jack, 'jack_rezero')         # first move -> UNKNOWN until confirmed at exit
    js.log('REZERO start', state=js.read_state(), src='jack_rezero')
    print('hold Down/Up arrow to move (60 %), let go to stop, space = stop, Ctrl+C = finish')

    rz = Rezero(jack)
    threading.Thread(target=rz.reader, daemon=True).start()
    # a dropped ssh session must stop the motor too
    def hangup(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, hangup)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    last_key, repeats = 0.0, 0
    try:
        tty.setcbreak(fd)
        rz.show()
        while True:
            now = time.monotonic()
            if select.select([fd], [], [], 0.02)[0]:
                k = read_key(fd)
                if k in ('UP', 'DOWN'):
                    if rz.moving == k:
                        repeats += 1                 # auto-repeat of the held key
                    else:
                        rz.start(k)
                        repeats = 0
                    last_key = now
                elif k == ' ':
                    if rz.moving:
                        rz.stop()
                elif k in ('q', 'Q'):
                    break
                rz.show()
            if rz.moving and now - last_key > (FIRST_REPEAT_S if repeats == 0 else HOLD_GAP_S):
                rz.stop()                            # key released
                rz.show()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            jack.send('STOP')
        except (serial.SerialException, OSError):
            pass
        rz._account()
        rz.moving = None
        rz.alive = False                  # silence the status line before the question
        time.sleep(0.15)
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        signal.signal(signal.SIGHUP, signal.SIG_DFL)

    print(f'\nmotor stopped. ran up {rz.total["UP"]:.1f}s, down {rz.total["DOWN"]:.1f}s')
    try:
        ans = input('Is the jack FULLY DOWN now (you can see it)? [Enter = yes / n = no] ').strip().lower()
    except (EOFError, KeyboardInterrupt):
        ans = 'n'
    old = js.read_state()
    if ans in ('', 'y', 'yes'):
        js.write_state(js.DOWN)
        js.log('SET_STATE', state=f'{old}->0', src='jack_rezero', user=os.environ.get('USER', '?'),
               note=f'rezero: confirmed fully down (ran up {rz.total["UP"]:.1f}s down {rz.total["DOWN"]:.1f}s)')
        print('saved jack state: 0 (DOWN) - ready for deliveries')
    else:
        print(f'saved jack state stays {old}' + ('' if old in ('0', '1') else ' - automatic moves blocked'))
    js.log('REZERO end', state=js.read_state(), src='jack_rezero')
    jack.close()
    lock.release()
    return 0


if __name__ == '__main__':
    sys.exit(main())
