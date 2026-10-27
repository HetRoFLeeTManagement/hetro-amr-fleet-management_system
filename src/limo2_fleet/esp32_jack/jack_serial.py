#!/usr/bin/env python3
"""jack_serial.py - drive limo2's screw-jack motor (ESP32 + BTS7960) over USB serial.

EXPERIMENTAL, 2026-10-06. Plain serial on purpose: micro-ROS needs XRCE-DDS, the fleet
runs rmw_zenoh, so the ESP32 is a dumb serial device and this file is the bridge.
Firmware protocol: esp32_jack_firmware.ino (v2).

JACK STATE (2026-10-07, jack_state.py): every command that opens the port takes jack.lock
(refused while jack_server or another tool owns the ESP32) and obeys the saved state:
    python3 jack_serial.py on  | up               # FULL up sequence (CW 3.5 s @ 60 %), only from 0
    python3 jack_serial.py off | down             # FULL down sequence (CCW 3.3 s @ 60 %), only from 1
        --force                                   # override a refusal (logged) - you can break the jack
    python3 jack_serial.py cw  --secs 2 --duty 60 # RAW manual move -> saved state becomes UNKNOWN
    python3 jack_serial.py ccw --secs 0           # raw, until Ctrl+C (ESP32 caps at 10 s) -> UNKNOWN
    python3 jack_serial.py status | stop | ping | ports
    add --invert to swap CW/CCW for raw moves if the motor is wired the other way round
After raw moves, check the jack and run: jack_ctl.py set-state 0|1

One-shot calls open the port, which reboots most ESP32 boards first (~1 s).

Interactive (raw moves -> UNKNOWN; port stays open: speed changes and STOP work while running):
    python3 jack_serial.py interactive
      cw 2 60  | ccw 1.5 | cw 0 40 (until stop) | speed 30 | stop | status | ping | help | q

Port: auto = the only CP2102 (10c4:ea60) not on limo2's lidar socket 1-2.4; it refuses to
open whatever /dev/ydlidar points to. Override with --port /dev/ttyUSBx.

Library (for the RMF dispenser/ingestor handler node later):
    from jack_serial import Esp32Jack
    with Esp32Jack() as jack:
        jack.cw(2.0, duty=70)     # blocks until DONE, raises JackError on any failure
"""

import argparse
import os
import sys
import threading
import time

import serial
from serial.tools import list_ports

import jack_state as js

CP2102_VID, CP2102_PID = 0x10C4, 0xEA60
LIDAR_USB_LOCATION = '1-2.4'       # limo2: locked in /etc/udev/rules.d/ydlidar.rules (2026-10-06)
BAUD = 115200
DEFAULT_SECS = 2.0
DEFAULT_DUTY = 80
MAX_SECS = 10.0                    # must match MAX_MOVE_MS in the firmware
READY_TIMEOUT_S = 4.0              # opening the port resets the ESP32; wait for its banner
ACK_TIMEOUT_S = 1.5                # 'OK <dir>' normally arrives in ~2 ms
STATUS_TRIES = 3                   # STATUS/PING retries before the link counts as dead


class JackError(RuntimeError):
    pass


def candidate_ports():
    """All CP2102 serial ports as (device, usb_location)."""
    return [(p.device, (p.location or '').split(':')[0])
            for p in list_ports.comports()
            if p.vid == CP2102_VID and p.pid == CP2102_PID]


def lidar_device():
    return os.path.realpath('/dev/ydlidar') if os.path.exists('/dev/ydlidar') else None


def find_port():
    ports = [(d, loc) for d, loc in candidate_ports() if loc != LIDAR_USB_LOCATION]
    if not ports:
        raise JackError('no ESP32 found (no CP2102 outside the lidar socket '
                        f'{LIDAR_USB_LOCATION}). Is it plugged in with a DATA cable?')
    if len(ports) > 1:
        raise JackError(f'several candidate ports {ports}; pass --port explicitly')
    return ports[0][0]


class Esp32Jack:
    def __init__(self, port=None, baud=BAUD, verbose=False, invert=False):
        self.port = port or find_port()
        lid = lidar_device()
        if lid and os.path.realpath(self.port) == lid:
            raise JackError(f'{self.port} is the LIDAR (/dev/ydlidar) - refusing to open it')
        self.verbose = verbose
        self.invert = invert
        self.ser = serial.Serial()
        self.ser.port = self.port
        self.ser.baudrate = baud
        self.ser.timeout = 0.1
        # DTR/RTS low so the board's auto-reset circuit is not held in reset/bootloader.
        # Opening still reboots most ESP32 boards once - _wait_ready() handles that.
        self.ser.dtr = False
        self.ser.rts = False
        self._rx = b''               # own line buffer (see readline)
        self.ser.open()
        self._wait_ready()

    # -- plumbing ---------------------------------------------------------------
    def _log(self, msg):
        if self.verbose:
            print(msg, file=sys.stderr)

    def send(self, text):
        self._log(f'>> {text}')
        self.ser.write((text + '\n').encode())
        self.ser.flush()

    def flush_input(self):
        self.ser.reset_input_buffer()
        self._rx = b''

    def readline(self, deadline=None):
        """Next complete non-empty line, or None at the deadline (deadline None = one poll).

        Bytes are kept in self._rx until a '\n' arrives. pyserial's readline() returns a
        PARTIAL line when its timeout hits mid-line; both halves then failed to match and a
        reply was silently lost (2026-10-07: a lost 'OK CW' aborted a move half way)."""
        while True:
            nl = self._rx.find(b'\n')
            if nl >= 0:
                raw, self._rx = self._rx[:nl], self._rx[nl + 1:]
                text = raw.decode(errors='replace').strip()
                if text:
                    self._log(f'<< {text}')
                    return text
                continue
            if deadline is not None and time.monotonic() >= deadline:
                return None
            chunk = self.ser.read(self.ser.in_waiting or 1)     # waits <= ser.timeout
            if chunk:
                self._rx += chunk
            elif deadline is None:
                return None

    def _expect(self, prefixes, timeout):
        """Read lines until one starts with a prefix in `prefixes`; ERR raises."""
        deadline = time.monotonic() + timeout
        while True:
            text = self.readline(deadline)
            if text is None:
                raise JackError(f'timeout waiting for {prefixes}')
            if text.startswith('ERR'):
                raise JackError(text)
            if text.startswith(tuple(prefixes)):
                return text

    def _wait_ready(self):
        try:
            self._expect(['READY'], READY_TIMEOUT_S)
        except JackError:
            # No banner (board did not reset, or it was missed): ask directly.
            self.flush_input()
            self.ping()

    def direction(self, d):
        """Map a requested direction to the firmware side, honouring --invert."""
        d = {'UP': 'CW', 'DOWN': 'CCW', 'ON': 'CW', 'OFF': 'CCW'}.get(d.upper(), d.upper())
        if d not in ('CW', 'CCW'):
            raise JackError(f'direction must be cw or ccw, got {d}')
        if self.invert:
            d = 'CCW' if d == 'CW' else 'CW'
        return d

    @staticmethod
    def check(secs, duty):
        if not 0 <= secs <= MAX_SECS:
            raise JackError(f'secs must be 0..{MAX_SECS} (0 = until STOP)')
        if not 1 <= duty <= 100:
            raise JackError('duty must be 1..100')

    # -- commands ---------------------------------------------------------------
    def _ask(self, cmd, prefix):
        """Send cmd and wait for a reply line starting with prefix; retried STATUS_TRIES times."""
        last = None
        for _ in range(STATUS_TRIES):
            self.send(cmd)
            try:
                return self._expect([prefix], 1.0)
            except JackError as e:
                if str(e).startswith('ERR'):
                    raise
                last = e
        raise JackError(f'no {prefix} reply after {STATUS_TRIES} tries ({last})')

    def ping(self):
        return self._ask('PING', 'PONG')

    def status(self):
        return self._ask('STATUS', 'STATUS')

    def status_fields(self):
        """{'motion': IDLE|CW|CCW, 'duty': int, 'jack': RAISED|LOWERED|UNKNOWN, 'remaining_ms': int}"""
        words = self.status().split()
        out = {'motion': words[1] if len(words) > 1 else '?'}
        for w in words[2:]:
            if '=' in w:
                k, v = w.split('=', 1)
                out[k] = int(v) if v.isdigit() else v
        return out

    def stop(self):
        self.send('STOP')
        return self._expect(['DONE', 'OK'], 1.0)

    def _safe_stop(self):
        try:
            self.send('STOP')
        except Exception:                      # noqa: BLE001 - best effort
            pass

    def move(self, direction, secs=DEFAULT_SECS, duty=DEFAULT_DUTY):
        """Run the motor and block until it has really finished. secs=0: until STOP / 10 s cap.

        Never decides on ONE missing line: if 'OK' or 'DONE' does not arrive, the ESP32 is
        asked for STATUS and that decides (lost ack while running = keep waiting; lost DONE
        but the ESP32 says the timed move completed = done). Anything unresolved -> STOP
        and JackError. Returns 'DONE <dir>' only for a complete move."""
        side = self.direction(direction)
        self.check(secs, duty)
        ms = int(round(secs * 1000))
        finished_as = 'RAISED' if side == 'CW' else 'LOWERED'
        self.flush_input()
        before = self.status_fields()          # link check + baseline (raises if dead)
        if before.get('motion') != 'IDLE':
            raise JackError(f'ESP32 not idle before the move: {before}')
        self.send(f'{side} {ms} {int(duty)}')
        def completed(st):
            # ESP32 says: idle, and its own record changed to this move's end position
            return (ms > 0 and st.get('motion') == 'IDLE' and st.get('jack') == finished_as
                    and before.get('jack') != finished_as)

        try:
            try:
                first = self._expect([f'OK {side}', f'DONE {side}'], ACK_TIMEOUT_S)
                if first.startswith('DONE'):
                    return first               # OK was lost but the move already finished
            except JackError as e:
                if str(e).startswith('ERR'):
                    raise                      # refused by the ESP32: motor never started
                st = self.status_fields()
                if completed(st):
                    self._log(f'(lost OK and DONE - ESP32 reports the move completed: {st})')
                    return f'DONE {side}'
                if st.get('motion') != side:
                    raise JackError(f'command not confirmed and ESP32 is {st.get("motion")} '
                                    f'- motor did not start ({e})')
                self._log(f'(lost OK {side} - ESP32 confirms it is running)')
            deadline_s = (secs or MAX_SECS) + 2.0
            try:
                return self._expect(['DONE'], deadline_s)
            except JackError as e:
                if str(e).startswith('ERR'):
                    raise
                st = self.status_fields()
                if completed(st):
                    self._log(f'(lost DONE - ESP32 reports the timed move completed: {st})')
                    return f'DONE {side}'
                raise JackError(f'no DONE and ESP32 status {st} - move not confirmed ({e})')
        except BaseException:
            self._safe_stop()                  # lost link / Ctrl+C / anything: motor off
            raise

    def cw(self, secs=DEFAULT_SECS, duty=DEFAULT_DUTY):
        return self.move('CW', secs, duty)

    def ccw(self, secs=DEFAULT_SECS, duty=DEFAULT_DUTY):
        return self.move('CCW', secs, duty)

    up, down = cw, ccw            # screw jack: CW raises, CCW lowers (swap with invert=True)

    def close(self):
        if self.ser.is_open:
            try:
                self.send('STOP')            # never leave the port with the motor running
            except serial.SerialException:
                pass
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


INTERACTIVE_HELP = """commands:
  cw  <secs> [duty]   clockwise      (secs 0 = until stop, ESP32 caps at 10 s)
  ccw <secs> [duty]   anticlockwise
  up / down           same as cw / ccw
  speed <duty>        change PWM % now (also while running)
  stop                stop the motor immediately
  status | ping | help | q"""


def interactive(jack):
    """Port stays open; a reader thread prints everything the ESP32 says."""
    alive = True

    def reader():
        while alive and jack.ser.is_open:
            try:
                text = jack.readline()
            except serial.SerialException:
                print('!! serial link lost'); return
            if text:
                print(f'  esp32: {text}')

    t = threading.Thread(target=reader, daemon=True)
    t.start()
    print(f'connected to {jack.port}' + ('  (CW/CCW inverted)' if jack.invert else ''))
    print(INTERACTIVE_HELP)
    try:
        while True:
            try:
                words = input('jack> ').split()
            except EOFError:
                break
            if not words:
                continue
            cmd = words[0].lower()
            try:
                if cmd in ('q', 'quit', 'exit'):
                    break
                if cmd == 'help':
                    print(INTERACTIVE_HELP)
                elif cmd in ('cw', 'ccw', 'up', 'down'):
                    secs = float(words[1]) if len(words) > 1 else DEFAULT_SECS
                    duty = int(words[2]) if len(words) > 2 else DEFAULT_DUTY
                    jack.check(secs, duty)
                    jack.send(f'{jack.direction(cmd)} {int(round(secs * 1000))} {duty}')
                elif cmd == 'speed':
                    duty = int(words[1])
                    jack.check(0, duty)
                    jack.send(f'SPEED {duty}')
                elif cmd in ('stop', 'status', 'ping'):
                    jack.send(cmd.upper())
                else:
                    print('unknown command - type help')
            except (ValueError, IndexError):
                print('bad arguments - type help')
            except JackError as e:
                print(f'rejected: {e}')
    except KeyboardInterrupt:
        print()
    finally:
        alive = False
        print('stopping motor and closing port')


def mark_manual(jack, src):
    """Raw moves change the position by an unknown amount: UNKNOWN on the FIRST one."""
    send, flagged = jack.send, [False]

    def guarded(text):
        if not flagged[0] and text.split()[:1] and text.split()[0] in ('CW', 'CCW'):
            old = js.read_state()
            js.write_state(js.UNKNOWN)
            js.log('MANUAL move', state=f'{old}->{js.UNKNOWN}', src=src, cmd=text,
                   note='raw move - check the jack, then jack_ctl.py set-state 0|1')
            flagged[0] = True
        send(text)
    jack.send = guarded
    return flagged


def main():
    ap = argparse.ArgumentParser(description='limo2 screw-jack motor over ESP32 serial')
    ap.add_argument('cmd', choices=['on', 'off', 'up', 'down', 'cw', 'ccw', 'stop', 'status',
                                    'ping', 'ports', 'interactive'])
    ap.add_argument('--secs', type=float, default=DEFAULT_SECS,
                    help=f'raw cw/ccw run time in s, 0 = until Ctrl+C (default {DEFAULT_SECS}, max {MAX_SECS})')
    ap.add_argument('--duty', type=int, default=DEFAULT_DUTY, help='raw cw/ccw PWM duty %% 1..100 (default 80)')
    ap.add_argument('--invert', action='store_true', help='swap CW and CCW for raw moves')
    ap.add_argument('--force', action='store_true', help='on/off: ignore the saved state (DANGEROUS, logged)')
    ap.add_argument('--port', help='serial port (default: auto, never the lidar)')
    ap.add_argument('-v', '--verbose', action='store_true', help='print serial traffic')
    a = ap.parse_args()

    if a.cmd == 'ports':
        lid = lidar_device()
        found = candidate_ports()
        for dev, loc in found:
            tag = 'LIDAR' if loc == LIDAR_USB_LOCATION or os.path.realpath(dev) == lid else 'esp32?'
            print(f'{dev}  usb={loc}  {tag}')
        if not found:
            print('no CP2102 ports found')
        return 0

    src = f'jack_serial {a.cmd}'
    try:
        with js.JackLock(src):
            js.recover(src)
            if a.cmd in ('on', 'off', 'up', 'down'):
                action = 'UP' if a.cmd in ('on', 'up') else 'DOWN'
                reason = js.check_legal(action)
                if reason and not a.force:          # refuse BEFORE opening (= rebooting) the ESP32
                    js.log(f'{action} REFUSED', state=js.read_state(), src=src, reason=reason)
                    print(f'REFUSED: {reason}', file=sys.stderr)
                    return 2
            with Esp32Jack(a.port, verbose=a.verbose, invert=a.invert) as jack:
                if a.cmd in ('on', 'off', 'up', 'down'):
                    new = js.run_sequence(jack, action, src=src, force=a.force)
                    print(f'DONE {action} - jack state {new}')
                elif a.cmd in ('cw', 'ccw'):
                    mark_manual(jack, src)
                    print(jack.move(a.cmd, a.secs, a.duty) + f' - jack state {js.read_state()}')
                elif a.cmd == 'interactive':
                    mark_manual(jack, src)
                    interactive(jack)
                elif a.cmd == 'stop':
                    print(jack.stop())
                elif a.cmd == 'status':
                    print(f'{jack.status()}  | saved jack state: {js.read_state()}')
                else:
                    print(jack.ping())
    except KeyboardInterrupt:
        print('\ninterrupted - STOP sent')
        return 130
    except js.JackBusy as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    except RuntimeError as e:                     # refused / failed sequence (also JackError)
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    except serial.SerialException as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    if js.read_state() == js.UNKNOWN:
        print('NOTE: jack state is UNKNOWN - check the jack, then: jack_ctl.py set-state 0|1')
    return 0


if __name__ == '__main__':
    sys.exit(main())
