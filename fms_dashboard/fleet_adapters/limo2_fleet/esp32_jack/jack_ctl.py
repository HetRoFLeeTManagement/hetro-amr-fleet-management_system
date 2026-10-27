#!/usr/bin/env python3
"""jack_ctl.py - read / correct the saved jack state and show its history (no motor access).

    ./jack_ctl.py status            # saved state: 0 = DOWN, 1 = UP, UNKNOWN, MOVING_*
    ./jack_ctl.py set-state 0       # after LOOKING at the jack: it is fully down
    ./jack_ctl.py set-state 1       # ... fully up
    ./jack_ctl.py history [N]       # last N history lines (default 20)

set-state is the only way out of UNKNOWN; it is logged with src=manual.
"""

import argparse
import os
import sys

import jack_state as js

NAMES = {js.DOWN: 'DOWN', js.UP: 'UP', js.UNKNOWN: 'UNKNOWN (moves blocked)',
         js.MOVING_UP: 'MOVING_UP (move in progress, or interrupted)',
         js.MOVING_DOWN: 'MOVING_DOWN (move in progress, or interrupted)'}


def main():
    ap = argparse.ArgumentParser(description='limo2 jack state tool')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('status')
    s = sub.add_parser('set-state')
    s.add_argument('value', choices=[js.DOWN, js.UP])
    s.add_argument('--note', default='', help='why (goes into the history)')
    h = sub.add_parser('history')
    h.add_argument('n', nargs='?', type=int, default=20)
    a = ap.parse_args()

    if a.cmd == 'status':
        st = js.read_state()
        print(f'jack state: {st}  ({NAMES.get(st, st)})')
        print(f'file: {js.STATE_FILE}')
        return 0

    if a.cmd == 'history':
        try:
            with open(js.HISTORY_FILE) as f:
                lines = f.readlines()
        except FileNotFoundError:
            print('no history yet')
            return 0
        sys.stdout.writelines(lines[-a.n:])
        return 0

    old = js.read_state()
    if old in (js.MOVING_UP, js.MOVING_DOWN):
        # Either a move is running right now (jack_server holds the lock) or it was
        # interrupted. Only allow the override when nobody owns the ESP32.
        try:
            with js.JackLock('jack_ctl set-state'):
                pass
        except js.JackBusy as e:
            print(f'refused: a move may be in progress ({e})', file=sys.stderr)
            return 1
    js.write_state(a.value)
    js.log('SET_STATE', state=f'{old}->{a.value}', src='manual',
           user=os.environ.get('USER', '?'), note=a.note)
    print(f'jack state: {old} -> {a.value} ({NAMES[a.value]})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
