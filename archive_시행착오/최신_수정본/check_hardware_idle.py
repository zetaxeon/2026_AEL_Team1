#!/usr/bin/env python3
"""Refuse to open vehicle hardware that another session already owns."""
import os
from pathlib import Path
import sys


def main():
    device = Path('/dev/sensors/vesc').resolve()
    busy = []
    for proc in Path('/proc').glob('[0-9]*'):
        if int(proc.name) == os.getpid():
            continue
        try:
            args = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        owns_port = False
        try:
            for fd in (proc / 'fd').iterdir():
                try:
                    if fd.resolve() == device:
                        owns_port = True
                        break
                except OSError:
                    pass
        except OSError:
            pass
        if owns_port or any(x in args for x in ('/vesc_driver_node', '/ackermann_to_vesc_node', '/ackermann_mux')):
            busy.append((proc.name, args))
    if busy:
        print('Vehicle hardware is already in use; existing processes were left unchanged.', file=sys.stderr)
        for pid, args in busy:
            print(f'PID {pid}: {args}', file=sys.stderr)
        raise SystemExit(1)
    print('Vehicle hardware is idle')


if __name__ == '__main__':
    main()
