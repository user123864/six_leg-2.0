#!/usr/bin/env python3
"""Own only the two configured slcand processes; never send motor commands."""
import argparse
import fcntl
import json
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from check_slcan_mapping import usb_serial


def load_config(path):
    with open(str(path)) as stream:
        config = json.load(stream)
    if config.get('firmware') != 'damiao_slcan' or config.get('speed_selector') != '8':
        raise ValueError('This deployment requires DaMiao SLCAN firmware and selector 8 (CAN FD 5 Mbps)')
    buses = config['buses']
    if set(buses) != {'left', 'right'}:
        raise ValueError('Exactly left and right buses are required')
    for bus in buses.values():
        if not re.fullmatch(r'can[0-9]+', bus['interface']):
            raise ValueError('Invalid CAN interface')
        if not re.fullmatch(r'[A-Za-z0-9]+', bus['serial']):
            raise ValueError('Invalid USB serial')
    if len({bus['interface'] for bus in buses.values()}) != 2 or len(
            {bus['serial'] for bus in buses.values()}) != 2:
        raise ValueError('Adapter serials and interfaces must be distinct')
    return config


def resolve_ttys(config, sys_root=Path('/sys')):
    found = {}
    for tty in (sys_root / 'class' / 'tty').glob('ttyACM*'):
        try:
            serial = usb_serial(sys_root, tty)
        except FileNotFoundError:
            continue
        found.setdefault(serial, []).append('/dev/' + tty.name)
    resolved = {}
    for side, bus in config['buses'].items():
        matches = found.get(bus['serial'], [])
        if len(matches) != 1:
            raise ValueError('{} adapter matched {} TTYs'.format(side, len(matches)))
        resolved[side] = matches[0]
    return resolved


def require_legacy_stopped():
    state = subprocess.check_output(
        ['systemctl', 'show', 'hexapod.service', '-p', 'ActiveState', '--value'],
        universal_newlines=True).strip()
    if state != 'inactive':
        raise ValueError('hexapod.service must be inactive; current state: ' + state)


def run(config):
    # One manager owns these processes, and an existing interface is never adopted.
    with open('/run/lock/hexapod-can.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        require_legacy_stopped()
        ttys = resolve_ttys(config)
        for bus in config['buses'].values():
            if (Path('/sys/class/net') / bus['interface']).exists():
                raise ValueError('Interface already exists: ' + bus['interface'])
        children = []
        try:
            for side in ('left', 'right'):
                interface = config['buses'][side]['interface']
                child = subprocess.Popen(
                    ['slcand', '-F', '-o', '-c', '-s8', ttys[side], interface])
                children.append((child, interface))
                deadline = time.monotonic() + 5.0
                network = Path('/sys/class/net') / interface
                while not network.exists():
                    if child.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError('slcand failed to create ' + interface)
                    time.sleep(0.05)
                if (network / 'type').read_text().strip() != '280' or (
                        network / 'mtu').read_text().strip() != '16':
                    raise RuntimeError('Unexpected SLCAN interface type or MTU')
                subprocess.check_call(['ip', 'link', 'set', interface, 'up'])
            print('HEXAPOD_CAN_READY ' + json.dumps(ttys), flush=True)
            while all(child.poll() is None for child, _ in children):
                time.sleep(0.2)
            raise RuntimeError('A managed slcand process exited')
        finally:
            # Terminate only children we created, including on partial startup.
            for child, _ in children:
                if child.poll() is None:
                    child.terminate()
            for child, _ in children:
                try:
                    child.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--check', action='store_true', help='Validate configuration and USB identities without mutation')
    args = parser.parse_args()
    def stop(_signum, _frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, stop)
    try:
        config = load_config(args.config)
        if args.check:
            print(json.dumps(resolve_ttys(config), sort_keys=True))
        else:
            run(config)
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print('CAN service failed: ' + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
