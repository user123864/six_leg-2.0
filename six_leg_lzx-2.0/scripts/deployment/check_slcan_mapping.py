#!/usr/bin/env python3
"""Resolve the two motor buses by USB serial. Reads procfs and sysfs only."""

import argparse
import json
import os
from pathlib import Path


def slcand_interfaces(proc_root):
    interfaces = {}
    for process in proc_root.glob("[0-9]*"):
        if not process.name.isdecimal():
            continue
        try:
            if (process / "comm").read_text().strip() != "slcand":
                continue
            args = [os.fsdecode(arg) for arg in (process / "cmdline").read_bytes().split(b"\0") if arg]
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue

        # slcand accepts an optional explicit interface name after the tty.
        if len(args) < 3 or not args[-2].startswith("/dev/") or "/" in args[-1]:
            continue
        tty, interface = args[-2:]
        if interface in interfaces:
            raise ValueError("Multiple slcand processes claim {}".format(interface))
        speed_selector = None
        for option, next_arg in zip(args[1:-2], args[2:-1]):
            if option.startswith("-s"):
                speed_selector = option[2:] or next_arg
        interfaces[interface] = (Path(tty).resolve(), speed_selector)
    return interfaces


def usb_serial(sys_root, tty):
    device = (sys_root / "class" / "tty" / tty.name / "device").resolve(strict=True)
    for parent in (device,) + tuple(device.parents):
        if parent == sys_root:
            break
        serial_file = parent / "serial"
        if serial_file.is_file():
            return serial_file.read_text().strip()
    return ""


def resolve_mapping(expected, proc_root=Path("/proc"), sys_root=Path("/sys")):
    if not all(expected.values()) or len(set(expected.values())) != len(expected):
        raise ValueError("The left and right adapter serials must be nonempty and distinct")

    devices = {}
    for interface, (tty, speed_selector) in slcand_interfaces(proc_root).items():
        network = sys_root / "class" / "net" / interface
        try:
            if (network / "type").read_text().strip() != "280":  # ARPHRD_CAN
                continue
            serial = usb_serial(sys_root, tty)
        except FileNotFoundError:
            continue
        if serial in expected.values():
            devices.setdefault(serial, []).append((interface, tty, network, speed_selector))

    mapping = {}
    for side, serial in expected.items():
        matches = devices.get(serial, [])
        if len(matches) != 1:
            raise ValueError("{} adapter {} matched {} CAN interfaces; expected one".format(
                side, serial, len(matches)))
        interface, tty, network, speed_selector = matches[0]
        flags = int((network / "flags").read_text().strip(), 0)
        mapping[side] = {
            "interface": interface,
            "tty": str(tty),
            "serial": serial,
            "mtu": int((network / "mtu").read_text().strip()),
            "speed_selector": speed_selector,
            "up": bool(flags & 1),  # IFF_UP
        }
    return mapping


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--left-serial", required=True, help="expected_adapter_serial for the left bus")
    parser.add_argument("--right-serial", required=True, help="expected_adapter_serial for the right bus")
    args = parser.parse_args()
    try:
        mapping = resolve_mapping({"left": args.left_serial, "right": args.right_serial})
    except (OSError, ValueError) as error:
        parser.exit(1, "SLCAN identity check failed: {}\n".format(error))
    print(json.dumps(mapping, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
