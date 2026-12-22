#!/usr/bin/env python3
"""Receive-only audit of motor status bytes; never transmits a CAN frame."""
import argparse
from collections import Counter
from contextlib import ExitStack
import copy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import select
import socket
import struct
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping

FRAME = struct.Struct('=IB3x8s')
FILTER = struct.Struct('=II')
TIMESPEC = struct.Struct('@ll')
PROTOCOL_SOURCE = {
    'title': 'DM-J4310-2EC V1.1 manual V1.3 (2026-09-14)',
    'url': 'https://raw.githubusercontent.com/dmBots/DM-J4310-2EC/master/manual/'
           'DM-J4310-2EC%20V1.1%20%E5%87%8F%E9%80%9F%E7%94%B5%E6%9C%BA'
           '%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6%20V1.3%202026-09-14.pdf',
    'git_blob_sha': 'a3dd3d5b130a763103d06aefc5e32c15f9f981bd',
    'feedback_table_page': 12,
    'id_recommendation_page': 26,
    'id_recommendation': 'CAN_ID < 16 to avoid conflicts with error types',
    'packing': 'D[0] = (CAN_ID & 0xFF) | (ERR << 4)',
    'documented_status_codes': [0, 1, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14],
}


def interpretations(command_id, raw):
    low = command_id & 15
    if raw & 15 != low:
        return {'auto': 'ambiguous', 'nibble_only': 'id_mismatch', 'full_id_or_state_candidates': []}
    # Official J4310 V1.1 manual V1.3 p12 includes faults 3/4/5 as
    # well as 8..E. Full-ID OR can hide those fault bits too.
    statuses = {0: 'disabled', 1: 'enabled',
                **{code: 'fault' for code in (3, 4, 5, 8, 9, 10, 11, 12, 13, 14)}}
    full_codes = [code for code in statuses if raw == ((command_id & 255) | (code << 4))]
    auto_codes = [code for code in statuses if raw in (low | (code << 4),
                                                       (command_id & 255) | (code << 4))]
    candidates = list(dict.fromkeys(statuses[code] for code in full_codes))
    auto_states = set(statuses[code] for code in auto_codes)
    auto = next(iter(auto_states)) if len(auto_states) == 1 else 'ambiguous'
    high = raw >> 4
    nibble = statuses.get(high, 'undefined')
    return {'auto': auto, 'nibble_only': nibble, 'full_id_or_state_candidates': candidates,
            'official_full_id_error_codes': full_codes}


def review_saved_report(report):
    """Reinterpret saved bytes, preserving acquisition data and prior conclusions."""
    reviewed = copy.deepcopy(report)
    for row in reviewed['motors']:
        for raw, value in row['raw_bytes'].items():
            previous = {key: copy.deepcopy(value[key]) for key in
                        ('auto', 'nibble_only', 'full_id_or_state_candidates',
                         'official_full_id_error_codes') if key in value}
            value['previous_interpretation'] = previous
            value.update(interpretations(row['command_id'], int(raw, 0)))
    reviewed['protocol_source'] = copy.deepcopy(PROTOCOL_SOURCE)
    reviewed['offline_review'] = {
        'reviewed_at_utc': datetime.now(timezone.utc).isoformat(),
        'new_can_frames_received': 0,
        'new_can_frames_transmitted': 0,
        'note': 'Samples, ages, runtime and freshness describe the original capture, not the current machine.',
    }
    reviewed['encoding_confirmed'] = False
    reviewed['note'] = ('All documented ERR codes, including 3/4/5, are considered. '
                        'Candidate faults are interpretations, not confirmed motor faults. '
                        'Passive bytes do not prove an enable/disable transition.')
    return reviewed


def collect(config, mapping, seconds):
    if len(config['motors']) != 18 or not 0.2 <= seconds <= 10:
        raise ValueError('Requires 18 motors and a 0.2..10 second capture')
    rows = {m['index']: {'joint': m['joint'], 'bus': m['bus'], 'command_id': m['command_id'],
                        'feedback_id': m['feedback_id'], 'histogram': Counter(),
                        'last_received_ns': None} for m in config['motors']}
    lookup = {(m['bus'], m['feedback_id']): m['index'] for m in config['motors']}
    if len(rows) != 18 or len(lookup) != 18:
        raise ValueError('Duplicate motor mapping')
    local_echoes = invalid = stale = missing_timestamp = 0
    timestamp_option = getattr(socket, 'SO_TIMESTAMPNS', 35)
    with ExitStack() as stack:
        buses = {}
        for side in ('left', 'right'):
            adapter = mapping[side]
            if not adapter['up'] or adapter['mtu'] != 16 or adapter['speed_selector'] != '8':
                raise ValueError('Adapter is not the verified DaMiao SLCAN configuration')
            bus = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
            ids = [m['feedback_id'] for m in config['motors'] if m['bus'] == side]
            # CAN_ERR_FLAG in this mask selects the kernel error receive list;
            # normal standard data frames use EFF | RTR | SFF_MASK only.
            bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                           b''.join(FILTER.pack(i, 0xC00007FF) for i in ids))
            bus.setsockopt(socket.SOL_SOCKET, timestamp_option, 1)
            bus.bind((adapter['interface'],))
            bus.setblocking(False)
            buses[bus] = side
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for bus in select.select(list(buses), [], [], 0.02)[0]:
                for _ in range(128):
                    try:
                        data, ancillary, flags, _address = bus.recvmsg(
                            FRAME.size, socket.CMSG_SPACE(TIMESPEC.size), socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    if flags & socket.MSG_DONTROUTE:
                        local_echoes += 1
                        continue
                    if len(data) != FRAME.size or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                        invalid += 1
                        continue
                    frame_id, size, payload = FRAME.unpack(data)
                    index = lookup.get((buses[bus], frame_id))
                    if frame_id & 0xE0000000 or not 6 <= size <= 8 or index is None:
                        invalid += 1
                        continue
                    received_ns = None
                    for level, kind, timestamp in ancillary:
                        if level == socket.SOL_SOCKET and kind == timestamp_option and len(timestamp) >= TIMESPEC.size:
                            sec, ns = TIMESPEC.unpack(timestamp[:TIMESPEC.size])
                            received_ns = sec * 1000000000 + ns
                    if received_ns is None:
                        missing_timestamp += 1
                        continue
                    age = int(time.time() * 1e9) - received_ns
                    if age < 0 or age > 100000000:
                        stale += 1
                        continue
                    rows[index]['histogram'][payload[0]] += 1
                    rows[index]['last_received_ns'] = received_ns
    now_ns = int(time.time() * 1e9)
    output = []
    for index in sorted(rows):
        row = rows[index]
        row['samples'] = sum(row['histogram'].values())
        row['raw_bytes'] = {hex(raw): {'samples': count, **interpretations(row['command_id'], raw)}
                            for raw, count in sorted(row.pop('histogram').items())}
        row['last_age_ms'] = None if row['last_received_ns'] is None else (now_ns - row['last_received_ns']) / 1e6
        output.append(row)
    return {'receive_only': True, 'can_frames_transmitted': 0, 'capture_seconds': seconds,
            'mapping': mapping, 'motors': output, 'ignored_local_echoes': local_echoes,
            'ignored_invalid_frames': invalid, 'ignored_old_frames': stale,
            'missing_receive_timestamps': missing_timestamp,
            'complete_fresh_feedback': all(r['samples'] and 0 <= r['last_age_ms'] <= 100 for r in output),
            'encoding_confirmed': False,
            'protocol_source': copy.deepcopy(PROTOCOL_SOURCE),
            'note': 'Decodings are protocol interpretations. Passive bytes do not prove an enable/disable transition.'}


def running_sources():
    def query(args):
        return subprocess.check_output(args, universal_newlines=True).strip()
    pid = query(['systemctl', 'show', 'hexapod.service', '-p', 'MainPID', '--value'])
    if not pid.isdecimal() or int(pid) <= 0:
        return {'pid': 0, 'args': [], 'disk_sources_for_running_entrypoint': [],
                'note': 'Legacy service has no running MainPID; passive CAN capture is independent of it.'}
    try:
        args = [a.decode() for a in (Path('/proc') / pid / 'cmdline').read_bytes().split(b'\0') if a]
    except FileNotFoundError:
        return {'pid': int(pid), 'args': [], 'disk_sources_for_running_entrypoint': [],
                'note': 'Process exited during inventory; preserve the passive CAN capture.'}
    entry = next((Path(a) for a in args if a.endswith('hexapod_controller.py')), None)
    sources = []
    paths = () if entry is None else (entry, entry.parent / 'jetson_joint.py', entry.parent / 'jetson_joint_lifecycle.py')
    for path in paths:
        if path.is_file():
            sources.append({'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    return {'pid': int(pid), 'args': args, 'disk_sources_for_running_entrypoint': sources,
            'note': 'Identifies the actual process entrypoint and its on-disk sibling modules; no live process injection.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--config', type=Path)
    mode.add_argument('--review-report', type=Path,
                      help='Reinterpret a saved report offline; no CAN or process inspection')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=2.0)
    args = parser.parse_args()
    try:
        if args.review_report:
            if args.review_report.resolve() == args.output.resolve():
                raise ValueError('Offline review must not overwrite the original capture')
            source_bytes = args.review_report.read_bytes()
            report = review_saved_report(json.loads(source_bytes))
            report['offline_review']['input_file'] = str(args.review_report)
            report['offline_review']['input_sha256'] = hashlib.sha256(source_bytes).hexdigest()
        else:
            config = yaml.safe_load(args.config.read_text())
            mapping = resolve_mapping({side: config['buses'][side]['expected_adapter_serial']
                                       for side in ('left', 'right')})
            report = collect(config, mapping, args.seconds)
            report['runtime'] = running_sources()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
    except (OSError, ValueError, KeyError, TypeError, StopIteration, subprocess.SubprocessError) as error:
        parser.exit(1, 'Receive-only audit failed: {}\n'.format(error))
    states = Counter(value['auto'] for row in report['motors'] for value in row['raw_bytes'].values())
    print(json.dumps({'complete_fresh_feedback': report['complete_fresh_feedback'],
                      'offline_review': bool(args.review_report),
                      'freshness_is_from_original_capture': bool(args.review_report),
                      'motor_count': len(report['motors']), 'observed_interpretations': states,
                      'encoding_confirmed': False, 'can_frames_transmitted': 0}))
    return 0 if report['complete_fresh_feedback'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
