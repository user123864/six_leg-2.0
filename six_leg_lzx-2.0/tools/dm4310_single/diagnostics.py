"""Read-only transport timing: state requests only, no enable/configuration writes."""
from dataclasses import asdict
import math
import statistics

from control import SafetyError


def timing_summary(records):
    intervals = [b['received'] - a['received'] for a, b in zip(records, records[1:])]
    if any(dt < 0 for dt in intervals):
        raise ValueError('non-monotonic host receive timestamps')
    groups = []
    for record in records:
        if not groups or record['received'] - groups[-1][-1]['received'] >= 0.02:
            groups.append([])
        groups[-1].append(record)
    between = [b[0]['received'] - a[0]['received'] for a, b in zip(groups, groups[1:])]
    return {
        'received_frames': len(records),
        'median_interarrival_s': statistics.median(intervals) if intervals else None,
        'max_interarrival_s': max(intervals) if intervals else None,
        'groups_separated_by_20ms': len(groups),
        'median_group_size': statistics.median([len(g) for g in groups]) if groups else None,
        'median_group_start_interval_s': statistics.median(between) if between else None,
        'note': 'Host arrival grouping only; not measured one-way delay or request RTT. '
                '20 ms is an analysis boundary, not a protection threshold. '
                'Device timestamps are preserved raw; no unit/timebase is assumed.',
    }


def measure_timing(motor, seconds=3.0, request_hz=100.0):
    if (not all(math.isfinite(x) for x in (seconds, request_hz))
            or not 0.5 <= seconds <= 10 or not 20 <= request_hz <= 200):
        raise ValueError('timing requires seconds 0.5..10 and request-hz 20..200')
    initial = motor.snapshot()
    if initial.status != 0:
        raise SafetyError('timing requires a disabled motor; no control commands were sent')
    begin = motor.clock()
    end, next_request = begin + seconds, begin
    sent, records = 0, []
    # Briefly drain after the last request so the final SDK batch is captured.
    while motor.clock() < end + 0.2:
        now = motor.clock()
        if now < end and now >= next_request:
            motor.request_state()  # CAN 0x7FF, payload operation 0xCC only.
            sent += 1
            next_request = max(next_request + 1 / request_hz, now + 1 / request_hz)
        wait_until = min(next_request, end) if now < end else end + 0.2
        frame = motor._frame(min(0.01, max(0, wait_until - now)))
        if frame is None:
            continue
        state = motor._state(frame)
        if state is None:
            continue
        if state.status != 0:
            raise SafetyError('motor state changed during read-only timing; stopped querying')
        records.append({'received': frame.received, 'elapsed_s': frame.received - begin,
                        'device_timestamp_raw': frame.device_timestamp_raw,
                        'is_fd': frame.is_fd, 'brs': frame.brs,
                        'data_hex': frame.data.hex(), 'q': state.q, 'dq': state.dq,
                        'effort': state.effort, 'status': state.status})
        if len(records) > 10000:
            raise SafetyError('unexpected feedback volume during timing')
    if not records:
        raise SafetyError('no motor feedback during timing')
    return {'requested_seconds': seconds, 'requested_hz': request_hz, 'sent_state_requests': sent,
            'initial_state': asdict(initial), 'summary': timing_summary(records), 'records': records}
