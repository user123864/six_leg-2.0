"""Test status ambiguity and prove the audit has no transmit operations."""
from pathlib import Path
import json
import sys
import tempfile
import unittest
from unittest import mock

import yaml
import audit_firmware_feedback as audit

ROOT = Path(__file__).resolve().parents[2]


class PassiveAuditTests(unittest.TestCase):
    def test_stopped_legacy_service_does_not_discard_passive_capture(self):
        with mock.patch.object(audit.subprocess, 'check_output', return_value='0\n'), \
                mock.patch.object(audit.Path, 'read_bytes') as read:
            self.assertEqual(audit.running_sources()['pid'], 0)
        read.assert_not_called()

    def test_full_id_overlap_and_nibble_interpretations_are_kept_separate(self):
        first = audit.interpretations(0x11, 0x11)
        self.assertEqual(first['auto'], 'ambiguous')
        self.assertEqual(first['full_id_or_state_candidates'], ['disabled', 'enabled'])
        self.assertEqual(first['nibble_only'], 'enabled')
        middle = audit.interpretations(0x21, 0x31)
        self.assertEqual(middle['auto'], 'ambiguous')
        self.assertEqual(middle['nibble_only'], 'fault')
        self.assertEqual(middle['official_full_id_error_codes'], [1, 3])
        self.assertEqual(middle['full_id_or_state_candidates'], ['enabled', 'fault'])
        self.assertEqual(audit.interpretations(0x31, 0x31)['auto'], 'ambiguous')
        self.assertEqual(audit.interpretations(0x21, 0xB1)['auto'], 'fault')
        self.assertEqual(audit.interpretations(0x21, 0x32)['auto'], 'ambiguous')

    def test_collector_receives_18_motors_and_ignores_echo_stale_and_bad_frames(self):
        config = yaml.safe_load((ROOT / 'ros2_ws/src/hexapod_can/config/motors.yaml').read_text())
        mapping = {side: {'up': True, 'mtu': 16, 'speed_selector': '8',
                          'interface': 'can' + str(index)}
                   for index, side in enumerate(('left', 'right'))}
        kind = getattr(audit.socket, 'SO_TIMESTAMPNS', 35)
        stamp = (audit.socket.SOL_SOCKET, kind, audit.TIMESPEC.pack(1000, 0))
        old_stamp = (audit.socket.SOL_SOCKET, kind, audit.TIMESPEC.pack(999, 0))
        buses = []
        class FakeBus:
            def __init__(self, side):
                self.frames = []
                self.closed = False
                for motor in config['motors']:
                    if motor['bus'] == side:
                        payload = bytes([motor['command_id'] | 16]) + bytes(7)
                        frame = audit.FRAME.pack(motor['feedback_id'], 8, payload)
                        self.frames.append((frame, [stamp], 0, None))
                frame = self.frames[0][0]
                self.frames += [(frame, [stamp], audit.socket.MSG_DONTROUTE, None),
                                (frame, [old_stamp], 0, None), (frame, [], 0, None),
                                (frame[:4], [stamp], 0, None)]
            def __enter__(self): return self
            def __exit__(self, *_args): self.closed = True
            def setsockopt(self, level, kind, value):
                if level == audit.socket.SOL_CAN_RAW and kind == audit.socket.CAN_RAW_FILTER:
                    for i in range(0, len(value), audit.FILTER.size):
                        _identifier, mask = audit.FILTER.unpack(value[i:i + audit.FILTER.size])
                        assert mask == 0xC00007FF, 'Normal filters must not select the CAN error receive list'
            def bind(self, _interface): pass
            def setblocking(self, _value): pass
            def recvmsg(self, *_args):
                if not self.frames: raise BlockingIOError()
                return self.frames.pop(0)
            def send(self, *_args): raise AssertionError('CAN transmission is prohibited')
            sendall = sendto = sendmsg = send
        def factory(*_args):
            bus = FakeBus('left' if not buses else 'right')
            buses.append(bus)
            return bus
        ticks = iter([0, 0.05, 0.1, 0.15, 0.2])
        with mock.patch.object(audit.socket, 'socket', side_effect=factory), \
             mock.patch.object(audit.select, 'select', side_effect=lambda *_a: (buses[:], [], [])), \
             mock.patch.object(audit.time, 'monotonic', side_effect=lambda: next(ticks)), \
             mock.patch.object(audit.time, 'time', return_value=1000.0):
            report = audit.collect(config, mapping, 0.2)
        self.assertTrue(report['complete_fresh_feedback'])
        self.assertFalse(report['encoding_confirmed'])
        self.assertEqual(report['can_frames_transmitted'], 0)
        self.assertEqual(len(report['motors']), 18)
        self.assertEqual(report['ignored_local_echoes'], 2)
        self.assertEqual(report['ignored_old_frames'], 2)
        self.assertEqual(report['missing_receive_timestamps'], 2)
        self.assertEqual(report['ignored_invalid_frames'], 2)
        self.assertTrue(all(bus.closed for bus in buses))

    def test_invalid_adapter_cannot_be_bound(self):
        config = yaml.safe_load((ROOT / 'ros2_ws/src/hexapod_can/config/motors.yaml').read_text())
        mapping = {'left': {'up': True, 'mtu': 72, 'speed_selector': '8'}}
        with mock.patch.object(audit.socket, 'socket') as factory:
            with self.assertRaises(ValueError): audit.collect(config, mapping, 0.2)
        factory.assert_not_called()

    def test_offline_review_preserves_capture_without_accessing_robot(self):
        capture = {'motors': [{'command_id': 0x21, 'samples': 1000,
                              'last_age_ms': 1.2, 'raw_bytes': {'0x31': {
                                  'samples': 1000, 'auto': 'enabled',
                                  'nibble_only': 'undefined',
                                  'full_id_or_state_candidates': ['enabled']}}}],
                   'runtime': {'pid': 5716}, 'capture_seconds': 2.0,
                   'complete_fresh_feedback': True, 'can_frames_transmitted': 0}
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'capture.json'
            output = Path(directory) / 'review.json'
            source.write_text(json.dumps(capture))
            original_bytes = source.read_bytes()
            args = ['audit', '--review-report', str(source), '--output', str(output)]
            with mock.patch.object(sys, 'argv', args), \
                 mock.patch.object(audit.socket, 'socket') as socket_factory, \
                 mock.patch.object(audit, 'running_sources') as runtime, \
                 mock.patch.object(audit, 'resolve_mapping') as mapping:
                self.assertEqual(audit.main(), 0)
            socket_factory.assert_not_called()
            runtime.assert_not_called()
            mapping.assert_not_called()
            self.assertEqual(source.read_bytes(), original_bytes)
            reviewed = json.loads(output.read_text())
            row = reviewed['motors'][0]
            self.assertEqual((row['samples'], row['last_age_ms']), (1000, 1.2))
            self.assertEqual(row['raw_bytes']['0x31']['samples'], 1000)
            self.assertEqual(row['raw_bytes']['0x31']['auto'], 'ambiguous')
            self.assertEqual(row['raw_bytes']['0x31']['previous_interpretation']['auto'], 'enabled')
            self.assertEqual(reviewed['runtime'], capture['runtime'])
            self.assertEqual(reviewed['offline_review']['new_can_frames_received'], 0)
            self.assertFalse(reviewed['encoding_confirmed'])
            with mock.patch.object(sys, 'argv', args[:-1] + [str(source)]):
                with self.assertRaises(SystemExit): audit.main()
            self.assertEqual(source.read_bytes(), original_bytes)


if __name__ == '__main__':
    unittest.main()
