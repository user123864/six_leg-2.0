"""Offline regression: swapped adapters, duplicate identities and invalid profiles."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from can_service import load_config, require_legacy_stopped, resolve_ttys
from check_slcan_mapping import resolve_mapping

ROOT = Path(__file__).resolve().parents[2]


class CanDeploymentTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.sys = self.root / 'sys'
        self.proc = self.root / 'proc'
        self.proc.mkdir()
        self.config = json.loads((ROOT / 'deploy/systemd/can.jetson.json').read_text())

    def adapter(self, number, side, interface, split_speed=False):
        tty = 'ttyACM' + str(number)
        device = self.sys / 'devices' / tty
        device.mkdir(parents=True)
        (device / 'serial').write_text(self.config['buses'][side]['serial'])
        terminal = self.sys / 'class/tty' / tty
        terminal.mkdir(parents=True)
        (terminal / 'device').symlink_to(device, target_is_directory=True)
        net = self.sys / 'class/net' / interface
        net.mkdir(parents=True)
        for name, value in [('type', '280'), ('mtu', '16'), ('flags', '0x1')]:
            (net / name).write_text(value)
        process = self.proc / str(100 + number)
        process.mkdir()
        (process / 'comm').write_text('slcand\n')
        args = ['slcand', '-F', '-o', '-c'] + (['-s', '8'] if split_speed else ['-s8'])
        (process / 'cmdline').write_bytes(('\0'.join(args + ['/dev/' + tty, interface]) + '\0').encode())

    def test_serials_survive_tty_and_interface_reordering(self):
        self.adapter(1, 'left', 'can1', split_speed=True)
        self.adapter(0, 'right', 'can0')
        expected = {side: bus['serial'] for side, bus in self.config['buses'].items()}
        mapping = resolve_mapping(expected, self.proc, self.sys)
        self.assertEqual(mapping['left']['interface'], 'can1')
        self.assertEqual(mapping['right']['interface'], 'can0')
        self.assertEqual(mapping['left']['speed_selector'], '8')
        self.assertTrue(mapping['left']['up'])
        self.assertEqual(resolve_ttys(self.config, self.sys),
                         {'left': '/dev/ttyACM1', 'right': '/dev/ttyACM0'})

    def test_missing_and_duplicate_identity_refuse_selection(self):
        self.adapter(0, 'left', 'can0')
        with self.assertRaises(ValueError):
            resolve_ttys(self.config, self.sys)
        self.adapter(1, 'right', 'can1')
        self.adapter(2, 'left', 'can2')
        with self.assertRaises(ValueError):
            resolve_ttys(self.config, self.sys)
        with self.assertRaises(ValueError):
            resolve_mapping({side: bus['serial'] for side, bus in self.config['buses'].items()},
                            self.proc, self.sys)

    def test_profile_rejects_wrong_firmware_speed_and_duplicate_bus(self):
        for field, value in [('firmware', 'lawicel'), ('speed_selector', '5')]:
            config = copy.deepcopy(self.config)
            config[field] = value
            path = self.root / 'invalid.json'
            path.write_text(json.dumps(config))
            with self.assertRaises(ValueError):
                load_config(path)
        self.config['buses']['right'] = self.config['buses']['left']
        path = self.root / 'duplicate.json'
        path.write_text(json.dumps(self.config))
        with self.assertRaises(ValueError):
            load_config(path)

    def test_active_or_transitioning_legacy_service_blocks_handover(self):
        for state in ('active', 'activating', 'deactivating', 'failed', ''):
            with mock.patch('can_service.subprocess.check_output', return_value=state):
                with self.assertRaises(ValueError):
                    require_legacy_stopped()
        with mock.patch('can_service.subprocess.check_output', return_value='inactive\n'):
            require_legacy_stopped()


if __name__ == '__main__':
    unittest.main()
