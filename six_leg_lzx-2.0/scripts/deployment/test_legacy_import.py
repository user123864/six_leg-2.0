"""Migration regressions use generated fixtures, never the target's private source."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

from import_legacy_config import migrate, LEGS

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'ros2_ws/src/hexapod_can/config/motors.yaml'
URDF = ROOT / 'ros2_ws/src/hexapod_description/urdf/hexapod.urdf.xacro'


class LegacyImportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.config = self.root / 'config'
        self.config.mkdir()
        self.directions = {'confirmed': True, 'source': 'fixture',
                           'legs': {leg: [1, -1, 1] for leg in LEGS}}
        (self.config / 'joint_direction_map.json').write_text(json.dumps(self.directions))
        base = yaml.safe_load(BASE.read_text())
        for side in ('left', 'right'):
            xml = ET.Element('motors')
            control = ET.SubElement(xml, 'controller')
            ET.SubElement(control, 'serial_number').text = base['buses'][side]['expected_adapter_serial']
            # Deliberately reverse XML order to require ID-based mapping.
            for motor in reversed([m for m in base['motors'] if m['bus'] == side]):
                element = ET.SubElement(xml, 'motor')
                values = {'can_id': hex(motor['command_id']), 'mst_id': hex(motor['feedback_id']),
                          'model': motor['model'], 'joint_min': '-1.2', 'joint_max': '1.1',
                          'init_kp': '25', 'init_kd': '0.8', 'kp_min': '1', 'kp_max': '20',
                          'kd_min': '0', 'kd_max': '2'}
                for name, value in values.items():
                    ET.SubElement(element, name).text = value
            presets = ET.SubElement(xml, 'presets')
            ET.SubElement(presets, 'neutral').text = '0,0,0'
            ET.ElementTree(xml).write(str(self.config / (side + '_side.xml')))

    def test_all_motors_mapped_and_both_gain_behaviors_preserved(self):
        profile, requested, bounded, report = migrate(self.root, BASE, URDF)
        self.assertEqual(len(profile['motors']), 18)
        self.assertEqual(len(requested['gains']), 18)
        self.assertEqual(len(report['sources']), 5)
        self.assertEqual(len(report['warnings']), 18)
        self.assertEqual(profile['motors'][10]['legacy_coordinates']['direction'], -1)
        self.assertTrue(all(g['kp'] == 25 for g in requested['gains'].values()))
        self.assertTrue(all(g['kp'] == 20 and g['kd'] == 0.8 for g in bounded['gains'].values()))
        self.assertTrue(all(m['operating_limits']['position_min_rad'] == -1.2 for m in profile['motors']))
        self.assertTrue(all(m['calibration'] is None for m in profile['motors']))
        self.assertFalse(profile['profile']['coordinate_alignment_confirmed'])

    def test_unconfirmed_or_invalid_direction_is_rejected(self):
        for changes in ({'confirmed': False}, {'legs': {leg: [1, 0, 1] for leg in LEGS}}):
            value = dict(self.directions)
            value.update(changes)
            (self.config / 'joint_direction_map.json').write_text(json.dumps(value))
            with self.assertRaises(ValueError):
                migrate(self.root, BASE, URDF)

    def test_serial_duplicate_id_and_bad_limits_are_rejected(self):
        path = self.config / 'left_side.xml'
        original = path.read_text()
        for field, value in [('controller/serial_number', 'wrong-adapter'),
                             ('motor/joint_min', '2'), ('motor/kp_max', '501')]:
            tree = ET.fromstring(original)
            tree.find(field).text = value
            ET.ElementTree(tree).write(str(path))
            with self.assertRaises(ValueError):
                migrate(self.root, BASE, URDF)
        tree = ET.fromstring(original)
        motors = tree.findall('motor')
        motors[0].find('can_id').text = motors[1].findtext('can_id')
        ET.ElementTree(tree).write(str(path))
        with self.assertRaises(ValueError):
            migrate(self.root, BASE, URDF)

    def test_cli_refuses_to_overwrite_existing_output(self):
        target = self.root / 'existing'
        target.mkdir()
        sentinel = target / 'motors.legacy.yaml'
        sentinel.write_text('keep existing profile')
        result = subprocess.run([sys.executable, str(ROOT / 'scripts/deployment/import_legacy_config.py'),
            '--legacy-root', str(self.root), '--base-config', str(BASE), '--urdf', str(URDF),
            '--output-dir', str(target)], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(sentinel.read_text(), 'keep existing profile')


if __name__ == '__main__':
    unittest.main()
