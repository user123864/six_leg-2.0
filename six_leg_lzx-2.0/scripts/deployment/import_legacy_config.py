#!/usr/bin/env python3
"""Migrate legacy XML/JSON on the target without running or importing its driver."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

LEGS = ('FL', 'ML', 'RL', 'FR', 'MR', 'RR')
PREFIXES = ('lf', 'lm', 'lr', 'rf', 'rm', 'rr')
JOINTS = ('coxa', 'femur', 'tibia')


def number(element, field):
    text = element.findtext(field)
    if text is None:
        raise ValueError('Missing legacy field: ' + field)
    value = float(text)
    if not math.isfinite(value):
        raise ValueError('Non-finite legacy field: ' + field)
    return value


def migrate(legacy_root, base_config, urdf_path):
    config = yaml.safe_load(base_config.read_text())
    directions_path = legacy_root / 'config/joint_direction_map.json'
    directions = json.loads(directions_path.read_text())
    if directions.get('confirmed') is not True or set(directions['legs']) != set(LEGS):
        raise ValueError('A complete confirmed legacy direction map is required')
    for leg in LEGS:
        values = directions['legs'][leg]
        if len(values) != 3 or any(type(v) is not int or v not in (-1, 1) for v in values):
            raise ValueError('Invalid legacy direction values for ' + leg)
    urdf = ET.fromstring(urdf_path.read_text())
    urdf_joints = {joint.attrib['name']: joint for joint in urdf.findall('joint')}
    names = [p + '_' + j + '_joint' for p in PREFIXES for j in JOINTS]
    if [m['joint'] for m in config['motors']] != names:
        raise ValueError('Base config must contain the canonical 18-joint order')
    if any(m['index'] != i or m['bus'] != ('left' if i < 9 else 'right')
           for i, m in enumerate(config['motors'])):
        raise ValueError('Invalid base motor index or bus')
    sources = [directions_path, base_config, urdf_path]
    requested = {'schema_version': 1, 'gains': {}}
    bounded = copy.deepcopy(requested)
    report = {'schema_version': 1, 'coordinate_alignment_confirmed': False,
              'automatic_motion_enabled': False, 'directions': directions,
              'joints': [], 'presets': {}, 'warnings': [],
              'gains_policy': 'bounded reproduces MITDriver.send_command clamping; requested preserves XML init values. Legacy smooth trajectory bypasses that Python clamp.',
              'remaining': ['URDF direction and motor-zero relationship',
                            'Physical velocity and effort operating limits',
                            'Firmware enable/disable status encoding']}
    for side_index, side in enumerate(('left', 'right')):
        path = legacy_root / ('config/' + side + '_side.xml')
        sources.append(path)
        root = ET.fromstring(path.read_text())
        serial = root.findtext('controller/serial_number')
        if serial != config['buses'][side]['expected_adapter_serial']:
            raise ValueError('USB serial does not match base config for ' + side)
        motors = root.findall('motor')
        by_id = {int(m.findtext('can_id'), 16): m for m in motors}
        expected = config['motors'][side_index * 9:(side_index + 1) * 9]
        if len(motors) != 9 or set(by_id) != {m['command_id'] for m in expected}:
            raise ValueError('Legacy CAN mapping must match exactly nine motors per side')
        presets = {}
        for preset in root.findall('presets/*'):
            values = [float(v) for v in preset.text.split(',')]
            if len(values) != 3 or not all(math.isfinite(v) for v in values):
                raise ValueError('Invalid legacy preset')
            presets[preset.tag] = {'degrees': values, 'radians': [math.radians(v) for v in values]}
        report['presets'][side] = presets
        for motor in expected:
            legacy = by_id[motor['command_id']]
            if int(legacy.findtext('mst_id'), 16) != motor['feedback_id'] or legacy.findtext('model') != motor['model']:
                raise ValueError('Feedback ID or model mismatch for ' + motor['joint'])
            values = {k: number(legacy, k) for k in ('joint_min', 'joint_max', 'init_kp', 'init_kd',
                                                     'kp_min', 'kp_max', 'kd_min', 'kd_max')}
            model = config['motor_models'][motor['model']]
            if not (-model['position_max_rad'] <= values['joint_min'] < values['joint_max'] <= model['position_max_rad']):
                raise ValueError('Invalid legacy motor position interval')
            if not (0 <= values['kp_min'] <= values['kp_max'] <= 500 and
                    0 <= values['kd_min'] <= values['kd_max'] <= 5):
                raise ValueError('Invalid legacy gain limits')
            index = motor['index']
            if motor.get('calibration'):
                raise ValueError('Refusing to replace an existing calibrated profile')
            motor['operating_limits'] = {
                'position_min_rad': values['joint_min'], 'position_max_rad': values['joint_max'],
                'kp_max': values['kp_max'], 'kd_max': values['kd_max']}
            motor['legacy_coordinates'] = {
                'direction': directions['legs'][LEGS[index // 3]][index % 3],
                'position_frame': 'motor_firmware', 'urdf_alignment_confirmed': False,
                'motor_zero_rad_for_urdf': None}
            motor['calibration'] = None
            raw = {'kp': values['init_kp'], 'kd': values['init_kd']}
            limited = {'kp': max(values['kp_min'], min(values['kp_max'], raw['kp'])),
                       'kd': max(values['kd_min'], min(values['kd_max'], raw['kd']))}
            requested['gains'][motor['joint']] = raw
            bounded['gains'][motor['joint']] = limited
            limit = urdf_joints[motor['joint']].find('limit')
            report['joints'].append({'joint': motor['joint'], 'index': index, 'bus': side,
                'command_id': motor['command_id'], 'feedback_id': motor['feedback_id'],
                'legacy': values, 'legacy_direction': motor['legacy_coordinates']['direction'],
                'urdf_position_limits_rad': [float(limit.attrib['lower']), float(limit.attrib['upper'])],
                'requested_gains': raw, 'bounded_gains': limited})
            if raw != limited:
                report['warnings'].append(motor['joint'] + ': XML init gains exceed the configured direct-command limits')
    config['profile'] = {'source': 'legacy_import', 'coordinate_alignment_confirmed': False,
                         'source_root': str(legacy_root), 'preferred_gains': 'gains.legacy-bounded.json'}
    report['sources'] = [{'path': str(p), 'sha256': hashlib.sha256(p.read_bytes()).hexdigest()} for p in sources]
    return config, requested, bounded, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--legacy-root', type=Path, required=True)
    parser.add_argument('--base-config', type=Path, required=True)
    parser.add_argument('--urdf', type=Path, required=True,
                        help='URDF or the repository xacro with literal joint definitions')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    try:
        config, requested, bounded, report = migrate(args.legacy_root, args.base_config, args.urdf)
        # Do not overwrite a previous import or active robot configuration.
        args.output_dir.mkdir(parents=True, exist_ok=False)
        (args.output_dir / 'motors.legacy.yaml').write_text(yaml.safe_dump(config))
        for name, value in [('gains.legacy-requested.json', requested),
                            ('gains.legacy-bounded.json', bounded), ('migration.json', report)]:
            (args.output_dir / name).write_text(json.dumps(value, indent=2, ensure_ascii=False) + '\n')
    except (OSError, ValueError, KeyError, ET.ParseError, yaml.YAMLError) as error:
        parser.exit(1, 'Legacy import failed: {}\n'.format(error))
    print(json.dumps({'output_dir': str(args.output_dir), 'motors': len(config['motors']),
                      'coordinate_alignment_confirmed': False,
                      'gain_conflicts_preserved': len(report['warnings'])}))


if __name__ == '__main__':
    main()
