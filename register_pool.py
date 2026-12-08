#!/usr/bin/env python3
"""Register disconnected hardware in an already configured running Pool.

Does not change serial ports, motor parameters or existing controllers/elements.
PoolPath/PythonPath and the pyserial dependency must be prepared first.
"""
import argparse
import json
from pathlib import Path

import tango


def rows(pool, attribute):
    return {row['name'].lower(): row for row in
            (json.loads(item) for item in pool.read_attribute(attribute).value)}


def register(manifest):
    pool = tango.DeviceProxy(manifest['pool'])
    pool.set_timeout_millis(15000)
    controllers = rows(pool, 'ControllerList')
    for config in manifest['controllers']:
        name = config['name'].lower()
        if name in controllers:
            if controllers[name]['klass'] != config['klass']:
                raise RuntimeError(f"Controller name conflict: {name}")
            print(f"kept controller {name}")
        else:
            # Sardana 3.7.1's single-JSON CreateController parser is broken;
            # use its supported flat argument form instead.
            arguments = [config[key] for key in ('type', 'library', 'klass', 'name')]
            for key, value in config.get('properties', {}).items():
                arguments.extend([key, str(value)])
            pool.CreateController(arguments)
            print(f"created controller {name}")

    elements = rows(pool, 'MotorList') | rows(pool, 'ExpChannelList')
    for config in manifest['elements']:
        name = config['name'].lower()
        if name in elements:
            existing = elements[name]
            expected = '/' + config['full_name'].lower()
            if not existing['full_name'].lower().endswith(expected) or existing['axis'] != config['axis']:
                raise RuntimeError(f"Element name conflict: {name}")
            if not existing['controller'].lower().endswith('/' + config['ctrl_name'].lower()):
                raise RuntimeError(f"Controller mismatch for {name}")
            print(f"kept element {name}")
        else:
            pool.CreateElement([str(config[key]) for key in
                                ('type', 'ctrl_name', 'axis', 'name', 'full_name')])
            print(f"created element {name}")

    group = manifest.get('measurement_group')
    if group and group['name'].lower() not in rows(pool, 'MeasurementGroupList'):
        pool.CreateMeasurementGroup([group['name'], *group['channels']])
        print(f"created measurement group {group['name']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path,
                        default=Path(__file__).parent / 'examples' / 'pool_devices.json')
    args = parser.parse_args()
    register(json.loads(args.manifest.read_text(encoding='utf-8')))


if __name__ == '__main__':
    main()
