#!/usr/bin/env python3
"""Validate only profiles selected by configured axes, without serial I/O."""
from pathlib import Path
import os
import sys

import tango

sys.path.insert(0, os.environ.get('TS_CONTROLLERS_PATH', str(Path.home() / 'sardana/controllers')))
from device_config import (
    MOTOR_DRIVERS, PARAMETER_FIELDS, profile_configuration_errors, read_tree,
    selected_profiles, sync_motor_bindings, sync_smcd_binding,
)


def check_controller(db, name):
    record = read_tree(db, name, True)
    driver = record.get('driver_class')
    if driver not in PARAMETER_FIELDS:
        return []
    if record.get('format_version') != 3:
        return ['требуется миграция к настройкам через профиль']
    if driver in MOTOR_DRIVERS:
        values = db.get_device_property(name, ['MotorCount'])['MotorCount']
        record = sync_motor_bindings(db, name, driver, values[0] if values else 0)
    elif driver == 'SMCDZ15Controller':
        record = sync_smcd_binding(db, name)
    return profile_configuration_errors(record, selected_profiles(db, record))


db = tango.Database()
errors = []
for name in db.get_device_name('*', 'Controller').value_string:
    try:
        errors.extend(name + ': ' + error for error in check_controller(db, name))
    except (ValueError, KeyError, tango.DevFailed) as exc:
        errors.append(name + ': ' + str(exc))
if errors:
    print('Настройки не применены. Проверьте выбранные профили в Jive.', file=sys.stderr)
    for error in errors:
        print('  ' + error, file=sys.stderr)
    raise SystemExit(1)
print('Выбранные профили проверены.')
