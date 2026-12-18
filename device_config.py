"""Tango database configuration and motor coordinate conversion.

Controller properties are native Tango properties. Per-axis settings and model
profiles use individually editable Tango properties, never a JSON blob/file.
Only the one-time migration command reads a legacy JSON file.
"""
import math
from urllib.parse import quote, unquote

CONFIG_PREFIX = 'Config/'
MODEL_PREFIX = 'Sardana/Models'
LEGACY_CATALOG_OBJECT = 'Sardana/Configuration'

PI_COMMANDS = ('DP', 'DI', 'DD', 'DL', 'SV', 'SA', 'SM')
PI_FIELDS = {
    'parameters': {
        'address': 'int', **dict.fromkeys(PI_COMMANDS, 'int'),
        'enable_limits': 'bool', 'limit_active_high': 'bool', 'steps_per_unit': 'float',
    },
    'conversion': {
        'kind': 'str', 'unit': 'str', 'counts_per_unit': 'float',
        'arm_length_mm': 'float', 'counts_per_mm': 'float',
        'zero_count': 'float', 'max_angle_deg': 'float',
    },
}
PI_TYPES = {f'/{section}/{key}': tag for section, fields in PI_FIELDS.items()
            for key, tag in fields.items()}


def _encode_tree(value, prefix=CONFIG_PREFIX):
    """Encode a typed tree as scalar Tango properties plus a type index.

    Tango stores strings. The index keeps booleans, absent calibration values,
    numbers, lists and empty dictionaries distinct when reading runtime settings.
    Actual values remain separate properties editable in Jive.
    """
    result, types = {}, []
    pi_profile = (isinstance(value, dict) and value.get('driver_class') == 'MercuryC862Controller'
                  and 'axes' not in value)
    def visit(item, path):
        kind = type(item)
        labels = {dict: 'dict', list: 'list', str: 'str', bool: 'bool',
                  int: 'int', float: 'float', type(None): 'none'}
        if kind not in labels:
            raise ValueError(f'Unsupported configuration value at {path}')
        tag = PI_TYPES.get(path, labels[kind]) if pi_profile else labels[kind]
        types.append(path + '=' + tag)
        if kind is dict:
            for key, child in item.items():
                if not isinstance(key, str):
                    raise ValueError('Configuration keys must be strings')
                visit(child, path + '/' + quote(key, safe=''))
        elif kind is list:
            for index, child in enumerate(item):
                visit(child, path + '/' + str(index))
        else:
            if kind is float and not math.isfinite(item):
                raise ValueError(f'Nonfinite configuration value at {path}')
            text = '' if item is None else ('true' if item else 'false') if kind is bool else str(item)
            result[prefix + path.lstrip('/')] = [text]
    visit(value, '')
    result[prefix + '__types__'] = types
    return result


def _decode_tree(properties, prefix=CONFIG_PREFIX):
    props = {k.lower(): list(v) for k, v in properties.items()}
    index = props.get((prefix + '__types__').lower(), [])
    if not index:
        if props: raise ValueError('Missing Config/__types__; refusing to ignore stored axis settings')
        return {}
    nodes = {}
    pi = props.get((prefix + 'driver_class').lower()) == ['MercuryC862Controller']
    def scalar(path, kind):
        key = (prefix + path.lstrip('/')).lower()
        values = props.get(key, [])
        if len(values) != 1:
            raise ValueError(f'Missing or nonscalar Tango property: {prefix}{path.lstrip("/")}')
        value = values[0]
        if pi and path in PI_TYPES:
            value = value.strip()
            if not value:
                return None
            kind = PI_TYPES[path]
        if kind == 'str': return value
        if kind == 'none':
            if not value: return None
            if value.lower() in ('true', 'false'): return value.lower() == 'true'
            try: return int(value)
            except ValueError: pass
            try:
                number = float(value)
                if not math.isfinite(number): raise ValueError(f'{key}: expected a finite number')
                return number
            except ValueError:
                return value
        if kind == 'bool':
            if value.lower() not in ('true', 'false'): raise ValueError(f'{key}: expected true or false')
            return value.lower() == 'true'
        if kind == 'int':
            try: return int(value)
            except ValueError as exc: raise ValueError(f'{key}: expected an integer') from exc
        if kind == 'float':
            try: number = float(value)
            except ValueError as exc: raise ValueError(f'{key}: expected a finite number') from exc
            if not math.isfinite(number): raise ValueError(f'{key}: expected a finite number')
            return number
        raise ValueError(f'Unknown configuration type: {kind}')
    for entry in sorted(index, key=lambda s: s.rsplit('=', 1)[0].count('/')):
        path, kind = entry.rsplit('=', 1)
        if path in nodes: raise ValueError(f'Duplicate configuration path: {path}')
        item = {} if kind == 'dict' else [] if kind == 'list' else scalar(path, kind)
        nodes[path] = item
        if path:
            parent, key = path.rsplit('/', 1)
            container = nodes[parent]
            if isinstance(container, list):
                if int(key) != len(container): raise ValueError(f'Invalid list index: {path}')
                container.append(item)
            else:
                container[unquote(key)] = item
    return nodes['']


def read_tree(database, target, device=False):
    names = (database.get_device_property_list(target, CONFIG_PREFIX + '*') if device
             else database.get_object_property_list(target, CONFIG_PREFIX + '*'))
    names = list(names.value_string) if hasattr(names, 'value_string') else list(names)
    if not names:
        return {}
    props = database.get_device_property(target, names) if device else database.get_property(target, names)
    return _decode_tree(props)


def _device_name(instance, kwargs):
    pool_ref = kwargs.get('pool_controller')
    if pool_ref is not None:
        # Pool supplies the reference before constructing the plugin, including
        # while an alias has not yet been registered for a brand-new controller.
        return '/'.join(pool_ref().full_name.split('/')[-3:])
    return None


RETIRED_PI_PROPERTIES = ('AddressOffset', 'MaxFollowingError', 'EnableLimits',
                         'LimitActiveHigh', 'InitializeOnAdd', 'ResetOnInit', 'DefineHomeOnInit')

PARAMETER_FIELDS = {
    'MercuryC862Controller': set(PI_FIELDS['parameters']),
    'SMCDZ15Controller': {'SpeedCode', 'StartSpeedCode', 'AccelerationCode', 'steps_per_unit'},
    'DCS210Controller': {'Offset'},
}


def runtime_parameters(parameters, driver):
    result = {k: v for k, v in parameters.items() if k in PARAMETER_FIELDS[driver]}
    return result


def runtime_conversion(conversion):
    fields = {'kind', 'unit', 'counts_per_unit'}
    if conversion.get('kind') is None:
        fields |= {'arm_length_mm', 'counts_per_mm', 'zero_count', 'max_angle_deg'}
    if conversion.get('kind') == 'tangent_arm':
        fields = {'kind', 'unit', 'arm_length_mm', 'counts_per_mm', 'zero_count', 'max_angle_deg'}
    return {k: v for k, v in conversion.items() if k in fields}


def runtime_profile(profile):
    driver = profile['driver_class']
    result = {'driver_class': driver}
    if driver == 'MercuryC862Controller':
        result['input_units'] = profile.get('input_units', 'steps')
        for section, fields in PI_FIELDS.items():
            source = profile.get(section, {})
            result[section] = {key: source.get(key) for key in fields}
        return result
    parameters = runtime_parameters(profile.get('parameters', {}), driver)
    if parameters: result['parameters'] = parameters
    if driver != 'DCS210Controller':
        result['input_units'] = profile.get('input_units', 'steps')
    if driver != 'DCS210Controller' and profile.get('conversion'):
        result['conversion'] = runtime_conversion(profile['conversion'])
    return result


def runtime_record(record, models=None):
    """Axis bindings contain identity and profile selection, never overrides."""
    return {
        'driver_class': record['driver_class'],
        'format_version': 3,
        'axes': {axis: {key: binding[key] for key in ('name', 'model') if key in binding}
                 for axis, binding in record.get('axes', {}).items()},
    }


REQUIRED_PROFILE_PARAMETERS = {
    'MercuryC862Controller': ('address',),
    'SMCDZ15Controller': ('SpeedCode', 'StartSpeedCode', 'AccelerationCode'),
    'DCS210Controller': ('Offset',),
}


def profile_configuration_errors(record, models):
    errors = []
    driver = record['driver_class']
    for axis, binding in record.get('axes', {}).items():
        model = binding.get('model')
        if not model:
            errors.append(f'axis {axis}: select Config/axes/{axis}/model')
            continue
        if model not in models:
            errors.append(f'axis {axis}: profile not found: {model}')
            continue
        profile = models[model]
        if profile.get('driver_class') != driver:
            errors.append(f'axis {axis}: incompatible profile: {model}')
            continue
        parameters = profile.get('parameters', {})
        missing = ['Config/parameters/' + key for key in REQUIRED_PROFILE_PARAMETERS[driver]
                   if parameters.get(key) is None]
        if driver != 'DCS210Controller' and not profile.get('input_units'):
            missing.append('Config/input_units')
        if missing:
            errors.append(f'axis {axis}: fill profile {model}: ' + ', '.join(missing))
    if not errors:
        try:
            resolved = resolve_axes(record, models, driver)
            if driver in ('MercuryC862Controller', 'SMCDZ15Controller'):
                for values in resolved.values(): MotorUnits(values)
            if driver == 'MercuryC862Controller':
                addresses = []
                for values in resolved.values():
                    address = values['address']
                    if type(address) is not int or not 0 <= address <= 15:
                        raise ValueError('PI address must be an integer in 0..15')
                    addresses.append(address)
                    for key in PI_COMMANDS:
                        if key not in values: continue
                        number = finite(values[key], key)
                        if not number.is_integer(): raise ValueError(key + ' must be an integer')
                    for key in ('enable_limits', 'limit_active_high'):
                        if key in values and type(values[key]) is not bool: raise ValueError(key + ' must be true or false')
                if len(addresses) != len(set(addresses)):
                    errors.append('PI profiles must specify distinct addresses for axes on the same port')
        except (ValueError, KeyError) as exc:
            errors.append(str(exc))
    return errors


def prune_database(database, apply=False):
    """Remove only non-runtime properties owned by these controller plugins."""
    if hasattr(database, 'set_timeout_millis'): database.set_timeout_millis(60000)
    plans, models = [], {}
    objects = database.get_object_list(MODEL_PREFIX + '/*').value_string
    for target in objects:
        original = read_tree(database, target)
        if original.get('driver_class') not in PARAMETER_FIELDS: continue
        models[target.rsplit('/', 1)[1]] = original
        plans.append((False, target, original, runtime_profile(original)))
    devices = database.get_device_name('*', 'Controller').value_string
    for target in devices:
        original = read_tree(database, target, True)
        if original.get('driver_class') not in PARAMETER_FIELDS: continue
        cleaned = runtime_record(original, models)
        driver = original['driver_class']
        cleaned_models = {k: runtime_profile(v) for k, v in models.items()}
        errors = profile_configuration_errors(cleaned, cleaned_models)
        for error in errors:
            print('CONFIGURATION REQUIRED: ' + target + ': ' + error)
        if not errors:
            resolve_axes(cleaned, cleaned_models, driver)
        plans.append((True, target, original, cleaned))
    names = list(database.get_object_property_list(LEGACY_CATALOG_OBJECT, '*').value_string)
    removed = sum(len(set(_encode_tree(before)) - set(_encode_tree(after))) for _, _, before, after in plans) + len(names)
    print(f'Cleanup: {removed} unused properties; {len(plans)} runtime records retained.')
    if not apply: return plans
    undo = []
    try:
        for device, target, before, after in plans:
            old, new = _encode_tree(before), _encode_tree(after)
            put = database.put_device_property if device else database.put_property
            delete = database.delete_device_property if device else database.delete_property
            undo.append((device, target, old, list(set(new) - set(old))))
            changed = {k: v for k, v in new.items() if old.get(k) != v}
            if changed: put(target, changed)
            deleted = list(set(old) - set(new))
            if deleted: delete(target, deleted)
            if read_tree(database, target, device) != after:
                raise RuntimeError('Cleanup readback failed: ' + target)
            if device and after.get('driver_class') in MOTOR_DRIVERS:
                current = database.get_device_property(target, ['MotorCount'])['MotorCount']
                if not current:
                    count = max((int(k) for k in after.get('axes', {})), default=0)
                    undo.append((True, target, {}, ['MotorCount']))
                    database.put_device_property(target, {'MotorCount': [str(count)]})
            if device and after.get('driver_class') == 'MercuryC862Controller':
                retired = {k: v for k, v in database.get_device_property(target, list(RETIRED_PI_PROPERTIES)).items() if v}
                if retired:
                    undo.append((True, target, retired, []))
                    database.delete_device_property(target, list(retired))
        if names:
            original = database.get_property(LEGACY_CATALOG_OBJECT, names)
            undo.append((False, LEGACY_CATALOG_OBJECT, original, []))
            database.delete_property(LEGACY_CATALOG_OBJECT, names)
            if database.get_object_property_list(LEGACY_CATALOG_OBJECT, '*').value_string:
                raise RuntimeError('Unused catalog cleanup failed')
    except Exception:
        for device, target, original, added in reversed(undo):
            put = database.put_device_property if device else database.put_property
            delete = database.delete_device_property if device else database.delete_property
            if original: put(target, original)
            if added: delete(target, added)
        raise
    print('Profile-only configuration verified. Incomplete profile selections must be configured before starting Pool.')
    return plans


def resolve_axes(record, models, driver_name):
    if record and record.get('driver_class') != driver_name:
        raise ValueError('Database configuration: driver_class mismatch')
    axes = {}
    for axis_key, binding in record.get('axes', {}).items():
        axis = int(axis_key)
        if str(axis) != axis_key or axis < 1:
            raise ValueError('Database axis keys must be positive integer strings')
        allowed = {'name', 'model'}
        if set(binding) - allowed:
            raise ValueError(f'Unknown axis fields: {set(binding) - allowed}')
        name = binding['name']
        if not isinstance(name, str) or not name.strip():
            raise ValueError('Every axis needs a nonempty name')
        model = binding.get('model')
        if not model:
            raise ValueError(f'Select a profile in Config/axes/{axis}/model')
        profile = models[model]
        if profile and profile['driver_class'] != driver_name:
            raise ValueError(f'Model {model} belongs to another driver')
        parameters = dict(profile.get('parameters', {}))
        if driver_name == 'MercuryC862Controller':
            parameters = {k: v for k, v in parameters.items() if v is not None}
        if any(isinstance(v, bool) for k, v in parameters.items()
               if k not in ('enable_limits', 'limit_active_high')):
            raise ValueError('Numeric axis parameters cannot be booleans')
        conversion = dict(profile.get('conversion', {}))
        if driver_name != 'DCS210Controller' and 'input_units' not in profile:
            raise ValueError(f'Set Config/input_units in profile {model}')
        unit = profile.get('input_units', 'steps')
        if unit not in ('steps', 'mm', 'deg', 'custom'):
            raise ValueError('input_units must be steps, mm or deg')
        parameters.update(name=name, model=model or '', input_units=unit, conversion=conversion)
        axes[axis] = parameters
    return axes


MOTOR_DRIVERS = {'MercuryC862Controller': 16}


def sync_motor_bindings(database, device, driver, count):
    """Prepare only axis bindings; profiles are explicitly selected in Jive.

    Save unassigned bindings before validation. Never create, modify or delete
    profile objects when synchronizing MotorCount.
    """
    maximum = MOTOR_DRIVERS[driver]
    if isinstance(count, bool): raise ValueError('MotorCount must be an integer')
    try: number = int(count)
    except (TypeError, ValueError): raise ValueError('MotorCount must be an integer')
    if str(number) != str(count) or not 0 <= number <= maximum:
        raise ValueError(f'MotorCount must be an integer in 0..{maximum}')
    return _sync_axis_bindings(database, device, driver, number)


def sync_smcd_binding(database, device):
    """SMCD always has one axis and no configurable motor count."""
    return _sync_axis_bindings(database, device, 'SMCDZ15Controller', 1)


def _sync_axis_bindings(database, device, driver, count):
    original = read_tree(database, device, True)
    if original and original.get('format_version') != 3:
        raise ValueError('Migrate controller configuration before setting MotorCount')
    if original and original.get('driver_class') != driver:
        raise ValueError('Controller driver does not match the configuration')
    instance = device.rsplit('/', 1)[1]
    if hasattr(database, 'get_device_name'):
        names = database.get_device_name('*', 'Motor')
        names = list(names.value_string) if hasattr(names, 'value_string') else list(names)
        for name in names:
            values = database.get_device_property(name, ['ctrl_id', 'axis'])
            controller, axis = values.get('ctrl_id', []), values.get('axis', [])
            if controller and axis and controller[0].lower() == instance.lower():
                if not 1 <= int(axis[0]) <= count:
                    raise ValueError(f'{name} is registered on axis {axis[0]}; remove it with udefelem before reducing MotorCount')
    axes = {}
    for axis in range(1, count + 1):
        key = str(axis)
        previous = original.get('axes', {}).get(key, {})
        axes[key] = {'name': previous.get('name') or f'{instance}: ось {axis}',
                     'model': previous.get('model') or ''}
    record = {'driver_class': driver, 'format_version': 3, 'axes': axes}
    old, new = (_encode_tree(original) if original else {}), _encode_tree(record)
    changed = {k: v for k, v in new.items() if old.get(k) != v}
    removed = list(set(old) - set(new))
    try:
        if changed: database.put_device_property(device, changed)
        if removed: database.delete_device_property(device, removed)
        if read_tree(database, device, True) != record: raise RuntimeError('Automatic binding readback failed')
    except Exception:
        if original: database.put_device_property(device, old)
        added = list(set(new) - set(old))
        if added: database.delete_device_property(device, added)
        raise
    return record


def selected_profiles(database, record):
    """Read only the profiles referenced by this controller."""
    models = {}
    for binding in record.get('axes', {}).values():
        model = binding.get('model')
        if model and model not in models:
            try:
                profile = read_tree(database, MODEL_PREFIX + '/' + model)
            except (ValueError, KeyError) as exc:
                raise ValueError(f'{model}: {exc}') from exc
            if profile:
                models[model] = profile
    return models


def controller_config(instance, properties, controller_class, **kwargs):
    """Load axis bindings from the same Tango device as controller properties."""
    props = dict(properties)
    for key in ('ConfigFile', 'AxisConfigFile'):
        if any(k.lower() == key.lower() and v for k, v in props.items()):
            raise ValueError('Legacy file configuration detected; migrate to Tango before starting this controller')
        props = {k: v for k, v in props.items() if k.lower() != key.lower()}
    import tango
    database = kwargs.get('configuration_database') or tango.Database()
    device = _device_name(instance, kwargs) or database.get_device_alias(instance)
    legacy = database.get_device_property(device, ['ConfigFile', 'AxisConfigFile'])
    if any(value for values in legacy.values() for value in values):
        raise ValueError('Legacy file properties are still present; finish migration before starting this controller')
    driver = controller_class.__name__
    if driver in MOTOR_DRIVERS:
        count = next((v for k, v in props.items() if k.lower() == 'motorcount'), 0)
        record = sync_motor_bindings(database, device, driver, count)
    elif driver == 'SMCDZ15Controller':
        props = {k: v for k, v in props.items() if k.lower() != 'motorcount'}
        record = sync_smcd_binding(database, device)
    else:
        record = read_tree(database, device, device=True)
    if record and record.get('format_version') != 3:
        raise ValueError('Unsupported Tango configuration version')
    models = selected_profiles(database, record)
    errors = profile_configuration_errors(record, models)
    if errors: raise ValueError('; '.join(errors))
    axes = resolve_axes(record, models, controller_class.__name__)
    context = {'database': database, 'device': device, 'record': record, 'driver_class': controller_class.__name__}
    return props, axes, context


def save_profile_value(context, axis, section, name, value):
    """Persist edits only in the profile loaded by this running controller."""
    database = context['database']
    model = context['record'].get('axes', {}).get(str(axis), {}).get('model')
    if not model:
        raise ValueError(f'No profile selected for axis {axis}')
    target = MODEL_PREFIX + '/' + model
    profile = read_tree(database, target)
    if not profile or profile.get('driver_class') != context['driver_class']:
        raise ValueError(f'Missing or incompatible profile: {model}')
    before = _encode_tree(profile)
    profile.setdefault(section, {})[name] = value
    after = _encode_tree(profile)
    changed = {k: v for k, v in after.items() if before.get(k) != v}
    if changed:
        database.put_property(target, changed)


def attribute_label(name, fallback):
    """PyTango DevString attributes use Latin-1; keep full Unicode in Tango DB.

    Use the Sardana element alias when its human label cannot be represented,
    rather than raising on every panel read or returning mojibake.
    """
    try:
        name.encode('latin-1')
    except UnicodeEncodeError:
        return fallback
    return name


def finite(value, name):
    if isinstance(value, bool):
        raise ValueError(f'{name} must be a finite number')
    try:
        value = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be a finite number') from exc
    if not math.isfinite(value):
        raise ValueError(f'{name} must be a finite number')
    return value


class MotorUnits:
    """Encoder counts <-> selected input unit, including tangent-arm rotation.

    For a tangent arm, the nominal scale used by Sardana's velocity interface
    is the derivative at zero angle. SV and SA always remain encoder quantities;
    constant encoder velocity is not constant angular velocity over that arm.
    """
    def __init__(self, config):
        self.name = config.get('name', '')
        self.model = config.get('model', '')
        self.unit = config.get('input_units', 'custom')
        if self.unit not in ('steps', 'mm', 'deg', 'custom'):
            raise ValueError('input_units must be steps, mm or deg')
        self.conversion = dict(config.get('conversion', {}))
        self.kind = 'linear'
        self.zero = 0.0
        if self.unit in ('steps', 'custom'):
            self.scale = 1.0 if self.unit == 'steps' else finite(
                config.get('steps_per_unit', 1), 'steps_per_unit')
        else:
            if self.conversion.get('unit') != self.unit:
                raise ValueError(f'No conversion to {self.unit} for motor {self.model or self.name}')
            self.kind = self.conversion.get('kind', 'linear')
            if self.kind == 'linear':
                self.scale = finite(self.conversion.get('counts_per_unit'), 'counts_per_unit')
            elif self.kind == 'tangent_arm' and self.unit == 'deg':
                self.arm = finite(self.conversion.get('arm_length_mm'), 'arm_length_mm')
                self.counts_per_mm = finite(self.conversion.get('counts_per_mm'), 'counts_per_mm')
                if self.arm <= 0 or self.counts_per_mm <= 0:
                    raise ValueError('Tangent-arm dimensions must be positive')
                if self.conversion.get('zero_count') is None:
                    raise ValueError('Set zero_count at the tangent-arm geometric centre before using deg')
                self.zero = finite(self.conversion['zero_count'], 'zero_count')
                self.max_angle = finite(self.conversion.get('max_angle_deg', 6.3), 'max_angle_deg')
                if not 0 < self.max_angle < 90:
                    raise ValueError('max_angle_deg must be in 0..90, exclusive')
                self.scale = self.counts_per_mm * self.arm * math.pi / 180
            else:
                raise ValueError(f'Unsupported coordinate conversion: {self.kind}')
        if self.scale <= 0:
            raise ValueError('Encoder scale must be positive')
        if self.unit != 'custom' and 'steps_per_unit' in config:
            if not math.isclose(finite(config['steps_per_unit'], 'steps_per_unit'), self.scale):
                raise ValueError('steps_per_unit conflicts with input_units conversion')

    def from_counts(self, counts, offset=0.0):
        counts = finite(counts, 'encoder position')
        if self.kind == 'tangent_arm':
            value = math.degrees(math.atan((counts - self.zero) / (self.counts_per_mm * self.arm)))
        else:
            value = counts / self.scale
        return value + offset

    def to_counts(self, value, offset=0.0):
        value = finite(value, 'position') - offset
        if self.kind == 'tangent_arm':
            if abs(value) > self.max_angle:
                raise ValueError(f'Tangent-arm target exceeds +/-{self.max_angle} deg')
            return self.zero + self.counts_per_mm * self.arm * math.tan(math.radians(value))
        return value * self.scale

    def set_scale(self, value):
        value = finite(value, 'step_per_unit')
        if value <= 0:
            raise ValueError('step_per_unit must be positive')
        if self.unit != 'custom' and not math.isclose(value, self.scale):
            raise ValueError('Scale is selected by input_units; edit the conversion properties in the Tango database')
        self.scale = value

def migrate_json(filename, database, apply=False):
    """One-time, verified migration. Pool must be stopped before applying it.

    No hardware is opened. Existing controller properties become the single
    source of connection settings. The old ConfigFile property is removed last.
    Only properties belonging to this configuration are changed.
    """
    if hasattr(database, 'set_timeout_millis'):
        database.set_timeout_millis(60000)
    import copy
    import importlib
    import json
    from pathlib import Path
    root = json.loads(Path(filename).read_text(encoding='utf-8'))
    if root.get('format_version') != 1:
        raise ValueError('Migration accepts legacy format_version=1 only')
    drivers = {'MercuryC862Controller': ('mercury_c862_ctrl', 'MercuryC862Controller'),
               'SMCDZ15Controller': ('smcd_z15_ctrl', 'SMCDZ15Controller'),
               'DCS210Controller': ('DCS210Controller', 'DCS210Controller')}
    operations = []
    models = {name: runtime_profile(model) for name, model in root.get('device_models', {}).items()}
    for name, model in models.items():
        operations.append((False, MODEL_PREFIX + '/' + name, _encode_tree(model), model))
    migrated = []
    for instance, source in root['controllers'].items():
        module, klass_name = drivers[source['driver_class']]
        klass = getattr(importlib.import_module(module), klass_name)
        device = database.get_device_alias(instance)
        # Re-running on a live database must not reapply an outdated file.
        existing = read_tree(database, device, device=True)
        if existing:
            raise ValueError(f'{instance} already uses database configuration; refusing to overwrite it from JSON')
        record = runtime_record(copy.deepcopy(source), models)
        record['format_version'] = 3
        errors = profile_configuration_errors(record, models)
        for error in errors: print('CONFIGURATION REQUIRED: ' + instance + ': ' + error)
        axes = resolve_axes(record, models, klass_name) if not errors else {}
        # Run all plugin-specific validation offline, using an isolated in-memory
        # representation of the proposed database, never real serial I/O.
        class PreviewDatabase:
            def get_device_alias(self, name): return device
            def get_device_name(self, pattern, klass): return []
            def get_object_list(self, pattern): return [MODEL_PREFIX + '/' + name for name in models]
            def get_device_property_list(self, target, pattern): return list(_encode_tree(record))
            def get_device_property(self, target, keys): return {k: _encode_tree(record).get(k, []) for k in keys}
            def get_object_property_list(self, target, pattern):
                return list(_encode_tree(models[target.rsplit('/', 1)[1]]))
            def get_property(self, target, keys): return _encode_tree(models[target.rsplit('/', 1)[1]])
        props = {}
        declared = {k.lower(): k for k in klass.ctrl_properties}
        for key, value in source.get('properties', {}).items():
            if key.lower() in ('axisconfigfile', 'configfile'):
                if value: raise ValueError(f'{instance}: migrate the legacy {key} reference separately')
                continue
            if klass_name == 'MercuryC862Controller' and key.lower() in {k.lower() for k in RETIRED_PI_PROPERTIES}:
                continue
            canonical = declared.get(key.lower())
            if canonical is None: raise ValueError(f'Unknown property for {instance}: {key}')
            expected = klass.ctrl_properties[canonical]['type']
            if not (type(value) is expected or expected is float and type(value) is int):
                raise ValueError(f'Invalid type for {instance}.{key}')
            props[canonical] = value
        if klass_name in MOTOR_DRIVERS:
            props.setdefault('MotorCount', max((int(k) for k in record.get('axes', {})), default=0))
        effective = {k: v.get('defaultvalue') for k, v in klass.ctrl_properties.items()}
        effective.update(props)
        effective['Offline'] = True
        if not errors:
            validator = klass(instance, effective, configuration_database=PreviewDatabase())
            for axis in axes: validator.AddDevice(axis)
            validator.Close()
        native = {key: [('true' if value else 'false') if type(value) is bool else str(value)]
                  for key, value in props.items()}
        operations.append((True, device, dict(_encode_tree(record), **native), record))
        migrated.append((instance, device))
    print(f'Migration plan: {len(migrated)} controllers, {len(models)} model profiles; {sum(len(x[2]) for x in operations)} Tango properties.')
    if not apply:
        print('Dry run passed. No database changes or serial commands.')
        return operations
    # Keep a property-level rollback in memory, not a copy of the Tango database.
    undo = []
    try:
        for device, target, values, tree in operations:
            names = list(values)
            get_list = database.get_device_property_list if device else database.get_object_property_list
            all_names = get_list(target, '*')
            existing_names = {x.lower() for x in (all_names.value_string if hasattr(all_names, 'value_string') else all_names)}
            get_props = database.get_device_property if device else database.get_property
            old = get_props(target, names)
            undo.append((device, target, {k: v for k, v in old.items() if k.lower() in existing_names},
                         [k for k in names if k.lower() not in existing_names]))
            put = database.put_device_property if device else database.put_property
            put(target, values)
            if read_tree(database, target, device) != tree:
                raise RuntimeError(f'Migration readback mismatch: {target}')
            readback = get_props(target, list(values))
            if {k.lower(): list(v) for k, v in readback.items()} != {k.lower(): v for k, v in values.items()}:
                raise RuntimeError(f'Property readback mismatch: {target}')
        for instance, target in migrated:
            old = database.get_device_property(target, ['ConfigFile', 'AxisConfigFile'])
            undo.append((True, target, {k: v for k, v in old.items() if v}, []))
            database.delete_device_property(target, ['ConfigFile', 'AxisConfigFile'])
            if any(database.get_device_property(target, ['ConfigFile', 'AxisConfigFile']).values()):
                raise RuntimeError(f'Could not remove legacy file references: {instance}')
        print('Migration verified. All configuration is now stored in Tango. Start Pool with the updated drivers.')
    except Exception:
        for device, target, old, added in reversed(undo):
            put = database.put_device_property if device else database.put_property
            delete = database.delete_device_property if device else database.delete_property
            if old: put(target, old)
            if added: delete(target, added)
        raise
    return operations


if __name__ == '__main__':
    import argparse
    import tango
    parser = argparse.ArgumentParser(description='Migrate legacy device settings to the Tango database. Stop Pool before --apply.')
    parser.add_argument('filename', nargs='?', help='Legacy devices.json, read once for migration')
    parser.add_argument('--prune', action='store_true', help='Remove non-runtime properties from an already migrated database')
    parser.add_argument('--apply', action='store_true', help='Write and verify; without this flag only validate')
    args = parser.parse_args()
    database = tango.Database()
    if args.prune and args.filename: parser.error('--prune does not accept a JSON filename')
    if not args.prune and not args.filename: parser.error('Provide a legacy file or use --prune')
    if args.apply:
        import json
        from pathlib import Path
        if args.prune:
            devices = [name for name in database.get_device_name('*', 'Controller').value_string
                       if read_tree(database, name, True).get('driver_class') in PARAMETER_FIELDS]
        else:
            instances = json.loads(Path(args.filename).read_text())['controllers']
            devices = [database.get_device_alias(name) for name in instances]
        servers = {database.get_device_info(name).ds_full_name for name in devices}
        for server in servers:
            try:
                admin = tango.DeviceProxy('dserver/' + server)
                admin.set_timeout_millis(2000)
                admin.ping()
            except tango.DevFailed:
                continue
            parser.error('Stop the Pool server before --apply: ' + server)
    if args.prune: prune_database(database, apply=args.apply)
    else: migrate_json(args.filename, database, apply=args.apply)
