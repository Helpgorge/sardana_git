#!/usr/bin/env bash
# Fallback recovery: wait for exported Pool elements, including OFF/FAULT hardware.
set -Eeuo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
PREFIX=${TANGO_SARDANA_PREFIX:-$HOME/miniforge3/envs/tango-sardana}
export TANGO_HOST=${TANGO_HOST:-localhost:10000}

systemctl --user restart tango-pool.service
"$PREFIX/bin/python" - "$SCRIPT_DIR/examples/pool_devices.json" <<'PY'
import json
import sys
import time
from pathlib import Path

import tango

manifest = json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
expected = {item['name'] for item in manifest['controllers']}
deadline = time.monotonic() + 60
last_error = None
while time.monotonic() < deadline:
    try:
        pool = tango.DeviceProxy(manifest['pool'])
        pool.set_timeout_millis(1500)
        actual = {json.loads(item)['name'] for item in pool.ControllerList}
        if not expected <= actual:
            raise RuntimeError('Pool controller initialization is not complete')
        for item in manifest['elements']:
            device = tango.DeviceProxy(item['full_name'])
            device.set_timeout_millis(1500)
            device.ping()
            device.state()  # OFF/FAULT for absent USB is valid, not a startup failure.
        group_name = manifest['measurement_group']['name']
        groups = {item['name']: item for item in
                  (json.loads(text) for text in pool.MeasurementGroupList)}
        group = tango.DeviceProxy(groups[group_name]['full_name'])
        group.set_timeout_millis(1500)
        group.ping()
        group.state()
        print('Pool initialized; all configured devices are exported')
        break
    except Exception as exc:
        last_error = exc
        time.sleep(0.5)
else:
    raise SystemExit(f'Pool was not ready after 60 seconds: {last_error}')
PY
systemctl --user restart tango-macroserver.service
"$PREFIX/bin/python" "$HOME/tango_sardana_wait.py" door/test/1 60
