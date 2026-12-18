#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
ts_require sys/database/2
"$TS_PREFIX/bin/python" "$TS_SCRIPT_DIR/_check_profiles.py"
systemctl --user stop tango-macroserver.service tango-pool.service
systemctl --user start tango-pool.service
ts_wait "$TS_POOL" --pool
systemctl --user start tango-macroserver.service
ts_wait "$TS_DOOR"
printf 'Pool и MacroServer перезапущены, настройки перечитаны из базы.\n'
