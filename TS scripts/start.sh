#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
ts_environment
if ! systemctl is-active --quiet mariadb.service; then
    printf 'MariaDB не запущена. Запустите её: sudo systemctl start mariadb\n' >&2
    exit 1
fi
systemctl --user start tango-database.service
ts_wait sys/database/2
"$TS_PREFIX/bin/python" "$TS_SCRIPT_DIR/_check_profiles.py"
systemctl --user start tango-pool.service
ts_wait "$TS_POOL" --pool
systemctl --user start tango-macroserver.service
ts_wait "$TS_DOOR"
printf 'Tango и Sardana запущены. TANGO_HOST=%s\n' "$TANGO_HOST"
