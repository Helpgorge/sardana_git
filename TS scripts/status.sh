#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
result=0
for unit in tango-database tango-pool tango-macroserver; do
    state=$(systemctl --user is-active "$unit.service" || true)
    enabled=$(systemctl --user is-enabled "$unit.service" || true)
    printf '%-20s состояние: %-10s автозапуск: %s\n' "$unit" "$state" "$enabled"
    [[ "$state" == active ]] || result=1
done
printf 'MariaDB: %s\n' "$(systemctl is-active mariadb.service || true)"
exit "$result"
