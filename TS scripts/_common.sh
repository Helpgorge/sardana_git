#!/usr/bin/env bash
# Shared environment. No servers or applications are started by this file.
set -Eeuo pipefail
TS_SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
TS_PREFIX=${TANGO_SARDANA_PREFIX:-$HOME/miniforge3/envs/tango-sardana}
export PATH="$TS_PREFIX/bin:$PATH"
export TANGO_HOST=${TANGO_HOST:-localhost:10000}
export QT_API=${QT_API:-pyqt5}
TS_DOOR=${TS_DOOR:-door/test/1}
TS_POOL=${TS_POOL:-pool/test/1}
if [[ -z ${TS_SPOCK_PROFILE:-} ]]; then
    if [[ -f "$HOME/.ipython/profile_spocklab12/ipython_config.py" ]]; then
        TS_SPOCK_PROFILE=spocklab12
    else
        TS_SPOCK_PROFILE=spockdoor
    fi
fi

ts_environment() {
    [[ -x "$TS_PREFIX/bin/python" ]] || {
        printf 'Среда Miniforge не найдена: %s\n' "$TS_PREFIX" >&2; return 1;
    }
}

ts_help_requested() {
    for argument in "$@"; do
        [[ "$argument" == --help || "$argument" == -h || "$argument" == --version ]] && return 0
    done
    return 1
}

ts_wait() {
    "$TS_PREFIX/bin/python" "$TS_SCRIPT_DIR/_wait_ready.py" "$@"
}

ts_require() {
    ts_environment
    if ! "$TS_PREFIX/bin/python" - "$1" <<'CHECK'
import sys,tango
try:
    p=tango.DeviceProxy(sys.argv[1]);p.set_timeout_millis(2000);p.ping()
except tango.DevFailed:
    raise SystemExit(1)
CHECK
    then
        printf 'Устройство %s недоступно. Сначала выполните:\n  "%s/start.sh"\n' "$1" "$TS_SCRIPT_DIR" >&2
        return 1
    fi
}

# Only the outermost script keeps its terminal; child service scripts return.
if [[ -t 0 && -t 1 && -z ${TS_TERMINAL_OWNER_PID:-} ]]; then
    export TS_TERMINAL_OWNER_PID=$$
fi

ts_keep_terminal() {
    local result=$?
    trap - EXIT
    if [[ ${TS_KEEP_TERMINAL:-1} == 1 && ${TS_TERMINAL_OWNER_PID:-} == $$ && -t 0 && -t 1 ]]; then
        printf '\nСкрипт завершён. Код возврата: %s.\n' "$result"
        printf 'Для выхода нажмите любую клавишу…'
        IFS= read -r -s -n 1 || true
        printf '\n'
    fi
    return "$result"
}
trap ts_keep_terminal EXIT
