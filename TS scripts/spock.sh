#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
ts_environment
if ts_help_requested "$@"; then "$TS_PREFIX/bin/spock" "$@"; exit $?; fi
ts_require "$TS_DOOR"
use_terminal=1
if [[ -t 0 && -t 1 ]] || [[ ${TS_SPOCK_IN_TERMINAL:-0} == 1 ]]; then use_terminal=0; fi
for argument in "$@"; do
    [[ "$argument" == -c || "$argument" == --IPKernelApp.parent_appname=* ]] && use_terminal=0
done
if (( use_terminal )); then
    if command -v gnome-terminal >/dev/null; then
        exec gnome-terminal --wait --window --title=Spock -- env TS_SPOCK_IN_TERMINAL=1 "$TS_SCRIPT_DIR/spock.sh" "$@"
    elif command -v x-terminal-emulator >/dev/null; then
        exec x-terminal-emulator -e env TS_SPOCK_IN_TERMINAL=1 "$TS_SCRIPT_DIR/spock.sh" "$@"
    fi
    printf 'Откройте обычный терминал и запустите "%s/spock.sh"\n' "$TS_SCRIPT_DIR" >&2
    exit 1
fi
"$TS_PREFIX/bin/spock" --profile="$TS_SPOCK_PROFILE" "$@"
