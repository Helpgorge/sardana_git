#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
ts_environment
if ts_help_requested "$@"; then "$TS_PREFIX/bin/sardanactl" macroexecutor "$@"; exit $?; fi
ts_require "$TS_DOOR"
if [[ $# == 0 ]]; then set -- "$TS_DOOR"; fi
"$TS_PREFIX/bin/sardanactl" macroexecutor "$@"
