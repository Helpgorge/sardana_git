#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
ts_environment
if ! ts_help_requested "$@"; then ts_require sys/database/2; fi
"$TS_PREFIX/bin/jive" "$@"
