#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
ts_environment
if ! ts_help_requested "$@"; then
    ts_require "$TS_POOL"
    if [[ $# == 0 ]]; then
        set -- motor/mercury/1/Position motor/mercury/1/Velocity motor/mercury/1/Initialized \
               motor/mercury/2/Position motor/mercury/2/Velocity motor/mercury/2/Initialized \
               counter/dcs210/1/State counter/dcs210/1/Value
    fi
fi
"$TS_PREFIX/bin/taurus" form --window-name 'Моторы PI и счётчик фотонов' "$@"
