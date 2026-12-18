#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
"$TS_SCRIPT_DIR/stop.sh"
"$TS_SCRIPT_DIR/start.sh"
