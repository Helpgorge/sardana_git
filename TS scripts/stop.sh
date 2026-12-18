#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"
systemctl --user stop tango-macroserver.service tango-pool.service tango-database.service
printf 'MacroServer, Pool и Databaseds остановлены. MariaDB продолжает работать.\n'
