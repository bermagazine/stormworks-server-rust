#!/bin/bash
# Starts the server in the foreground as the unprivileged account.
# Extra arguments go to the server, e.g.:  run.sh --unlisted --ticks 600
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

cd "$SW_SERVER"
sw_use_steam_client
exec ./sw-server +server_dir "$SW_SERVER/data" "$@"
