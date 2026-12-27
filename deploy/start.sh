#!/bin/bash
# Starts the server in the background as the unprivileged account.
#
#   start.sh [server arguments]      e.g.  start.sh --trace --ticks 450000
#
# Output goes to $SW_ROOT/server/server.log, the process id to server.pid.
# Stop it with stop.sh. Nothing restarts it: after a reboot or a crash it
# stays down until started again. For tests by hand: the live server is the
# service stormworks-rs (live.sh), which restarts it and keeps its logs.
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

cd "$SW_SERVER"
if [ -f server.pid ] && sw_is_server "$(cat server.pid)"; then
    echo "already running, pid $(cat server.pid)" >&2
    exit 1
fi

# Keep the previous run's log for comparison.
[ -f server.log ] && mv -f server.log server.log.1

sw_use_steam_client

# Non-interactive bash keeps background jobs in its own process group, so
# setsid does not fork here and $! is the server itself.
setsid ./sw-server +server_dir "$SW_SERVER/data" "$@" > server.log 2>&1 < /dev/null &
echo $! > server.pid
sleep 1
if sw_is_server "$(cat server.pid)"; then
    echo "started, pid $(cat server.pid), log $SW_SERVER/server.log"
else
    echo "server exited right away; log follows" >&2
    cat server.log >&2
    rm -f server.pid
    exit 1
fi
