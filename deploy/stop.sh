#!/bin/bash
# Stops the server started by start.sh: SIGTERM, which the server turns into
# an orderly shutdown (clients are told first).
#
# Only ever signals the process recorded in server.pid, and only after
# checking that it really is this install's sw-server. Other processes of the
# same account are never touched.
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

cd "$SW_SERVER"
[ -f server.pid ] || { echo "not running (no server.pid)"; exit 0; }
pid="$(cat server.pid)"
is_ours() { sw_is_server "$pid"; }

if ! is_ours; then
    echo "not running (stale server.pid removed)"
    rm -f server.pid
    exit 0
fi

kill -TERM "$pid"
for _ in $(seq 1 50); do
    is_ours || break
    sleep 0.2
done
if is_ours; then
    echo "pid $pid did not stop within 10 s; left running" >&2
    exit 1
fi
rm -f server.pid
echo "stopped pid $pid"
tail -n 3 server.log
