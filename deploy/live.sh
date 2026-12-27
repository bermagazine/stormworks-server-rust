#!/bin/bash
# The live server in the foreground, for a supervisor (stormworks-rs.service).
#
# Its arguments are the ones of $SW_SERVER/live.conf and nowhere else
# (live.conf.example): what the server runs with is read from that file at
# every start. Before the start the last run's log goes to logs/ and old
# logs and recordings are packed or dropped. The log of the run is
# server.log, as with start.sh.
#
#   systemctl restart stormworks-rs      after a change of live.conf or a build
#   systemctl stop stormworks-rs         stays down until started again
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

cd "$SW_SERVER"
SW_ARGS=()
SW_DEBUG=0
SW_KEEP_LOGS=30
SW_KEEP_RECORDS=10
SW_RECORD_DAYS=30
[ -f live.conf ] && . ./live.conf

# The last run's log, named by when it ended.
mkdir -p logs
if [ -s server.log ]; then
    mv -f server.log "logs/server-$(date -u -r server.log +%Y%m%d-%H%M%S).log"
fi
# Beside the start, not before it: packing a day of recordings takes a while.
(
    # A pattern that matches nothing is no reason to stop.
    set +e +o pipefail
    # Logs: the newest two as they are, the others packed, SW_KEEP_LOGS in all.
    ls -1t logs/server-*.log 2>/dev/null | tail -n +3 | xargs -r nice -n 19 gzip -f
    ls -1t logs/server-*.log logs/server-*.log.gz 2>/dev/null | tail -n +$((SW_KEEP_LOGS + 1)) | xargs -r rm -f
    # Recordings of what clients sent (--record): the newest SW_KEEP_RECORDS
    # as they are, the others packed; packed ones go after SW_RECORD_DAYS days.
    ls -1t client-*.jsonl 2>/dev/null | tail -n +$((SW_KEEP_RECORDS + 1)) | xargs -r nice -n 19 gzip -f
    find . -maxdepth 1 -name 'client-*.jsonl.gz' -mtime +"$SW_RECORD_DAYS" -delete
) > /dev/null 2>&1 &

args=("${SW_ARGS[@]}")
if [ "$SW_DEBUG" = 1 ]; then
    args=(--debug "${args[@]}")
fi
sw_use_steam_client
echo $$ > server.pid
exec ./sw-server +server_dir "$SW_SERVER/data" "${args[@]}" --record "client-$(date -u +%Y%m%d-%H%M%S).jsonl" >> server.log 2>&1 < /dev/null
