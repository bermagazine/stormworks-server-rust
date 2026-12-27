#!/bin/bash
# Restarts the live server when its log has been silent for SW_HANG_MINUTES
# (12): the status line is written every five minutes of the clock, so a log
# that old is a tick that does not end. Run by stormworks-rs-watchdog.timer
# as root; what it did is in $SW_ROOT/server/watchdog.log.
set -euo pipefail
unit=stormworks-rs.service
server="${SW_ROOT:-/opt/stormworks-rs}/server"
limit="${SW_HANG_MINUTES:-12}"
systemctl is-active --quiet "$unit" || exit 0
[ -f "$server/server.log" ] || exit 0
age=$(( ($(date +%s) - $(stat -c %Y "$server/server.log")) / 60 ))
if [ "$age" -ge "$limit" ]; then
    echo "$(date -u +%FT%TZ) no log line for $age min: restarting $unit" >> "$server/watchdog.log"
    systemctl restart "$unit"
fi
