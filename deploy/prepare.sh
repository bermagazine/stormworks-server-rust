#!/bin/bash
# Run once as root: hands the install directory to the unprivileged account.
# This is the only step that needs root.
set -euo pipefail
. "$(dirname "$0")/env.sh"

[ "$(id -u)" = 0 ] || { echo "run as root" >&2; exit 1; }
mkdir -p "$SW_SRC" "$SW_ROOT/toolchain" "$SW_STEAMCMD" "$SW_SERVER/data" "$HOME" "$TMPDIR"
chown -R "$SW_USER:$SW_GROUP" "$SW_ROOT"
chmod 750 "$SW_ROOT"
echo "prepared $SW_ROOT for $SW_USER"
