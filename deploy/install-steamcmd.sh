#!/bin/bash
# Installs SteamCMD into $SW_ROOT/steamcmd and makes its 64-bit Steam client
# library visible to the server.
#
# The Steamworks SDK inside the server needs `steamclient.so` to talk to
# Steam. SteamCMD ships it; the SDK looks for it at
# $HOME/.steam/sdk64/steamclient.so, and $HOME is $SW_ROOT/home here.
#
# The game's data files (app 1247090, Windows depot) are NOT downloaded: the
# server does not read them yet. When it does:
#   steamcmd.sh +@sSteamCmdForcePlatformType windows \
#       +force_install_dir "$SW_ROOT/game" +login anonymous \
#       +app_update 1247090 validate +quit
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

mkdir -p "$SW_STEAMCMD" "$HOME"
cd "$SW_STEAMCMD"
if [ ! -x steamcmd.sh ]; then
    curl -sSfL https://steamcdn-a.akamaihd.net/client/installer/steamcmd_linux.tar.gz | tar -xz
fi
# First run updates SteamCMD itself and fetches linux64/steamclient.so.
./steamcmd.sh +quit || echo "steamcmd exited with status $? (checked below)"

client="$SW_STEAMCMD/linux64/steamclient.so"
[ -f "$client" ] || { echo "missing $client after SteamCMD update" >&2; exit 1; }
mkdir -p "$HOME/.steam/sdk64"
ln -sfn "$client" "$HOME/.steam/sdk64/steamclient.so"
ls -l "$HOME/.steam/sdk64/"
