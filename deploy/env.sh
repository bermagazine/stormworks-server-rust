# Shared settings for the deploy scripts. Sourced, not executed.
#
# Everything lives under one directory ($SW_ROOT): sources, the Rust
# toolchain, SteamCMD, the built server and the home directory Steam writes
# to. Nothing is installed system-wide, no packages are added, no shell
# profiles are edited. Removing the directory removes the whole install.

SW_ROOT="${SW_ROOT:-/opt/stormworks-rs}"

# Unprivileged account that builds and runs everything.
SW_USER="${SW_USER:-nobody}"
SW_GROUP="${SW_GROUP:-nogroup}"

SW_SRC="$SW_ROOT/src"
SW_STEAMCMD="$SW_ROOT/steamcmd"
SW_SERVER="$SW_ROOT/server"

export RUSTUP_HOME="$SW_ROOT/toolchain/rustup"
export CARGO_HOME="$SW_ROOT/toolchain/cargo"
export HOME="$SW_ROOT/home"
export TMPDIR="$SW_ROOT/tmp"
export PATH="$CARGO_HOME/bin:/usr/local/bin:/usr/bin:/bin"

# True when process $1 is a running sw-server of this install. Right after a
# rebuild replaced the binary the kernel reports the old path as "(deleted)".
sw_is_server() {
    local exe
    exe="$(readlink "/proc/$1/exe" 2>/dev/null)" || return 1
    [ "$exe" = "$SW_SERVER/sw-server" ] || [ "$exe" = "$SW_SERVER/sw-server (deleted)" ]
}

# Lets the Steamworks SDK find steamclient.so on its first try. Without this
# it still finds it under $HOME/.steam/sdk64, but prints a "dlopen failed"
# notice into the server log first. Called by the scripts that start the
# server, not for builds.
sw_use_steam_client() {
    export LD_LIBRARY_PATH="$SW_STEAMCMD/linux64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
}

# Re-executes the calling script as $SW_USER when started by root.
drop_privileges() {
    if [ "$(id -u)" = 0 ]; then
        exec setpriv --reuid="$SW_USER" --regid="$SW_GROUP" --clear-groups --no-new-privs \
            /bin/bash "$0" "$@"
    fi
}
