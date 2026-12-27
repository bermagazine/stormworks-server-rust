#!/bin/bash
# Builds the server with the Steam backend and Bullet (needs g++ and cmake)
# and installs it into
# $SW_ROOT/server together with the Steamworks library it links against.
#
#   build.sh           build and install
#   build.sh check     type-check only (fast)
#   build.sh test      run the workspace tests natively
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

cd "$SW_SRC"
jobs="${SW_JOBS:-4}"   # leave cores for whatever else runs on the machine

case "${1:-build}" in
check)
    nice -n 19 cargo check -p sw-server --features steam,bullet -j "$jobs"
    ;;
test)
    # Without the steam feature: the backend has no unit tests, and test
    # binaries would not find the SDK library at run time.
    nice -n 19 cargo test --workspace -j "$jobs"
    ;;
build)
    nice -n 19 cargo build --release -p sw-server --features steam,bullet -j "$jobs"
    # steamworks-sys copies the SDK library into its build output directory.
    lib="$(find target/release/build -path '*steamworks-sys-*/out/libsteam_api.so' | head -n 1)"
    if [ -z "$lib" ]; then
        # Fall back to the copy inside the crate's bundled SDK.
        lib="$(find "$CARGO_HOME/registry/src" -path '*steamworks-sys-*/linux64/libsteam_api.so' | head -n 1)"
    fi
    [ -n "$lib" ] || { echo "libsteam_api.so not found in the build output" >&2; exit 1; }
    mkdir -p "$SW_SERVER/data"
    install -m 755 target/release/sw-server "$SW_SERVER/sw-server.new"
    install -m 644 "$lib" "$SW_SERVER/libsteam_api.so"
    mv -f "$SW_SERVER/sw-server.new" "$SW_SERVER/sw-server"
    ls -l "$SW_SERVER"
    ;;
*)
    echo "usage: $0 [build|check|test]" >&2
    exit 2
    ;;
esac
