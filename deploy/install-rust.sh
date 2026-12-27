#!/bin/bash
# Installs the Rust toolchain into $SW_ROOT/toolchain (official rustup
# installer, minimal profile, no changes to shell profiles).
set -euo pipefail
. "$(dirname "$0")/env.sh"
drop_privileges "$@"

mkdir -p "$RUSTUP_HOME" "$CARGO_HOME" "$HOME"
if [ ! -x "$CARGO_HOME/bin/cargo" ]; then
    installer="$SW_ROOT/toolchain/rustup-init.sh"
    curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs -o "$installer"
    sh "$installer" -y --no-modify-path --profile minimal --default-toolchain stable
    rm -f "$installer"
fi
rustc --version
cargo --version
