#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
for tool in cargo-zigbuild zig python; do
    [[ -x "$root/.tools/ax-build/bin/$tool" ]] || { echo 'Run scripts/setup-mac.sh first.' >&2; exit 1; }
done
mkdir -p tmp
export TMPDIR="$root/tmp"
export PATH="$root/.tools/ax-build/bin:$PATH"
export CARGO_TARGET_DIR="$root/target"
export CARGO_ZIGBUILD_CACHE_DIR="$root/tmp/zigbuild"
export ZIG_GLOBAL_CACHE_DIR="$root/tmp/zig-global"
export ZIG_LOCAL_CACHE_DIR="$root/tmp/zig-local"
# The verified AX board runs Ubuntu 22.04 ARM64 with glibc 2.35.
cargo zigbuild --release --locked --workspace --bins --target aarch64-unknown-linux-gnu.2.35 "$@"
for binary in robotd servo-probe imu-probe; do
    python scripts/verify-ax.py "target/aarch64-unknown-linux-gnu/release/$binary"
done
