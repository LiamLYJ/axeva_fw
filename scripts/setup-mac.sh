#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
[[ "$(uname -s)" == Darwin && "$(uname -m)" == arm64 ]] || { echo 'This setup is verified for Apple Silicon macOS.' >&2; exit 1; }
for tool in rustup uv; do
    command -v "$tool" >/dev/null || { echo "Missing prerequisite: $tool" >&2; exit 1; }
done
mkdir -p tmp
export TMPDIR="$root/tmp"
export UV_CACHE_DIR="$root/tmp/uv-cache"
# curl worked on this host where rustup's default HTTP backend stalled.
export RUSTUP_USE_CURL="${RUSTUP_USE_CURL:-1}"
if ! rustup run 1.94.1 rustc --version >/dev/null 2>&1; then
    rustup toolchain install 1.94.1 --profile minimal --component rustfmt --target aarch64-unknown-linux-gnu
fi
if ! rustup target list --toolchain 1.94.1 --installed | grep -qx aarch64-unknown-linux-gnu; then
    rustup target add --toolchain 1.94.1 aarch64-unknown-linux-gnu
fi
if ! rustup component list --toolchain 1.94.1 --installed | grep -q '^rustfmt-'; then
    rustup component add --toolchain 1.94.1 rustfmt
fi
if [[ ! -x .tools/ax-build/bin/python ]]; then
    uv venv --python 3.12 .tools/ax-build
fi
uv pip install --python .tools/ax-build/bin/python -r scripts/requirements-build.txt
zig_bin="$(.tools/ax-build/bin/python -c 'from pathlib import Path; import ziglang; print(Path(ziglang.__file__).parent / "zig")')"
ln -sf "$zig_bin" .tools/ax-build/bin/zig
.tools/ax-build/bin/zig version
.tools/ax-build/bin/cargo-zigbuild --version
