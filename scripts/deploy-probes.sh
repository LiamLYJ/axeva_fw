#!/usr/bin/env bash
# Build and stage diagnostic executables. Does not start hardware or install a service.
set -euo pipefail
host="${1:?usage: scripts/deploy-probes.sh root@<board>}"
[[ "$host" != -* && "$host" != *[[:space:]]* ]] || { echo 'Invalid SSH host' >&2; exit 1; }
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
scripts/build-ax.sh
stage="$(mktemp -d "$root/tmp/deploy-probes.XXXXXX")"
remote="/root/rescuer_fw/tmp/$(basename "$stage")"
bin="$root/target/aarch64-unknown-linux-gnu/release"
(cd "$bin" && shasum -a 256 robotd servo-probe imu-probe) > "$stage/SHA256SUMS"
ssh "$host" "mkdir -p '$remote'"
scp "$bin/robotd" "$bin/servo-probe" "$bin/imu-probe" "$stage/SHA256SUMS" "$host:$remote/"
ssh "$host" "cd '$remote' && sha256sum -c SHA256SUMS"
printf 'Deployed to %s:%s\nIdentity-only command: %s/imu-probe\n' "$host" "$remote" "$remote"
