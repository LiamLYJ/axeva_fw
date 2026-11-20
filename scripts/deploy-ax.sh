#!/usr/bin/env bash
# Build for AX and push the robotd systemd service to the board in one step.
# The board is reached as root over SSH (the 2026-11-02 bring-up used /root/).
#
# Usage: scripts/deploy-ax.sh root@<board-ip>
set -euo pipefail
host="${1:?usage: scripts/deploy-ax.sh root@<board>}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
scripts/build-ax.sh
bin="target/aarch64-unknown-linux-gnu/release/robotd"
unit="crates/robotd/systemd/robotd.service"
# Staging happens in the *board's* /tmp: the scp destination and every path
# inside the ssh string below are remote. The Mac's /tmp is never touched.
scp "$bin" "$unit" scripts/install-service.sh "${host}:/tmp/"
ssh "$host" "sh /tmp/install-service.sh /tmp/robotd /tmp/robotd.service; rm -f /tmp/robotd /tmp/robotd.service /tmp/install-service.sh"
