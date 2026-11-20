#!/usr/bin/env bash
# Board-side installer: put a built robotd on /usr/local/bin and register
# robotd.service with systemd. Run as root on the AX board (Ubuntu 22.04).
#
# Usage: scripts/install-service.sh [BIN] [UNIT]
# Defaults work from a repository checkout on the board; scripts/deploy-ax.sh
# passes explicit /tmp paths instead.
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo 'Run as root on the AX board.' >&2; exit 1; }
bin="${1:-target/aarch64-unknown-linux-gnu/release/robotd}"
unit="${2:-crates/robotd/systemd/robotd.service}"
[ -f "$bin" ] || { echo "missing binary: $bin" >&2; exit 1; }
[ -f "$unit" ] || { echo "missing unit: $unit" >&2; exit 1; }
install -m 755 "$bin" /usr/local/bin/robotd
install -m 644 "$unit" /etc/systemd/system/robotd.service
systemctl daemon-reload
systemctl enable --now robotd.service
systemctl --no-pager --lines=0 status robotd.service
echo "Logs: journalctl -u robotd -f"
echo "After a reinstall, run: systemctl restart robotd"
