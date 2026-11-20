# AX650N Linux driver sources

This directory pins Linux USB driver dependencies from the 2026-11-11
bring-up and the later AX300 replacement. Rust protocol code lives separately
in `crates/`; Cargo does not build or link these kernel modules.
The maintained tool is [scripts/ax-drivers.py](../../scripts/ax-drivers.py);
see the [installation guide](../../docs/ax650n-linux-drivers.md) for wiring,
matching-kernel prerequisites, activation, validation and rollback.

- `ch341/`: unmodified Linux 5.15.73 CH341 source, minimal external-module
  Makefile and upstream GPL-2.0 license. The source commit and SHA-256 are locked
  in `sources.json`. No AX SDK is needed to rebuild this module from this checkout.
- `sources.json`: exact official UGREEN archive URL, size and SHA-256, Wi-Fi/BT
  versions and Bluetooth firmware hashes. The original archive supplies Realtek
  source and firmware under its original third-party terms. They are not relicensed
  under the Rust workspace's Apache-2.0 license.

The 43 MB vendor Wi-Fi source tree, original ZIP, firmware blobs and compiled `.ko`
files are generated/fetched into ignored `tmp/`. The Git commit contains the lock
and the full preparation/build/install logic. A fresh clone needs either access
to the pinned official archive or a retained offline copy; it is not a self-contained
copy of that third-party archive. An altered archive is rejected rather than silently
accepting a new vendor release.

```sh
# Mac or AX: offline source preparation, no installation or hardware commands.
python3 scripts/ax-drivers.py prepare --archive /path/to/UGREEN_CM845-75109_V1.1.zip
# Alternative: explicitly download the pinned package.
python3 scripts/ax-drivers.py prepare --download
# CH341 alone has no external download dependency.
python3 scripts/ax-drivers.py prepare --driver ch341 --work-dir tmp/ch341-only
```

Native build/install on AX with matching prepared Linux 5.15.73 headers:

```sh
python3 scripts/ax-drivers.py build
python3 scripts/ax-drivers.py install --dry-run
python3 scripts/ax-drivers.py install
python3 scripts/ax-drivers.py verify
```

`--driver ch341|wifi|bt` selects one component; default is `all`. Build and install
are separate. Installing never unloads a module or resets a USB bus: a loaded driver
with different on-disk artifacts is rejected before any replacement. Stop its users
and perform a planned unload before updating. Backups and the install manifest live
under the selected work directory's `backups/`; a failed install is not auto-rolled-back.
Inspect its command log and restore only the affected files as described in the guide.

`verify` is read-only by default, checks the tested `wlan0`/`hci0` names, and fails if
a requested device/module is absent. `verify --scan` additionally performs Wi-Fi and
30-second Bluetooth discovery after manual radio activation; it does not pair or
connect. It reports empty scan results explicitly and is not a sustained coexistence
test. Logs may contain nearby network/device identifiers and remain outside Git.

All `--work-dir` values must resolve beneath this checkout's `tmp/`. Source
preparation is idempotent for the same lock and refuses edited sources. Native
builds verify the kernel config and record per-module hashes and vermagic. Install
checks those records, backs up existing files, copies the modules/firmware, runs
`depmod`, loads only the requested modules, and preserves network/radio policy.

To package a board deployment, copy `scripts/ax-drivers.py` and this whole directory
into the same relative layout beneath `/root/axeva_fw/`, plus the pinned ZIP under
its `tmp/`. Run preparation on AX there. Keep `ch341/LICENSE` with the source.

Offline tool regression tests:

```sh
python3 -m unittest discover -s scripts/tests -v
```

The maintained tool has also rebuilt all three modules from the locked sources on
AX650N Linux 5.15.73. Fresh build artifacts were not installed during that validation;
see the hardware record for the later Type-C hub disconnect recurrence and its limits.

## AX300 replacement (2026-11-12)

`aic8800/sources.json` pins the separate official AX300 V1.7 package;
`aic8800/70-axeva-ax300.rules` switches only its `a69c:5722` virtual disk to radio mode.
The existing tool above remains scoped to CH341 and Realtek AX900; its `wifi`
selection does not read this AX300 manifest. AX300 build/install automation is
not implemented by that tool. See the [AX300 source and support scope](../../docs/ax650n-linux-drivers.md#ax300)
for the pinned modules, package firmware directory and mode-switch deployment
requirements. This tested adapter has no Bluetooth. Source locks and rules are
installation inputs, not proof that the current USB connection is stable.
