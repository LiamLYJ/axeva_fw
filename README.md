# axeva_fw

Axeva AX650N firmware uses standard Linux UART/termios, I²C, and Rust interfaces
without linking AX-specific userspace C libraries. It shares a 14-joint model
contract with the sibling `../axeva` simulation repository.

## Project layout

| Directory | Responsibility |
| --- | --- |
| [`crates/axeva-core/`](crates/axeva-core/) | Shared data types, `Imu` and `ServoBus` interfaces, FakeIo, QMI8658A register handling, and the HD-1910 protocol |
| [`crates/robotd/`](crates/robotd/) | Linux I²C and serial I/O, sampling, standalone probes, and guarded motion |
| [`drivers/ax650n/`](drivers/ax650n/) | Linux USB driver sources, pinned source manifests, and device rules, maintained separately from the Cargo build |
| [`boards/ax650n/`](boards/ax650n/) | Board-specific device tree fragments, including UART1 enablement |
| [`scripts/`](scripts/) | Mac setup, build and deployment, model checks, on-board diagnostics and bench tests, and pose commands |
| [`config/`](config/) | Global and per-joint `robotd` settings, plus the Axeva model contract |
| [`calibration/`](calibration/) | Hardware calibration and taught poses |
| [`docs/`](docs/) | Wiring, installation, protocol, and operation guides |

`robotd` depends on `axeva-core` and calls it in the same process. Rust accesses
installed drivers through Linux device interfaces. The Cargo build excludes the
sources under `drivers/`. Native UART1 uses the system UART controller driver.
CH341 serves the corresponding USB–UART adapter.

The root `Cargo.toml` and `Cargo.lock` manage the workspace and its dependencies.
Run the following commands from the repository root. Build outputs go to `target/`.

## Build and checks

You need an Apple Silicon Mac, Xcode Command Line Tools, `rustup`, and `uv`.
The first build downloads dependencies. Use `--offline` once they are cached.

```sh
scripts/setup-mac.sh
scripts/build-ax.sh
# Rebuild offline once the dependencies are cached: scripts/build-ax.sh --offline
python3 -m unittest discover -s scripts/tests
cargo test --workspace --locked --offline
cargo fmt --all --check
python3 scripts/check-model.py
```

`check-model.py` uses the sibling `../axeva` repository by default. Pass
`--reference-root` to use another location. ARM64 binaries go to
`target/aarch64-unknown-linux-gnu/release/`.

| Program | Purpose |
| --- | --- |
| `robotd` | Offline control with `--fake` and 14-axis hardware control with `--board-control` |
| `imu-probe` | QMI8658A identification, configuration, and sampling on Linux |
| `servo-probe` | HD-1910 serial probing, diagnostics, guarded motion, and position holding |

At the end of the build, [`verify-ax.py`](scripts/verify-ax.py) checks all three
binaries for the AArch64 ELF format, dynamic loader, and GLIBC version requirements
locally. Rust builds are independent of the AX SDK.
[`prepare-ax-uart1.py`](scripts/prepare-ax-uart1.py) prepares DTB images offline
using the matching SDK compiler and signing tools. Flashing and rebooting are
separate operations.

## Board deployment and pose replay

`scripts/deploy-probes.sh root@BOARD_IP` builds and uploads three binaries to
`/root/axeva_fw/tmp/deploy-probes.*` on the board, verifies their hashes, and
prints the staging directory. Installation into `bin/` is a separate step.
The pose commands expect two probes in `/root/axeva_fw/bin/`, matching scripts,
and both calibration JSON files. See the [deployment guide](docs/bringup.md#probe-deployment)
for the copy steps. `scripts/deploy-ax.sh` installs the separate FakeIo systemd service.

Run the preflight on AX to check the pose without writing servo targets or torque.

```sh
python3 /root/axeva_fw/scripts/init_stand_switch.py --target cycle --speed 16 --check
```

[`init_stand_switch.py`](scripts/init_stand_switch.py) is the entry point for
`init`, `stand`, and `cycle`. Python generates the segmented path, and the Rust
child process continuously interpolates, exchanges messages, and checks feedback.
For motion, pass `--execute`, support the body, and keep both feet clear.
Single-target commands hold the pose. A cycle releases torque after returning to
`init`. A stop releases torque at the current pose. Taught-pose replay is
open-loop with respect to balance and excludes mouth servo ID 34.

In the supported retest on 2026-11-20, the full round trip passed at 16× speed.
At 32×, the IMU orientation guard stopped the motion. See the
[operating instructions and test results](docs/init-stand-switch.md) for the
encoder-status review option and what the tests covered.
[`servo-status-audit.py`](scripts/servo-status-audit.py) is a standalone read-only
servo audit for AX. Release servo torque before running it. See the
[diagnostic guide](docs/servo-tools.md#read-only-inspection).

## On-board ONNX bench test

On AX, secure the robot on its support with both feet clear, then run the
20-second motion test.

```sh
bash /root/axeva_fw/scripts/check-onnx-on-board/run-board-control.sh
```

See the [bench setup and log guide](docs/bringup.md#on-board-onnx-bench-test)
for the files to install and how to confirm torque release.

## Documentation

- [Build, deployment, sampling, and services](docs/bringup.md)
- [AX650N wiring and UART1 DTB installation record](docs/ax650n-hardware.md)
- [USB serial, Wi-Fi and Bluetooth installation and rollback](docs/ax650n-linux-drivers.md)
- [Single-servo wiring on Mac](docs/servo-pc-bringup.md)
- [Init/stand operation and safeguards](docs/init-stand-switch.md)
- [Pose file format](calibration/README.md)
- [Servo protocol](docs/servo-protocol.md) and [diagnostics and coordinate maintenance](docs/servo-tools.md)
