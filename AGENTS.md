# Working in rescuer_fw

This workspace contains IMU and servo abstractions, deterministic fake devices,
a fake sampling executable, and standalone QMI8658A/HD-1910 probes. Read README.md and docs/bringup.md before changing it.

- Build AX binaries with scripts/build-ax.sh; temporary files belong in this repository's tmp/.
- Run cargo test --workspace --locked for core changes and cargo fmt --all --check.
- Keep the 14-joint ordering aligned with the sibling rescuer project's MJCF actuator list.
- Physical joint calibration and the IMU mounting rotation are not yet configured.
  Consult docs/ax650n-hardware.md and docs/servo-pc-bringup.md for verified hardware facts.
  Do not infer servo registers from XL330 defaults or the BAM model's sts3215 identifier.
- Use standard Linux UART/termios, i2c-dev and spidev interfaces for hardware access.
  Do not add AX-specific userspace C libraries, SDK headers or SDK linker paths.
  Standard Rust/Linux/libc interfaces are allowed; the AX SDK is not a build dependency.
- Keep sensor sampling separate from torque activation; starting the process must not move joints.
- Do not restore optional services or ML dependencies until explicitly requested.

- USB driver packaging lives in drivers/ax650n and scripts/ax-drivers.py; keep vendor checksums pinned.
  Run python3 -m unittest discover -s scripts/tests for packaging changes. Never commit tmp/ artifacts or credentials.
