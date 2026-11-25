# Working in axeva_fw

This workspace contains IMU and servo abstractions, deterministic fake devices,
a fake sampling executable, and standalone QMI8658A/HD-1910 probes. Read README.md and docs/bringup.md before changing it.

- Rust packages live in crates/axeva-core and crates/robotd; Cargo commands run from the repository root.
- Build AX binaries with scripts/build-ax.sh; temporary files belong in this repository's tmp/.
- Run cargo test --workspace --locked for core changes and cargo fmt --all --check.
- Keep the 14-joint ordering aligned with the sibling axeva project's MJCF actuator list.
- Taught encoder poses and expected offsets are stored in calibration/. Model-radian
  zero/sign mapping, measured travel limits and the estimated IMU mounting rotation
  for on-board policy control are stored in calibration/robot-calibration.json.
  Model zero counts are estimated from the taught stand pose and the training reference.
  Consult docs/ax650n-hardware.md and docs/servo-pc-bringup.md for verified hardware facts.
  Do not infer servo registers from XL330 defaults or the BAM model's sts3215 identifier.
- Use standard Linux UART/termios, i2c-dev and spidev interfaces for hardware access.
  Do not add AX-specific userspace C libraries, SDK headers or SDK linker paths.
  Standard Rust/Linux/libc interfaces are allowed; the AX SDK is not a build dependency.
- Keep sensor sampling separate from torque activation; starting the process must not move joints.
- Do not restore optional services or ML dependencies until explicitly requested.

- USB driver packaging lives in drivers/ax650n and scripts/ax-drivers.py; keep vendor checksums pinned.
  Run python3 -m unittest discover -s scripts/tests for packaging changes. Never commit tmp/ artifacts or credentials.
