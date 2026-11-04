# Working in rescuer_fw

This workspace currently contains only IMU and servo abstractions, deterministic fake devices,
and a sampling executable. Read README.md and docs/bringup.md before changing it.

- Build AX binaries with scripts/build-ax.sh; temporary files belong in this repository's tmp/.
- Run cargo test --workspace --locked for core changes and cargo fmt --all --check.
- Keep the 14-joint ordering aligned with the sibling rescuer project's MJCF actuator list.
- HD-1910 serial IDs, calibration, registers and the physical IMU are not yet configured.
  Do not infer them from XL330 defaults or the BAM model's sts3215 identifier.
- Use standard Linux UART/termios, i2c-dev and spidev interfaces for hardware access.
  Do not add AX-specific userspace C libraries, SDK headers or SDK linker paths.
  Standard Rust/Linux/libc interfaces are allowed; the AX SDK is not a build dependency.
- Keep sensor sampling separate from torque activation; starting the process must not move joints.
- Do not restore optional services or ML dependencies until explicitly requested.
