# HD-1910 protocol and constants

`crates/axeva-core/src/hd1910.rs` defines the servo protocol. The `main`, `hold`,
`rebase`, `cycle`, and `encoder_review` modules in
`crates/robotd/src/bin/servo-probe/` share those definitions.

Rust uses typed `const` declarations for addresses and fixed values commonly
defined with `#define` in C. The compiler resolves these names directly.

## Definition reference

| Namespace | Contents | Examples |
| --- | --- | --- |
| `reg` | Absolute servo register addresses | `TORQUE_ENABLE`, `GOAL_POSITION`, `PRESENT_POSITION` |
| `instruction` | Protocol opcodes | `READ`, `WRITE`, `REBASE_CURRENT_TO_CENTER` |
| `torque` / `lock` / `status` | Status values | `DISABLED`, `LOCKED`, `MAGNETIC_ENCODER_ERROR` |
| `position` | Encoder range and sign bit | `MIN`, `CENTER`, `MAX`, `COUNTS_PER_TURN` |
| `verified` | Firmware identity and baseline PID values required by the verified diagnostic path | `IDENTITY`, `BASELINE_PID` |
| `config` | Field ranges and read boundaries for configuration snapshots | `IDENTITY`, `POSITION_OFFSET`, `LOCK_INDEX` |
| `feedback` | Field offsets within a contiguous feedback packet | `POSITION`, `FAULT`, `PHASE_CURRENT` |

`hd1910` also builds requests, computes checksums, filters response frames,
and decodes signed values. `servo-probe/main.rs` handles serial I/O and timeouts.
The motion, torque release, and fault review routines each live in their own
modules. The probe uses its own transport outside `ServoBus`.

## Addresses and array indices

- `reg::*` values are absolute addresses sent to the servo. For example, the torque register is `0x28`.
- A configuration snapshot reads addresses `0..39` and appends the lock byte from `0x37`. `config::LOCK_INDEX` refers to array index 40 within that snapshot.
- A contiguous feedback read starts at `feedback::START` and reads `feedback::BYTES` bytes. Each field index is its absolute address minus the feedback start address. The current position, for example, is at index 16.
- Two-byte values are little-endian. Signed feedback uses sign-magnitude encoding. Calibrate joint zeros and mechanical limits separately.

This example checks the torque register before rebasing the encoder.

```rust
use axeva_core::hd1910::{reg, torque};

if hold::bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
    return Err("coordinate rebase requires torque already off".into());
}
```

## Behavior and verification

The shared constants preserve the existing register coverage, packets, log
fields, I/O order, calibration rules, gains, and production protection thresholds.
The `verified` identity applies to the tested HD-1910 3.46 path. Read-only probe
ranges retain their `candidate_*` labels. Write permissions depend on the
validated operation. Motion timing, tracking tolerance, and IMU guards live in
the control modules.

Tests use independent raw byte sequences, register indices, and expected packets
so a wrong implementation constant can still cause a failure. Preflight tests
corrupt the firmware identity, ID, baud rate, limits, mode, and lock state one
byte at a time, and verify rejection before a calibration command is sent.

Run the following checks offline.

```sh
cargo fmt --all --check
cargo test --workspace --locked --offline
cargo build -p robotd --bin servo-probe --locked --offline
scripts/build-ax.sh --offline
```

These checks validate the code and build outputs without connecting to servos or moving hardware.
