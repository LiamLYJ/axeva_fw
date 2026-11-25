# Mac to a single HD-1910-C001 via XGO-Duck V1.1

## Wiring and hardware requirements

- The WCH USB–UART adapter appeared on the Mac as `/dev/cu.wchusbserial1310`. Check the device name before each use.
- Connect adapter TX to expansion board H4-2 (`TX0`), adapter RX to H4-1 (`RX0`), and connect the grounds. Keep the adapter's TX and RX separate. The expansion board handles transmit and receive switching for the single-wire servo bus.
- When connecting a servo for the first time, verify its ID with a read-only command. Power off before rewiring and check that the servo can move freely before testing motion.
- The recorded test used an 8.4 V servo supply, 3.3 V UART, 1,000,000 baud, and 8N1. Replace example ID `1` with the actual ID.

## Commands

Run these commands from the repository root.

```sh
cargo run --locked -p robotd --bin servo-probe -- --dry-run --inspect --id 1
cargo run --locked -p robotd --bin servo-probe -- \
  --port /dev/cu.wchusbserial1310 --id 1 --timeout-ms 300 --read-position --inspect
# The next command moves the servo. Use it only when a small movement is needed.
cargo run --locked -p robotd --bin servo-probe -- \
  --port /dev/cu.wchusbserial1310 --id 1 --timeout-ms 300 --nudge-steps 8
```

The default operation and `--inspect` are read-only. `--dry-run` skips opening
the serial port. Pass `--nudge-steps N` explicitly with a value from 1 to 50.
The probe first reads mode, torque, limits, faults, voltage, temperature, and
position twice to verify stability. With torque off, it preloads the current
position as the target. It reads back the target, enables torque, moves `N`
counts toward 2048, and polls the position. It then disables torque and reads
back the torque state. It writes only the two target-position bytes at `0x2A`
to preserve the servo's target-current and speed fields. Normal process cleanup
also attempts to disable torque. A power loss or forced process termination
can interrupt that cleanup.

This page covers single-servo diagnostics on a PC. The same `servo-probe` also
supports guarded multi-joint motion on AX. `robotd --fake` uses simulated servos,
so starting that service causes no physical motion. Saved encoder poses and
joint coordinate rebasing are separate from model zero, direction, and travel
calibration. Use the mechanism's verified limits to constrain motion.


## Connecting the full robot

The current groups are P1 (IDs 10–14), P2 (20–24), and P3 (30–34). All three
ports share a bus. Assign IDs with one unassigned servo connected at a time.
When adding servos incrementally, verify each readback before continuing.
IDs 30 and 31 are the neck joints. Mouth servo ID 34 is excluded from whole-body
motion. For full pose replay on AX, use the [pose command](init-stand-switch.md).
