# Servo diagnostics and coordinate maintenance

The HD-1910 protocol is implemented in `crates/axeva-core/src/hd1910.rs`; the executable
is `crates/robotd/src/bin/servo-probe/main.rs`. See [register definitions](servo-protocol.md)
and [AX wiring](ax650n-hardware.md). Default probing is read-only. Model angles
and numeric device ranges are not calibrated mechanical travel limits.

## Read-only inspection

```sh
bin/servo-probe --port /dev/ttyS1 --id 30 --inspect --read-position
python3 scripts/servo-status-audit.py
# Optional low/high/low polling comparison:
python3 scripts/servo-status-audit.py --cadence
```

Run these commands from the AX project root after [deploying the probes](bringup.md#probe-deployment).
The audit fixes the port to `/dev/ttyS1` and binaries to project `bin/`; it also
needs the matching launcher and saved stand configuration. It obtains the same
lock as the pose controller and rejects torque-on or faulted preflight states;
it does not switch torque off itself.

Preflight calls Rust `imu-probe` and `servo-probe`. IMU sampling configures
volatile sensor registers. The subsequent servo trace loop constructs and
receives READ packets directly in Python; no servo register writes are made.
Default phases read all-servo blocks, split knee registers and all-servo status,
nominally 20 seconds each. `--cadence` requests 5/50/5 Hz all-servo polling for
30 seconds per phase. Preflight, serial latency and fault follow-ups add time;
requested rates are not guaranteed achieved rates.

Frame checksums, expected IDs/lengths, echo rejection, UART error counters and
status/fault evidence are retained beneath `tmp/servo-status-audit/`. Raw traffic
is in `frames.jsonl`; normal completion also writes `summary.json`. The saved
stand pose supplies expected coordinate offsets, not motion targets.

## Explicit motion tools

`--nudge-steps`, `--hold-current`, `--pose-cycle`, `--pose-sequence` and `--release`
are separate explicit operations. Use `--dry-run` to parse/validate without
opening the port. Selected IDs, durations, device state and target writes are
checked; cleanup attempts all potentially armed IDs and verifies release.
For normal init/stand use the [unified launcher](init-stand-switch.md).

```sh
bin/servo-probe --dry-run --hold-current 10,11,12,13,14,20,21,22,23,24 --hold-ms 3000
```

Holding preloads measured positions, not assumed 0/2048/model HOME values. A
goal write may itself enable torque on these servos; the controller tracks an
ID as potentially armed before sending it. The firmware's separate modules
retain hold/release and bounded cycle responsibilities. Motion does not write PID gains.

## Coordinates

`--reset-turns` (protocol 0x0A) and the explicit rebase operation (0x0B) are
different torque-off maintenance operations, not automatic repairs inside replay.
They preserve before/after configuration evidence and verify their limited
effects. Rebase changes how counts map to a physical pose and may persist.
After an intentional rebase, translate/reteach both pose configurations and
review their hashes. Never silently wrap live motion commands or reuse old
positions after an unverified offset change. Joint zero/sign and mechanical
limits still require physical calibration.

## Intermittent status 2

Checksum-valid runtime replies have reported status 2 with register 65 also 2.
Software observations do not establish whether the internal cause is magnetic
sensor hardware, supply, communication inside the servo or firmware. A passing
cycle does not prove repair. Default handling stops and attempts verified release.

The explicit finite-cycle `--encoder-review` option freezes progression after
an eligible isolated runtime status 2. It requires previous healthy feedback,
unchanged goal/configuration and the existing environmental and hard tracking
checks. Within 100 ms it obtains two healthy reads separated by 20 ms; each
must be within 16 counts of the held goal and their positions within 4 counts.
Repeated/other faults, read errors or timeout stop the run. At most 3 reviews
are accepted per process; preflight, preload and release faults are not reviewed.
No reset, calibration or fault-clearing write is substituted for valid feedback.
The source of this policy is `encoder_review.rs`; its tests remain in the crate.

Runtime logs are observations of a particular run. Historical diagnostic logs
and rebase records were archived outside the repositories during consolidation.
