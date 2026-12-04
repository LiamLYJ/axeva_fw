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

The workbench uses `--hold-current <ids> --hold-supervised` for a continuous
calibration hold. The probe captures the targets once. The workbench worker sends
ASCII dots to the probe on stdin while connected. A closed pipe, three seconds without a
heartbeat, a stop signal, or a servo guard failure triggers release with readback.
After `captured.supports_axis_release` and a complete `holding` event, the same
owner may send `R<decimal ID>\n` on stdin (LF terminator). An `axis_released`
event confirms the selected ID's torque-off readback. Other IDs keep their
targets. Each complete scan reports powered joints in `servos` and released joints
in `free_servos` with the original position word and its signed-magnitude count.
With `captured.supports_axis_rehold`, the owner can confirm a hand-adjusted
free joint with `H<decimal ID>\n`. The probe checks the actual device limits and
two fresh torque-off positions, 100 ms apart with at most four counts of travel
in single-turn mode or eight in workbench multi-turn calibration. It preloads the second position and verifies the
goal, torque and feedback before emitting `axis_reheld`. This updates only
that joint's hold target. Changing a target by hand ends tracking of the
previous saved pose and starts a fixed hold of the updated targets.
In single-turn mode, positions outside the device limits
(including signed words) or a moving joint yield `axis_rehold_rejected`; the
joint stays free for manual repositioning. Hardware errors or stop requests
trigger the usual full release.

A final `R` ends the hold. A capable owner can use `F<decimal ID>\n` to
release the last powered joint while retaining passive scans and the option
to confirm a new target. Cleanup disables and verifies each potentially armed ID. If preload stops early,
the probe also reads the untouched axes before confirming whole-body torque off.
Only heartbeat dots renew the lease.

During a fixed 14-axis calibration hold, `captured.supports_live_recall` allows
returning all axes to a saved pose on the same supervisor. The `P` frame carries
14 four-digit hexadecimal position words followed by 14 four-digit hexadecimal
expected offset words in workbench ID order, terminated by LF. Each offset
word is the little-endian register pair. The probe verifies device identity,
mode, limits, offsets, mouth torque and two stable scans. It latches released
axes at their measured positions before interpolation and keeps powered axes
energized. `recall_started` identifies rearmed IDs and echoes the goal words.
Transit uses the same four-count steps, tracking and stop guards as startup
recall. `recall_arrived` echoes the goals after complete arrival feedback,
before the first usable `holding` scan. The workbench startup mode controls
its IMU motion guard. In servo calibration mode the workbench continues sampling
the IMU while the operator moves the body. Stops or servo faults trigger cleanup.

The existing `--hold-ms` mode still accepts 1000 through 60000 milliseconds.

Without the calibration option, recall follows each servo's single-turn device
limits and permits at most 1536 counts of travel per axis from its starting
position. Both modes command at most four counts per feedback round.

Starting the workbench with `--servo-calibration` selects the probe's
`--hold-calibration-multiturn` for current-position hold, single-axis rehold and
pose recall. With torque off and EEPROM locked, the
probe saves each position window, selects the HLS_2 multi-turn window (0/0)
and reads it back. Before preload it compares consecutive unpowered snapshots,
allowing eight counts of movement (about 0.70°). If a joint is settling, it
samples up to five intervals and accepts the latest stable pair. Read failures
abort immediately. Feedback and goal register words use bit 15 for the sign.
The path follows the signed counts captured in the same coordinate system.
For example, −60 to 169 travels 229 counts. When a complete 14-axis scan
confirms all final targets within 32 counts, calibration recall switches to
fixed hold. During calibration transit, a complete scan within 28 counts permits the next four-count step, leaving room inside the 32-count tracking tolerance. This admits the observed 17-count loaded servo residual. It continues checking feedback with the existing 32-count tracking
guard. The three-second progress timeout applies while returning to the pose. On exit the probe restores and
checks each changed window after verifying torque off. A servo power cycle
loses its turn count. Recapture poses after a power cycle before recalling them.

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
For a fixed calibration hold, the workbench uses `--hold-supervised --hold-encoder-review`.
After a healthy runtime sample, an isolated 0x02 in the reply or status register
0x41 starts up to three fresh reads of the same servo, with 50 ms before each.
The first healthy full frame within the hold limits resumes the hold. Three
failed encoder rechecks trigger whole-body release and torque-off readback.
Each new incident gets its own three rechecks. Other faults and communication
errors still trigger release immediately. The target stays fixed and angle
capture waits for fresh stable feedback. A saved-pose transition uses the
finite-cycle review until the target pose settles.
No reset, calibration or fault-clearing write is substituted for valid feedback.
The source of this policy is `encoder_review.rs`; its tests remain in the crate.
