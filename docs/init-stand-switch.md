# Init/stand switching

`scripts/init_stand_switch.py` is the single entry point for the supported,
feet-clear init/stand replay. It loads [two complete poses](../calibration/README.md),
captures current feedback and asks the Rust `servo-probe` to execute the path.
Keep the body securely supported, both feet clear and legs/cables free throughout
motion and release. Replaying these taught poses does not establish balance.

Both saved poses fit the [operating ranges set on 2026-12-02](../calibration/README.md#ax650n-measurements-from-2026-12-01).
For a cycle, check the freshly captured start as well. Each joint interpolates
monotonically between successive waypoints. A range containing all waypoints and
the start therefore contains every commanded position. Actual positions can
differ through tracking error or settling. This raw-count script uses its own
device and tracking checks and does not load `robot-calibration.json`.

## Commands on AX

Deploy the matching scripts, poses and probe binaries first; see
[deployment](bringup.md#probe-deployment). Examples use speed 16.

```sh
# Fresh servo/IMU capture and native path validation; no torque/target writes.
python3 /root/axeva_fw/scripts/init_stand_switch.py --target cycle --speed 16 --check
# One finite outward/return cycle, including a 3-second stand dwell and release.
python3 /root/axeva_fw/scripts/init_stand_switch.py --target cycle --speed 16 --execute
# Optional bounded encoder-status review; finite supported cycle only.
python3 /root/axeva_fw/scripts/init_stand_switch.py --target cycle --speed 16 --encoder-review --execute
# One destination followed by holding until stopped.
python3 /root/axeva_fw/scripts/init_stand_switch.py --target stand --speed 16 --execute
python3 /root/axeva_fw/scripts/init_stand_switch.py --target init --speed 16 --execute
python3 /root/axeva_fw/scripts/init_stand_switch.py --stop
```

An explicit `--check`, `--execute` or `--stop` is required. The default target is
stand; speed defaults to 1, with finite multipliers 1–32 accepted. Smooth motion
is always selected for this supported profile. Increasing speed scales movement
timing. Dwell and protection thresholds do not scale with speed. Motion uses the configured
servo gains. Kp/Kd feedback is available for diagnostics.
`--encoder-review` is optional for finite cycles.

## Data and execution

Python's `Session.capture()` launches read-only servo probes for preflight and
an IMU probe for fresh samples. `outward_points()`, `make_sequence()` and
`make_round_trip()` then calculate the waypoints. Each invocation writes
`tmp/standing/supported-YYYYMMDD-HHMMSS-PID/sequence.json`; it is a generated plan,
not a persistent pose configuration. On AX the default full path is beneath
`/root/axeva_fw/tmp/standing/`.

`probe_command()` passes that file to `servo-probe --pose-sequence`, first for
`--dry-run` validation and, with `--execute`, to one long-lived motion subprocess.
Rust's `cycle.rs` / `smooth.rs` calculate each subsequent command from the plan,
time and feedback. Python does not start a new process for each motion command.

Both poses contain 14 uniformly represented controlled joints. The current
capture contains all 15 physical servos; ID 34 remains read-only. The loader
checks the schema, ID order, encoder register words and matching offsets.
Bit 15 encodes the sign. Planning decodes these words to continuous counts in
−32767..32767 and encodes them again only for register writes. For example,
4111 to 3353 moves 758 counts, and −14 to 278 moves 292 counts.
The generated sequence sets `multiturn: true`. During execution the native
probe selects the HD-1910 volatile 0/0 position window with EEPROM locked,
preloads the measured position, and restores the original window after torque
release. Preparation failures also restore any windows already changed.
`--check` validates this plan and samples devices using reads only.
Both Python and Rust must be deployed together for this sequence field.
Preflight checks identity/baud/mode, torque off, fault zero, valid device position
window, EEPROM lock, supply/temperature, and three stable servo rounds within 4 counts.
IMU capture contains 150 distinct sample counters at a requested 50 Hz.

The start is always fresh feedback. The destination is the selected saved pose;
cycle returns to saved init even when joints relaxed after the preceding release.
Both hips lead together, knees follow and the remaining joints finish the path.
The supported plan retains its 14-segment, 1536-count displacement, 128-count
segment and nominal 75-second validation envelope. Rust supplies continuous
cubic interpolation, a requested 10 ms update tick and an 8-count command cap.
Progress pauses when tracking is unsettled. Actual UART and scheduling latency
can increase elapsed time; it does not authorize ignoring protection failures.

The launcher reads [`config/robotd.json`](../config/robotd.json) at startup and
uses `servo_control.joint_tuning.<servo ID>.settled_error_counts` for each controlled
joint during movement, stand hold and arrival at init. All 14 entries are currently
32 counts (about 2.81 degrees). Pose replay accepts integer tolerances in 1–32 and
rejects missing IDs or values above the configured robotd hard tracking limit.
Changing these JSON entries takes effect on the next invocation without rebuilding.
Python copies the per-ID values into each generated `sequence.json`; Rust validates
complete ID coverage before device writes and records effective limits in validation
and telemetry. Older sequence files without this field retain 16 counts. Custom
per-ID tolerances apply only to the supported pose-pair profile.

Both the tracking tolerance and the hard error limit are currently 32 counts, so
errors through 32 are accepted; an error above 32 triggers the hard stop immediately.
The 300 ms settling wait still applies to any joint configured below the hard limit.
The init/stand script consumes only these tolerance entries from `robotd.json`;
its interpolation speed, step cap, hard limit and IMU guards remain native pose settings.

The other native guards remain: 32-count hard error, 300 ms settling wait,
8-degree gravity deviation, 8–12 m/s² acceleration norm,
and 0.6 rad/s corrected gyro for the supported profile (0.5 for the general
profile). Fault, communication, range, voltage and temperature checks remain.
See [servo diagnostics](servo-tools.md) for the bounded status-2 exception.

`stand`/`init` holds keep torque until a handled stop or fault. A cycle releases
after its returned-pose check. Ctrl+C/`--stop` requests release without a return;
physical relaxation after release is not a commanded return to init.
The software cannot guarantee cleanup after SIGKILL, kernel failure or a lost
power/communication path.

## Ownership, results and development checks

UART ownership, `tmp/standing/stand.lock`, PID/start-token checks, signal handling,
bounded telemetry and independent release reporting are shared with diagnostics.
Each run records `capture.json`, `sequence.json`, `validation.json`, events,
milestones, stderr and `result.json` under `tmp/standing/`.
`standing_reached`, `standing_hold_completed`, `returned_to_init`,
`round_trip_completed` and `torque_off_confirmed` have distinct meanings.
Recovered encoder events remain visible and are not evidence of fault-free hardware.

```sh
python3 -m unittest discover -s tests
cargo test --workspace --locked --offline
cargo fmt --all --check
scripts/build-ax.sh --offline
```

Tests cover complete poses and frame checks, paired trajectories, finite-cycle
results, stop ownership, UART restoration, logging failure and release failures.
