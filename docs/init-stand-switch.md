# Init/stand switching

`scripts/init_stand_switch.py` is the single entry point for the supported,
feet-clear init/stand replay. It loads [two complete poses](../calibration/README.md),
captures current feedback and asks the Rust `servo-probe` to execute the path.
Keep the body securely supported, both feet clear and legs/cables free throughout
motion and release. Replaying these taught poses does not establish balance.

## Commands on AX

Deploy the matching scripts, poses and probe binaries first; see
[deployment](bringup.md#probe-deployment). Examples use speed 16 from the latest
supported fixture retest; the program default remains 1.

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
timing, not the dwell or protection thresholds. The previously measured 32x
supported trials took about 3.6 s outward and 3.9 s back; that is historical
measurement, not a timing guarantee for a new run.

Runtime Kp experiments and their `--hip-kp` / native `--*-kp` options have been
removed. Motion uses the servo's existing gains; speed and interpolation do not
write PID registers. Kp/Kd feedback remains available for diagnostics.
`--encoder-review` remains off by default and unavailable during indefinite holds.

Board retest on 2026-11-20 after removing gain experiments: a complete supported
cycle passed at `--speed 16 --encoder-review`, including the 3-second stand
hold, return to init and independently verified release of all 15 servos.
Encoder review was enabled but observed/recovered zero events. At `--speed 32`, the IMU
direction guard stopped the outward path at 8.71° versus the unchanged 8° limit.
For this fixture use 16 while investigating the transient; the previous 32x
results do not establish that every subsequent run will pass. Kp/Kd remained
32/40 and neither trial changed gains or saved poses.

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
checks schema, pinned file hashes, ID order, numeric values and matching offsets.
Preflight checks identity/baud/mode, torque off, fault zero, device position
window, supply/temperature, and three stable servo rounds within 4 counts.
IMU capture contains 150 distinct sample counters at a requested 50 Hz.

The start is always fresh feedback. The destination is the selected saved pose;
cycle returns to saved init even when joints relaxed after the preceding release.
Both hips lead together, knees follow and the remaining joints finish the path.
The supported plan retains its 14-segment, 1536-count displacement, 128-count
segment and nominal 75-second validation envelope. Rust supplies continuous
cubic interpolation, a requested 10 ms update tick and an 8-count command cap.
Progress pauses when tracking is unsettled. Actual UART and scheduling latency
can increase elapsed time; it does not authorize ignoring protection failures.

The native guards are unchanged: 16-count settled tolerance, 32-count hard error,
300 ms settling wait, 8-degree gravity deviation, 8–12 m/s² acceleration norm,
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
The obsolete `runtime_gain_restored` and `gain_restore_error` result fields have
been removed with the gain experiments; motion/release error reporting remains.

```sh
python3 -m unittest discover -s scripts/tests
cargo test --workspace --locked --offline
cargo fmt --all --check
scripts/build-ax.sh --offline
```

Tests cover complete poses and frame checks, paired trajectories, finite-cycle
results, stop ownership, UART restoration, logging failure and release failures.
Historical experiment JSONs are not required to run them.
