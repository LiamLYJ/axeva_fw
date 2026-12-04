# Taught init and stand

The pose controller reads `init.json` and `stand.json`. Both use the
same version-1 schema: `name`, `units: encoder_counts`, `joints` (ID, `position_raw`,
two-byte `offset_bytes`), `excluded_servos` and `acceleration_reference_m_s2`.
`position_raw` stores the unsigned 16-bit register word. Bit 15 is the sign
and bits 0–14 hold the magnitude. A saved −14 count position uses 32782.
Init/stand replay interpolates decoded continuous counts across zero and 4095.
The saved targets and offset registers must refer to the same encoder branch.
Joint order is 10–14, 20–24, 30–33. ID 34 is inspected but never commanded by the
pose controller. IDs 30/31 are ordinary members of each complete pose.

The configurations preserve the previously taught whole-body targets with the
final neck values composed into them. They are approximate taught poses, not
mechanical endpoints, model joint zeros or proof of independent balance.
Offsets are checked against live registers before motion; counts alone cannot
identify the same physical pose after a rebase or a changed mechanical mounting.

The loader reads both pose files at startup and validates their joint IDs and
encoder counts. The two poses must agree on all offsets, including the
inspected mouth servo.

Saved acceleration vectors retain teaching context only. The supported replay
continues to use a fresh 150-sample IMU mean and gyro bias on every invocation;
it does not treat an archived observation as current feedback. Fresh servo
samples, torque, faults, voltage and temperature are recorded beneath `tmp/`,
not as configuration fields claiming that the robot is healthy today.

## Policy control

[`robot-calibration.json`](robot-calibration.json) contains the measured joint
mapping and IMU calibration. Each joint's command step and tracking tolerance
are listed by servo ID under `servo_control.joint_tuning` in
[`config/robotd.json`](../config/robotd.json). Board control requires an entry
for every calibrated servo ID. The shared hard tracking-error limit is in the
same runtime file.

[`board-control-bench.json`](../scripts/check-onnx-on-board/board-control-bench.json)
contains the trial settings and the temporary neck policy target cap used by the
bench runner. See the [bench guide](../docs/bringup.md#on-board-onnx-bench-test)
for the launch command and per-run calibration snapshot.

The [upright](evidence/imu-body-upright.jsonl) and
[forward-tilted](evidence/imu-body-forward.jsonl) IMU captures document the
estimate of the IMU mounting rotation. `robot-calibration.json` records their
repository-relative paths.

### AX650N measurements from 2026-12-01

The workbench measured all 14 joint endpoints on device `ax650n-qmi8658a`.
The source files live under `calibration/ax650n-qmi8658a/` in the
`axeva_tool` repository. The firmware JSON records the workbench session ID.
Each joint's `workbench.single_turn_counts` gives the A, B and C display counts
in 0–4095. For init and stand the recorded `position_raw` values already fit this
interval. A display count is the nonnegative remainder of the signed count modulo
4096. The `workbench` object also records the source sign and signed A/B/C counts. ID 33 uses the revised
five-read measurements at A=1091, B=1235 and C=930.

The workbench angle is `workbench.sign * (count - a_count) * 2π / 4096`.
The workbench angle is also the MuJoCo and policy angle. Read signed feedback
relative to the second A on its continuous encoder branch. ID 12 uses 4112
and ID 13 uses 4154 as zero. Position writes still use counts 0–4095. The operating bounds in `safe_range_rad` use this model mapping.
Their starting point is the measured B/C interval intersected with 0–4095.
On 2026-12-02 the operator extended one end of each interval below to include
the taught poses. The original signed B/C measurements remain under `workbench`.

| ID | Operating range (counts) | Operator-set end |
| --- | --- | --- |
| 12 | 1800–4095 | lower |
| 13 | 2000–4095 | lower |
| 22 | 923–3400 | upper |
| 23 | 210–2500 | upper |
| 30 | 1500–2563 | lower |

All 14 targets in both taught poses fit these ranges. Board control checks
starting feedback and applies the MJCF and policy goal limits to commands.
ID 22 permits policy goals from 1324 to 3400 counts before the command margin.
The raw-count replay independently checks the servo registers and generates monotone trajectories through its
waypoints. Its feedback guards use the device limits and tracking tolerance.

The IMU now uses the measured sensor-frame gyro bias and six-face
accelerometer scale and offset (`A × acceleration + offset`). The new mounting
estimate had a 10.17° gravity direction error on independent verification.
The firmware continues to use the earlier upright/forward mounting estimate
identified in `imu.mount_reference`.

See [the controller guide](../docs/init-stand-switch.md) for commands and scope.
