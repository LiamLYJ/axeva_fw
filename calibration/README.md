# Taught init and stand

The pose controller reads `init.json` and `stand.json`. Both use the
same version-1 schema: `name`, `units: encoder_counts`, `joints` (ID, `position_raw`,
two-byte `offset_bytes`), `excluded_servos` and `acceleration_reference_m_s2`.
Joint order is 10–14, 20–24, 30–33. ID 34 is inspected but never commanded by the
pose controller. IDs 30/31 are ordinary members of each complete pose.

The configurations preserve the previously taught whole-body targets with the
final neck values composed into them. They are approximate taught poses, not
mechanical endpoints, model joint zeros or proof of independent balance.
Offsets are checked against live registers before motion; counts alone cannot
identify the same physical pose after a rebase or a changed mechanical mounting.

The loader pins both file hashes in `scripts/init_stand_switch.py`; no sidecar
SHA files are required. Intentional edits must update the reviewed hash and pose
tests together. Runtime logs record the hashes. The two poses must agree on all
offsets, including the inspected mouth servo.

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

`sign_reference` records the direction-test captures in
[`evidence/joint-signs/`](evidence/joint-signs/). The right ankle's
[before capture](evidence/joint-signs/right-ankle-before-toe-up.jsonl) is the
full read-only policy trace used to recover its baseline position. These
recordings support offline verification. Board control reads the calibration
values from `robot-calibration.json` at runtime.

Other historical captures, rebase transactions and per-trial validation files are
archived outside the repositories. They are not runtime or unit-test dependencies.
See [the controller guide](../docs/init-stand-switch.md) for commands and scope.
