# Taught init and stand

Only `init.json` and `stand.json` are runtime pose configurations. Both use the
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

Historical captures, rebase transactions and per-trial validation files are
archived outside the repositories. They are not runtime or unit-test dependencies.
See [the controller guide](../docs/init-stand-switch.md) for commands and scope.
