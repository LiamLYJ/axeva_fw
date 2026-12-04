# AX IMU + HD-1910 bring-up

The [AX650N driver guide](ax650n-linux-drivers.md) covers USB serial, Wi-Fi, and
Bluetooth installation, including sources, kernel compatibility, and verification.
This guide covers building and running the Rust programs.

## Workspace

The root `Cargo.toml` manages two packages under `crates/`. `axeva-core` provides
a library. `robotd` provides a platform transport library and the `robotd`,
`imu-probe`, and `servo-probe` binaries. Library calls run in the same process.
The `robotd --fake` mode reads FakeIo through `RobotIo`. `Devices<I, S>` combines
independent `Imu` and `ServoBus` implementations, so they can use separate
transports. Sampling performs reads only. The write interface checks that
values are finite and within joint limits before handing them to the servo backend.

The model uses 14 HD-1910 joints in MJCF actuator order from the sibling
`axeva` repository. It excludes the mouth joint. Check the exported policy's
tensor order against that model before use. `HOME_POSITION` and the joint
limits are simulation references. The hardware requires its own joint-zero,
direction, and travel calibration. `1910_m6.json` contains BAM dynamics
parameters. Use the hardware protocol to choose a driver, since the
`sts3215` label in that file describes the dynamics model.

## Cross-compiling from Mac to AX

An SSH check on 2026-11-02 confirmed Ubuntu 22.04.5, aarch64, and glibc 2.35 on
the board. The firmware uses standard Linux device interfaces. Zig provides the
GNU link environment for the cross-build. Firmware builds are independent of
AX userspace libraries, SDK headers and linker paths, and SDK kernel and rootfs
builds. The earlier inspection of the SDK's Ubuntu image served only to check
system compatibility.

The Rust drivers implement the protocols over standard Linux device interfaces.

- HD-1910 uses `termios` to configure the UART and exchanges servo protocol packets through `/dev/tty*`.
- QMI8658A uses the i2c-dev interface at `/dev/i2c-0` and defaults to address `0x6a`. The current IMU transport uses I²C.

The kernel, device tree, and pin configuration must expose the required device
nodes. The Rust standard library and driver crates use standard system calls,
`ioctl`, and `libc`. The board acts as a standard Linux ARM64 runtime.

You need an Apple Silicon Mac, Xcode Command Line Tools, `rustup`, and `uv`.

```sh
scripts/setup-mac.sh
scripts/build-ax.sh
# Rebuild offline once the dependencies are cached.
scripts/build-ax.sh --offline
```

`rust-toolchain.toml` and `scripts/requirements-build.txt` pin the tools.
Zig and cargo-zigbuild live under `.tools/ax-build/`. Temporary files and caches
go under `tmp/`. `build-ax.sh` checks for Linux ARM64 ELF binaries, the expected
dynamic loader, and glibc requirements of 2.35 or earlier. At the end of the build,
`scripts/verify-ax.py` lists shared-library dependencies and checks AArch64,
`/lib/ld-linux-aarch64.so.1`, and the GLIBC version ceiling. This check covers
ELF metadata. Board runtime libraries and hardware require separate verification.

The `robotd`, `imu-probe`, and `servo-probe` binaries all go to
`target/aarch64-unknown-linux-gnu/release/`.

<a id="probe-deployment"></a>

## Deploying the standalone probes and pose commands

Copy the repository layout to `/root/axeva_fw/` on the board. Keep the scripts
and `calibration/` from the same version, and deploy `config/robotd.json` for
the pose replay tracking tolerance. By default, `init_stand_switch.py` uses
`servo-probe` and `imu-probe` from `bin/`. `servo-status-audit.py` uses that
location as well. Stop pose control and verify that servo torque is off before updating.

Run this command from the repository root on the Mac.

```sh
scripts/deploy-probes.sh root@BOARD_IP
```

This script uploads three binaries and `SHA256SUMS` to a new staging directory
under `/root/axeva_fw/tmp/deploy-probes.*`, verifies the files, and prints the path.
It leaves startup and installation into `bin/` to the operator. On AX, replace
`REPLACE_WITH_PRINTED_NAME` with the printed directory name and run the following.

```sh
cd /root/axeva_fw
probe_stage=/root/axeva_fw/tmp/deploy-probes.REPLACE_WITH_PRINTED_NAME
(cd "$probe_stage" && sha256sum -c SHA256SUMS)
mkdir -p bin
install -m0755 "$probe_stage/servo-probe" "$probe_stage/imu-probe" bin/
python3 scripts/init_stand_switch.py --target cycle --speed 16 --check
```

This is a preflight check. IMU sampling configures volatile sampling registers,
and the servo operation is read-only. See the [init/stand guide](init-stand-switch.md)
for replay and hold commands. Use `init_stand_switch.py --binary-dir <directory>`
to use the two probes from a staging directory. The script still reads calibration
files from the standard location.


## Running on the board

```sh
cd /root/axeva_fw
./bin/robotd --fake --ticks 100 --print-every 50
```

Each JSON record contains the tick, elapsed time, 14 joint positions, and IMU
readings. FakeIo supplies zero angular velocity, acceleration `[0, 0, 9.81]` m/s²,
and quaternion `[1, 0, 0, 0]` as fixed test data. Unmeasured velocity and current
appear as `null`. `--hz` defaults to 50 and accepts 1–1000. Omit `--ticks` to
sample continuously. Sampling uses standard Linux scheduling, and slow stdout
can shift the timing.

### Offline ONNX control loop

Run from the repository root with an Axeva biped policy and a CPU ONNX Runtime
1.23.x shared library built for the same architecture.

```sh
mkdir -p tmp
./target/debug/robotd --fake --onnx path/to/axeva.onnx \
  --ort-library path/to/libonnxruntime.dylib --command-socket tmp/robotd.sock
# On AX, use the corresponding ARM64 robotd and libonnxruntime.so.
```

The ONNX input width selects the JSON command format. Both policies output
`actions[1,14]`.

| ONNX input | Socket command | Task |
| --- | --- | --- |
| `obs[1,49]` | `{"val":1}` | Init and stand transitions. `-1` requests init, `0` holds the current endpoint, and `1` requests stand. |
| `obs[1,51]` | `{"vx":0.1,"vy":0,"wz":0}` | Body-frame velocity in m/s and yaw rate in rad/s. |

Send the command from the same directory in another terminal. For example,
use this command with the 49-input model.

```sh
python3 -c 'import socket; s=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM); s.sendto(b"{\"val\":1}", "tmp/robotd.sock")'
```

Refresh valid commands at intervals shorter than 500 ms by default. The
velocity limits are ±0.3 m/s, ±0.2 m/s, and ±0.5 rad/s. The command is zero on
startup and after a timeout. Every 20 ms, the loop reads FakeIo, runs inference,
and writes the joint angle targets back to FakeIo. The `control` object reports
the command, actions, targets, and timing. Use `--ticks N --print-every 1` to reproduce
individual ticks. After a forced stop, use a different socket filename when restarting.

FakeIo supplies simulated model angles and body-frame IMU values directly.

### 14-axis hardware control

Run from the firmware directory on AX with a calibration measured on the robot
and exclusive access to the servo UART.
For the first test, support the body and provide clearance throughout the joint
travel. `--board-control` requires a valid ONNX policy and a command socket.
On receipt of the first valid nonzero command, it validates a policy
output, reads and preloads the current positions, enables torque, and then
sends all 14 position targets on each tick.

By default, `robotd` reads the HD-1910 servos on `/dev/ttyS1` and samples the
QMI8658A on `/dev/i2c-0`. Start with the servos healthy and torque off. Keep
the robot still during the startup IMU check. The calibrated sensor-frame gyro
bias takes precedence over the startup mean. The ready event reports its source.

    mkdir -p tmp
    ./bin/robotd --board-control \
      --config config/robotd.json \
      --onnx policy.onnx --ort-library /path/to/libonnxruntime.so.1.23.2 \
      --calibration /path/to/measured-calibration.json \
      --command-socket tmp/robotd.sock --ticks 1000

For a real-board calibration check with torque off, stop other UART and IMU
readers and use a fresh private socket directory. This example runs 1,000
inferences with the installed calibration selected by `config/robotd.json`.
Run from `/root/axeva_fw` on the AX board. The shell leaves the socket without
a command sender.

```sh
mkdir -p tmp/standing
run_dir=$(mktemp -d tmp/calibration-check.XXXXXX)
flock -n tmp/standing/stand.lock ./bin/robotd --board-control \
  --config config/robotd.json --onnx policy.onnx \
  --ort-library "$PWD/lib/libonnxruntime.so.1.23.2" \
  --command-socket "$run_dir/command.sock" --ticks 1000 --print-every 1 \
  >"$run_dir/samples.jsonl" 2>"$run_dir/events.log"
```

`board_control_ready` reports the verified offset count and gyro-bias source.
A passive run has `control.command_stale=true` and `control.write_us=null` on
every tick. Readback can report a valid position outside the configured travel;
arming additionally checks each starting position against its usable interval.
When a complete torque-off frame reports only magnetic encoder status 0x02,
the controller re-reads the same ID at 20 ms intervals. It requires two consecutive
healthy frames within four rechecks and 100 ms. Only the last clean position is used.
The event log records the original reply and each recheck (attempt zero is the
original frame), including wire status, fault register and torque. Incomplete
or mixed-error feedback, a transport error, an expired review, or a second
incident within one second stops the run. Powered feedback and arming retain
their strict checks.

The socket uses the JSON format above. Refresh valid commands within 500 ms
during control. `--ticks` is optional. On a command timeout, servo I/O failure,
tracking error, IMU guard trip, or stop signal, the controller requests torque
release and reads back the torque state. If a bus fault prevents confirmation,
the program reports the affected servo IDs.

The calibration must set `status` to `calibrated` and
`joint_zero_reference.signs_measured` to `true`, use the `operator_zero_at_A`
method, and provide configured
`safe_range_rad` and `offset_bytes` for all 14 axes. The controller verifies
the servo offset registers and checks feedback against configured travel limits.
It clamps policy targets to the intersection of the simulated range,
configured operating range, and optional `policy_goal_range_rad`, then approaches them
in steps. ID 22 accepts feedback at 923–3400 counts and policy goals at
1324–3400 counts before the command margin. `servo_control.joint_tuning` in
`config/robotd.json` provides `max_goal_step_counts` and `settled_error_counts`
for each calibrated servo ID. ID 30 uses 1 and 20, respectively. The other axes use
4 and 16. Each axis uses its own step limit. Its settled-error tolerance must
be smaller than `servo_control.hard_tracking_error_counts`. The configured travel
must map to a continuous encoder interval within 0–4095.

`config/robotd.json` sets the loop rate, logging interval, command limits, serial
and IMU parameters, and control guards. Board control reads these settings.
Pass `--config` to select a different file. Existing CLI options take precedence
for the values they set. The build generates model constants from the joint order,
reference angles, and simulation limits in `config/axeva-model.json`.

### On-board ONNX bench test

The test uses these files under `/root/axeva_fw` on the board.

- The matching ARM64 binary at `bin/robotd`. Install the verified
  `"$probe_stage/robotd"` into `bin/` alongside the probes. See
  [probe deployment](#probe-deployment).
- A policy trained with the second-A joint axes and HOME as `policy.onnx`, with input `obs[1,51]` and output
  `actions[1,14]`. Supply it separately because Git ignores `*.onnx` files.
- The matching [runtime config](../config/robotd.json), the robot's
  [measured calibration](../calibration/robot-calibration.json), and both files
  from [`scripts/check-onnx-on-board/`](../scripts/check-onnx-on-board/).
- The ARM64 CPU ONNX Runtime shared library. The board's tested layout uses
  `lib/libonnxruntime.so.1.23.2` with `bin/libonnxruntime.so` linked to it.

The launcher passes a library path when `run.ort_library` is set in
[`board-control-bench.json`](../scripts/check-onnx-on-board/board-control-bench.json).
Otherwise, `robotd` checks `ORT_DYLIB_PATH` and then the
`policy.ort_library_linux` setting in the runtime config.

Support the robot with both feet clear and leave room for the joints and
wire harness to move. Give the test exclusive access to the servo UART. Run
the launcher in the foreground on AX.

```sh
bash /root/axeva_fw/scripts/check-onnx-on-board/run-board-control.sh
```

The launcher sends `{"vx": 0.05, "vy": 0.0, "wz": 0.0}` over a per-run Unix
datagram socket with a default refresh interval of 75 ms. It sets the neck ID 30 policy minimum to −22.5° (1901 counts)
in the second-A frame and starts the 20-second timer after the first complete
14-axis write. The default startup timeout is 8 seconds. Pass a bench JSON
path as the first argument to select a different test configuration. Relative
paths resolve from the firmware directory.

Press Ctrl-C to request an early stop. The launcher reports an incomplete
trial or a controller error with a nonzero exit code. By default, each run
writes files with a `manual-<timestamp>` prefix under `tmp/board-control/`.

- `.jsonl` contains one JSON record per logged tick. A non-null
  `control.write_us` marks a completed target write to all 14 axes.
- `.err` contains startup and error diagnostics. Read it first if the JSONL
  file is empty. After an armed run, look for `board_control_released` with
  `torque_off_confirmed: true`.
- `.calibration.json` is the effective calibration for the run, including the
  bench target cap.

### systemd service

`crates/robotd/systemd/robotd.service` starts the sampling loop with `--fake`
at boot. Use the [bench launcher](#on-board-onnx-bench-test) to run the supported
motion test.

To build and deploy from Mac over SSH as root, replace `BOARD_IP` with the
board's actual address.

```sh
scripts/deploy-ax.sh root@BOARD_IP
```

For a manual deployment, run `scripts/build-ax.sh`, then copy
`target/aarch64-unknown-linux-gnu/release/robotd` and
`crates/robotd/systemd/robotd.service` to the board. Run
`scripts/install-service.sh <binary> <unit>` as root. The script installs
`/usr/local/bin/robotd` and `/etc/systemd/system/robotd.service` and runs
`systemctl enable --now robotd.service` to start the service and enable it
at boot. Use these commands for routine administration.

```sh
systemctl status robotd        # Check the service status
systemctl restart robotd       # Restart after reinstalling the binary
journalctl -u robotd -f        # Follow JSON samples, flushed per record
```

The service runs as root to allow access to hardware serial, I²C, and SPI
devices. Use a dedicated account with the required permissions once the device
requirements are known.

## Development checks

```sh
cargo fmt --all --check
cargo test --workspace --locked
python3 scripts/check-model.py
```

Rust unit tests check the math and interfaces on the development machine
without connecting to hardware. Use the AX cross-build script for deployment
binaries. `check-model.py` compares the sibling Axeva XML and Python constants
with the firmware model without loading MuJoCo or training dependencies. Pass
`--reference-root <path>` to select the simulation repository.
`docs/model-source.json` records the model's import provenance. The script
selects the source files independently of it. Reported historical hardware
fields describe the import rather than current device availability.

## Hardware interfaces and model boundaries

The standalone `imu-probe` has read the QMI8658A over Linux I²C on AX.
`servo-probe` has read 15 HD-1910 servos over USB–UART and level-shifted native
UART1, and replayed taught poses with the robot supported. The standalone
probes handle their own hardware transport and conversions. `robotd --fake`
uses FakeIo.

`calibration/init.json` and `stand.json` store encoder counts and expected
offsets. Some joints have had their encoder coordinates rebased. Mapping those
counts to model radians requires separate zero and direction calibration, and
mechanical limits require separate measurements. Standalone IMU readings are
reported in sensor axes. Board control uses the mounting rotation and fused
gravity estimate. See the
[AX650N guide](ax650n-hardware.md) for wiring and historical verification, and
the [init/stand guide](init-stand-switch.md) for supported replay and its limits.
