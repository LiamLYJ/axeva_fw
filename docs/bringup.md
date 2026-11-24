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
and `calibration/` from the same version. By default, `init_stand_switch.py` uses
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
./robotd --fake --ticks 100 --print-every 50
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

Send a velocity command from the same directory in another terminal.

```sh
python3 -c 'import socket; s=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM); s.sendto(b"{\"vx\":0.1,\"vy\":0,\"wz\":0}", "tmp/robotd.sock")'
```

Refresh motion commands at intervals shorter than 500 ms. Commands use
body-frame velocities with limits of ±0.3 m/s, ±0.2 m/s, and ±0.5 rad/s,
respectively. The command is zero on startup and after a timeout. Every 20 ms,
the loop reads FakeIo, computes `actions[1,14]` from `obs[1,51]`, and writes the
joint angle targets back to FakeIo. The `control` object reports the command,
actions, targets, and timing. Use `--ticks N --print-every 1` to reproduce
individual ticks. After a forced stop, use a different socket filename when restarting.

FakeIo supplies simulated model angles and body-frame IMU values directly.

### Read-only hardware sensor and ONNX testing

Run from the firmware directory on AX. Check that the UART is free and servo
torque is off. Keep the robot still until IMU startup sampling finishes.

```sh
mkdir -p tmp/standing
flock -n tmp/standing/stand.lock ./bin/robotd --board-shadow \
  --onnx policy.onnx --ort-library /path/to/libonnxruntime.so.1.23.2 \
  --calibration calibration/robot-calibration.json --ticks 150 --print-every 1
```

By default, `robotd` reads the HD-1910 servos on `/dev/ttyS1` and samples the
QMI8658A on `/dev/i2c-0`. It sends only READ requests to the servos. It configures
the QMI8658A's volatile sampling registers and measures the stationary gyro bias
on startup. Actions appear in `control.actions`, and `control.write_us` is `null`.
An uncalibrated JSON file suffices to check sampling and inference. Verify the
physical angle mapping and IMU mounting orientation before using them for control.
The default behavior is to stop on a fault. For read-only diagnostics, add
`--skip-encoder-fault-samples` to log a tick with servo encoder status `0x02` as
a dropped sample and wait for the next complete set of readings.

### 14-axis hardware control

Run from the firmware directory on AX with a calibration measured on the robot.
For the first test, support the body and provide clearance throughout the joint
travel. `--board-control` requires a valid ONNX policy and a command socket.
On receipt of the first valid nonzero velocity command, it validates a policy
output, reads and preloads the current positions, enables torque, and then
sends all 14 position targets on each tick.

    mkdir -p tmp/standing
    flock -n tmp/standing/stand.lock ./bin/robotd --board-control \
      --config config/robotd.json \
      --onnx policy.onnx --ort-library /path/to/libonnxruntime.so.1.23.2 \
      --calibration /path/to/measured-calibration.json \
      --command-socket tmp/robotd.sock --ticks 1000

The socket uses the JSON format above. Refresh valid commands within 500 ms
during control. `--ticks` is optional. On a command timeout, servo I/O failure,
tracking error, IMU guard trip, or stop signal, the controller requests torque
release and reads back the torque state. If a bus fault prevents confirmation,
the program reports the affected servo IDs.

The calibration must set `status` to `calibrated` and
`joint_zero_reference.signs_measured` to `true`, and provide measured
`safe_range_rad` and `offset_bytes` for all 14 axes. The controller verifies
the servo offset registers and checks feedback against measured travel limits.
It clamps policy targets to the intersection of the simulated and measured
ranges, then approaches them in steps. `servo_control.joint_tuning` in
`config/robotd.json` provides `max_goal_step_counts` and `settled_error_counts`
for each calibrated servo ID. ID 30 uses 1 and 20, respectively. The other axes use
4 and 16. Each axis uses its own step limit. Its settled-error tolerance must
be smaller than `servo_control.hard_tracking_error_counts`. The measured travel
must map to a continuous encoder interval within 0–4095.

`config/robotd.json` sets the loop rate, logging interval, command limits, serial
and IMU parameters, and control guards. Hardware modes read these settings.
Pass `--config` to select a different file. Existing CLI options take precedence
for the values they set. The build generates model constants from the joint order,
reference angles, and simulation limits in `config/axeva-model.json`.

`scripts/run-board-control.sh` reads the program path, run duration, velocity
command, and command refresh period from `calibration/board-control-bench.json`.
It applies a +30° target cap for neck servo ID 30 through that joint's
`policy_goal_range_rad` and saves the merged calibration with the logs. The
script starts timing after the first complete all-axis write. A startup failure,
interrupted run, or unconfirmed torque release produces a nonzero exit code.

### systemd service

`crates/robotd/systemd/robotd.service` starts the sampling loop with `--fake` by
default. Use the `--board-control` command above for hardware control.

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
reported in sensor axes. The hardware policy modes above describe how the
controller uses the mounting rotation and fused gravity estimate. See the
[AX650N guide](ax650n-hardware.md) for wiring and historical verification, and
the [init/stand guide](init-stand-switch.md) for supported replay and its limits.
