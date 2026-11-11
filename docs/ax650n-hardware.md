# AX650N UART1 + I2C0 bring-up

Naming note: project names and example paths in this document use the current Axeva naming.
Archived logs and pre-existing AX deployment directories retain the names recorded in their
original manifests; the local repository rename did not migrate board-side files.
Pre-rename Mac evidence formerly under `tmp/` is now archived outside this checkout at
`../axeva_fw_archive/pre-rename-20261111/tmp/`; paths in the historical sections are archive-relative.

For the consolidated installation and troubleshooting procedure, see the
[AX650N USB serial / Wi-Fi / Bluetooth driver guide](ax650n-linux-drivers.md).
This file retains the chronological hardware evidence and test limits.

## Verified hardware path

Source: AX650N_DEMO_V1.3 schematic PDF, PDF page 12 (IO, sheet 11), page 9 (SYS),
and the running board's device tree on 2026-11-10. PCB resistor references use the V1.1 BRD.

| Signal | AX650N ball / pad | Board connection | Linux mapping |
| --- | --- | --- | --- |
| UART1_TXD | BH26 / GPIO0_A28, function 0 | J21 pin 2, 1.8 V | serial1, `/soc/ax_uart@2017000`, registered `/dev/ttyS1` after update |
| UART1_RXD | BF26 / GPIO0_A29, function 0 | J21 pin 1, 1.8 V | same controller |
| I2C0_SCL_1V8 | BF38 / GPIO4_A19, function 1 | U28 -> `I2C0_SCL_3V3`, R401 pin 1 or R33 pin 2 | `/soc/i2c@2021000`, `/dev/i2c-0` |
| I2C0_SDA_1V8 | BF34 / GPIO4_A20, function 1 | U28 -> `I2C0_SDA_3V3`, R402 pin 1 or R35 pin 2 | same controller |

The expansion board labels TX0/RX0 from the controller's perspective. Its schematic
`xgoduck_hardware/output/pdf/ArduinoUnoQV1.1_schematic.pdf` shows the following paths;
the earlier generic instruction to cross TX and RX labels was incorrect for this board.

| AX connection | Translation | Expansion-board connection |
| --- | --- | --- |
| J21 pin 2 / UART1_TXD | 1.8 V -> 3.3 V | H4 pin 2 / TX0, input to the transmit circuit |
| J21 pin 1 / UART1_RXD | 3.3 V -> 1.8 V | H4 pin 1 / RX0, output from the receive buffer |
| I2C0_SCL_3V3 | Already translated by AX U28 | H2 pin 10 / SCL |
| I2C0_SDA_3V3 | Already translated by AX U28 | H2 pin 9 / SDA |
| GND | Common reference | H2 pin 7 / GND, or another verified GND point |

Numbers are schematic pin numbers, not a left/right description of a board photograph.
U28 converts I2C only. The G6 UART bank is wired to VDDIO_1V8; pinmux configuration
does not change that supply. Independent supplies do not establish powered-off isolation;
power down both sides before changing this bench wiring.

The expansion board also uses TX0 to control half-duplex direction: Q2 (BC807 PNP)
has its emitter on VDD3V3, base connected to TX0 through R6 (10 kohm), and collector
on TXEN, pulled down by R10 (20 kohm). TXEN enables SN1 (SN74LVC1G126) and disables
SN2 (SN74LVC1G125). With a 3.3 V TX idle high, Q2 turns off and the receiver is enabled.
A direct 1.8 V idle high can leave Q2 conducting and the receive path disabled, in
addition to the logic-level mismatch. This is a schematic-derived failure hypothesis,
not a measured TXEN voltage or proof of the present fault. UART translation is needed
in both signal directions; the internal UART loopback below cannot validate this circuit.

Expansion-board schematic identifies U1 as QMI8658A. It responds at 7-bit address 0x6a,
WHO_AM_I 0x05 and revision 0x7c. The on-board AX ICM42607 at 0x68 is a different device.
Other I2C0 devices include audio and USB-C controllers: probes target the IMU address only,
and never force access to a kernel-owned address.

## Rust implementation and Mac cross-build

- `axeva-core/src/qmi8658.rs`: generic register transport trait, identity check, volatile
  configuration with readback, signed little-endian decoding, SI units and fresh sample checks.
- `robotd/src/linux_i2c.rs`: `#[cfg(target_os = "linux")]` transport using standard `i2c-dev`
  and `I2C_RDWR` repeated-start transactions. Uses the already locked libc dependency;
  no AX headers, libraries or SDK link paths. An advisory bus lock prevents competing
  cooperating probe processes, but does not make arbitrary other userspace programs safe.
- `robotd/src/bin/imu-probe.rs`: default identity-only probe; `--samples N` explicitly
  initializes the IMU and outputs N samples as JSONL. On macOS it reports that hardware
  access requires Linux; parsing and portable driver tests still run on Mac.
- `robotd/src/bin/servo-probe.rs`: existing SCS-family HD-1910 probe, cross-built unchanged
  at the protocol level. Linux now rejects unregistered ttyS controllers before opening them.

```sh
cd /Users/lyj/Desktop/nn/axeva_fw
cargo test --workspace --locked --offline
cargo fmt --all --check
scripts/build-ax.sh --offline
# Build, upload all three executables, and compare SHA-256 hashes; does not start a service:
scripts/deploy-probes.sh root@10.126.20.146
```

All three binaries are in `target/aarch64-unknown-linux-gnu/release/`. The build script
checks each ELF: AArch64, `/lib/ld-linux-aarch64.so.1`, GLIBC <=2.35.
The existing `deploy-ax.sh` is the separate systemd installer for the fake robotd service.

## Run the IMU on AX

This session's verified deployment is `/root/axeva_fw/tmp/ax650n-20261110/`.

```sh
cd /root/axeva_fw/tmp/ax650n-20261110
./imu-probe                              # identity only; no configuration writes
./imu-probe --bus /dev/i2c-0 --address 0x6a --samples 1500 --hz 50 > imu.jsonl
```

The sampling profile is +/-8 g, +/-2048 degrees/s, nominal sensor ODR 112.1 Hz,
little endian, register auto increment, FIFO bypass, interrupts and digital LPF disabled.
Gyro startup is allowed 250 ms. Each sample includes temperature, raw six-axis counts,
acceleration in m/s², angular velocity in rad/s, a 24-bit sensor sample counter and a
host monotonic elapsed timestamp. Acquisition polls for both sensors' data-ready bits,
reads a burst, and rejects a changed or repeated counter. It times out rather than returning
fabricated data. This is decimated polling, not lossless FIFO capture or hard real-time control.
Configuration is volatile and remains active after the process exits; no EEPROM writes.

Output uses `frame: "sensor"`. The QMI driver deliberately does not implement the existing
body-frame `Imu` trait until the mounting rotation is established. `orientation_wxyz` is null.
There is no gyro bias subtraction, accelerometer calibration or orientation fusion yet.
`robotd --fake` and its installed service still report fake data; real IMU data comes from
`imu-probe`. The 14-joint simulation mapping is not replaced by the 15-servo hardware ID list.

Register reference: [QST QMI8658A datasheet Rev A](https://files.waveshare.com/wiki/common/QMI8658A_Datasheet_Rev_A.pdf),
sections 5.2–5.6, 7.3. The unit conversions assume the read-back-verified full-scale settings.

## UART1 initial diagnosis and device-tree change

Before the UART1 update: Ubuntu 22.04.5, Linux 5.15.73, aarch64, glibc 2.35.
`/proc/tty/driver/serial` reported only UART0 registered; UART1 was `uart:unknown`.
`/sys/firmware/devicetree/base/soc/ax_uart@2017000/status` was `disabled`.
The mere existence of `/dev/ttyS1` does not establish a functioning UART.

`boards/ax650n/uart1-enable.dtsi` names the exact existing UART1 and pinctrl nodes.
Include it after the base device tree in the matching BSP. It enables UART1 and selects
its TX/RX pin groups; it does not alter I/O voltage. The source fragment has now been compiled and checked against the original boot DTB.
The update record below distinguishes image validation, partition installation and boot validation.

The SDK was updated later in this session and now contains Linux 5.15.73, at kernel
commit `17ea399b0154abe05f42b32a6a5caa9d6fc7cac7`. The board-level source is
`kernel/linux/linux-5.15.73/arch/arm64/boot/dts/axera/AX650_emmc.dts`: its
`&ax_uart1` block sets status to disabled. The matching pinctrl groups are
`uart1_txd_pins` and `uart1_rxd_pins`. See the subsequent update record below.

After UART level conversion and the correct device-tree deployment, verify the registered
controller, then use read-only commands:

```sh
cat /proc/tty/driver/serial
./servo-probe --port /dev/ttyS1 --id 30 --read-position
./servo-probe --port /dev/ttyS1 --scan
```

Expected assigned IDs are 10–14, 20–24, 30–34. This session has not verified them through
AX UART1 and has not sent torque, position or ID writes.

## 2026-11-10 validation

- 20 Rust tests passed on Mac; formatting check passed.
- Cross-built `robotd`, `servo-probe`, `imu-probe`, highest GLIBC requirement 2.34.
- Uploaded executable hashes match the Mac artifacts. `deploy-probes.sh` was also exercised end to end;
  its second staging directory is `/root/axeva_fw/tmp/deploy-probes.004tTZ/`, with SHA256SUMS verified.
- Rust identity probe: QMI8658A 0x6a, WHO_AM_I 0x05, revision 0x7c.
- Rust acquisition: 1,500 fresh samples, 30.091 s, 49.817 Hz, 5 period overruns,
  no I2C error; sample interval min/median/max 9.962/20.000/30.036 ms.
- Sensor counter increments 1–4 between output samples (sensor ODR exceeds host rate).
- Mean acceleration `[-0.2781, 2.5469, -9.9434]` m/s²; mean magnitude 10.2682 m/s².
- Mean angular velocity `[0.04513, 0.04752, 0.00042]` rad/s; temperature 29.59–29.73 °C.
  Physical stationarity was not independently confirmed; these are measured means, not
  calibration coefficients. The acceleration magnitude and gyro offsets require follow-up
  before using the readings for attitude/control.
- Board fake-runtime smoke run completed 100 ticks. Servo packet dry-run passed.
- Before the DTB update, the new servo UART preflight rejected the unregistered controller.
  After the update, UART1 opens successfully; external communication remains unresolved below.

Raw logs and summary are retained in repository `tmp/ax650n-20261110/` (git-ignored),
and on the board in the deployment directory. These results establish the raw IMU
data path and cross-build/deploy flow, not completed servo integration or attitude control.

## UART1 update after the SDK refresh (2026-11-10)

The SDK's `AX650_emmc.dts` and UART1-enabled wrapper both compile on Mac using
DTC 1.6.0 built from the SDK source with clang/bison/flex. No SDK files were modified.
The BSP source compile validates the fragment; the installed candidate is instead derived
from this board's original boot DTB to preserve its complete configuration.

Reproduce image preparation offline:

```sh
python3 scripts/prepare-ax-uart1.py \
  --sdk /Users/lyj/Desktop/nn/ax_sdk \
  --partition-backup tmp/ax650n-uart1/dtb-partition-original.bin
```

This helper never connects to or writes a board. It verifies the original AX image header,
payload hash and RSA signature, checks that the SDK signing public key matches the boot
image, applies the UART fragment, compares every DTB property and memory reservation,
and packages/verifies the candidate with the SDK signer. Keys remain in the SDK and
are not copied into artifacts. It refuses an encrypted image or unexpected property changes.
The helper is separate from the Rust cross-build, which remains independent of AX libraries.

Validation:

- Original DTB partition: `/dev/mmcblk0p6`, 1,048,576 bytes, boot FDT at offset 0x400.
- Original backup SHA-256: `e478b1f6c0d0e9d99139246b578da21c0d2cc7a004c58676db1454afe44f5bc1`.
- Candidate: 197,252 bytes; SHA-256 `65462c8ac2ab85544a3fcb8314859496fb5fe655ec5992c650333c3e2f431386`.
- 2,541 nodes unchanged; 6,611 properties checked. Exactly five property changes:
  UART1 `status`, `pinctrl-names`, `pinctrl-0`, and the TX/RX pin groups' phandles.
- Header capability 0x6fafe and RSA-2048 key preserved; signatures verified.
- Repeated preparation produced the same candidate hash. Corrupt-payload fixture was rejected
  before compilation/signing. Existing DTC warnings are retained in the artifact folder;
  compilation and bounded semantic comparison do not constitute full board DT schema validation.

With the user's explicit authorization, the candidate was written to the beginning of the DTB
partition and fsynced. The full partition was read back and compared to the expected image plus
unchanged trailing bytes. Resulting partition SHA-256:
`aa69d4cc95ff3d8ac5832172a161838da16d4381b4745cc3af3fa7e3f8c2264e`.
The board then booted successfully into Linux 5.15.73. With the user's authorization,
the debug serial port `/dev/cu.usbserial-DK0EBT6K` was taken over at 115200 baud.
The serial console showed that DHCP changed the address from `10.126.20.13` to
`10.126.20.146`; SSH works at the new address. No network configuration was changed.
The partition hash above was checked again after reboot.

Post-boot verification:

- `/proc/tty/driver/serial`: UART1 is `16550A`, MMIO `0x02017000`, IRQ 37.
- Pinctrl: UART1_TXD/RXD are assigned to `uart1_txd`/`uart1_rxd`; I2C0 is unchanged.
- Rust IMU probe collected another 100 samples in 2.051 s, with 3 period overruns and
  no I2C error. The installed `robotd --fake` service and SSH are active.
- Read-only servo PING/scan at 1,000,000 baud (8N1, no flow control) found 0 of 254 IDs.
  Kernel UART1 counters before the internal loopback were TX=1530 and RX=0.
- Internal UART loopback at 1,000,000 baud returned all 12 transmitted bytes exactly:
  `a55a00ff33cc010203040506`. Saved modem flags and termios were restored afterward;
  counters became TX=1542, RX=12. These 12 received bytes are internal loopback data,
  not servo replies.

Internal loopback verifies the configured UART/driver transmit-receive path. It does
not verify external pads, wiring, actual wire baud, level conversion or the expansion
board's half-duplex circuit. The correct H4 mapping is shown above.
No servo torque, position or ID write was issued.

On 2026-11-11 the user confirmed the actual wiring was AX TXD -> H4-1/RX0 and
AX RXD -> H4-2/TX0. This is reversed for this expansion board: the AX transmit output
was connected to the expansion receive-buffer output, while the AX receive input was
connected to the expansion transmit input. This establishes a wiring error; it does not
establish that voltage compatibility is adequate or that correcting the wires alone
will restore communication. The earlier generic TX-to-RX guidance was incorrect.
Both boards must be powered down before correcting the connections to the table above,
with 1.8/3.3 V translation in each UART signal direction. No further external UART probe
was run after this confirmation; corrected wiring and a new read-only test remain pending.

Evidence: `tmp/ax650n-uart1/serial-recovery.log`, `partition-install.json`,
`uart-loopback.json`, plus `tmp/ax650n-20261110/imu-after-reboot.jsonl` and
`servo-ax-scan.json`. These are local retained bench artifacts, excluded from Git.

Backups, candidate and reports are on Mac in `tmp/ax650n-uart1/` and on the board at
`/root/axeva_fw/tmp/uart1-20261110/`. Offline reproducible output is in
`tmp/ax650n-uart1-prepared/`. If rollback is needed, the original full partition backup
must be restored through a working board shell or the board's recovery procedure.
UART signal wires were still directly connected at 1.8/3.3 V during the user-authorized
update; electrical compatibility remains unverified.


## Rewired UART retest (2026-11-11)

The user reported swapping the UART wires to the corrected H4 mapping, then explicitly
confirmed that no 1.8/3.3 V translator had been added. SSH remained available at
`10.126.20.146`. UART1 was still registered and had no other process holding it open.
The deployed probe hashes matched the Mac cross-built executables.

- ID 30 PING/position probe: no received bytes; position READ was not reached.
- Full read-only PING scan: IDs 0 through 253, 254 addresses, zero valid replies.
  Thus none of the expected 10–14, 20–24 or 30–34 IDs responded.
- UART counters: TX 1542 -> 3072 (+1530); RX 12 -> 12 (+0). The pre-existing
  12 received bytes were from the previous internal loopback, not servo responses.
- QMI8658A identity still matched 0x05/revision 0x7c at I2C0 address 0x6a.
  A fresh Rust acquisition completed 100 samples in 2.050801 s, 3 period overruns,
  100 distinct sensor counters, and no I2C error.
- No servo torque, target-position or EEPROM writes were issued. No further UART
  transmissions were made after the user confirmed the direct voltage-domain connection.

This retest confirms that the reported wiring correction has not restored communication;
it does not prove a damaged servo or identify a single measured electrical fault.
The next hardware step is UART level translation in each signal direction, with the
correct H4 mapping above. The Q2/TXEN explanation remains a circuit-derived hypothesis
until TX0/TXEN voltages or signal waveforms are measured.

Raw results and `summary.json` are retained locally under
`tmp/ax650n-20261111/uart-rewire-20261111-004510/` and on the board under
`/root/axeva_fw/tmp/uart-rewire-20261111-004510/` (summary generated on Mac only).


## Mac/WCH control test after rewiring (2026-11-11)

With AX TX/RX disconnected, the user connected the previous WCH USB–UART adapter.
The first Mac test also found no replies; the user then identified its wiring as
WCH TX -> H4-1/RX0 and RX -> H4-2/TX0. After correcting this to
TX -> H4-2/TX0 and RX <- H4-1/RX0, with GND on H3-2, the same Mac probe recovered
all 15 IDs (10–14, 20–24, 30–34) at 1 Mbps. All PING and register-read status codes
were zero. Ten rounds of PING/position reads across all 15 IDs succeeded 150/150 times.
Torque and fault registers were zero; reported voltage was 8.2–8.4 V and temperature
28–31 degrees C. No servo motion or configuration writes were issued.

This isolates a corrected wiring issue in the Mac/WCH test and establishes a working
expansion-board/servo communication reference. AX external UART has not been retested
with a level translator; its voltage compatibility and external communication remain
unverified. See `docs/servo-pc-bringup.md` and the retained raw data under
`tmp/mac-uart-rewired-20261111-092448/`.


## AX direct UART retest after successful Mac control tests (2026-11-11 09:36)

After two successful Mac/WCH runs (15 IDs, 150/150 repeated position reads per run),
the user moved the UART connection back to AX and explicitly requested another test
while retaining the direct 1.8/3.3 V connection without a translator.

SSH at `10.126.20.146` worked. UART1 remained registered (`16550A`, MMIO 0x02017000,
IRQ 37), its live device-tree status was `okay`, and no other process owned ttyS1.
The deployed Rust binary SHA-256 matched the Mac cross-built ARM64 artifact.

- ID 30 PING: no reply bytes, timeout; subsequent position/state READs were not reached.
- Full 1 Mbps PING scan of IDs 0–253: zero valid replies, 254 unanswered addresses.
- UART1 counters: TX 3072 -> 4602 (+1530), RX 12 -> 12 (+0). The existing RX=12
  belongs to the earlier internal loopback; this test received no external bytes.
- Post-test termios remains 1 Mbps, 8N1 and no hardware/software flow control.
- No servo torque, target-position, ID or EEPROM write was issued.

The tested direct AX UART path still does not communicate with the servos. Successful
Mac/WCH controls narrow the remaining investigation to the AX external UART path
(including actual pin wiring, output timing and voltage/direction circuitry). These
observations do not uniquely prove a level-shifting fault. The next hardware correction
is UART level translation in both signal directions while preserving the verified H4
mapping; Q2/TXEN can be measured to test the direction-switching hypothesis.

Raw commands, results, before/after counters, termios and summary are retained on Mac in
`tmp/ax650n-20261111/ax-uart-direct-retest-20261111-093651/` and on AX in
`/root/axeva_fw/tmp/ax-uart-direct-retest-20261111-093651/`.


## External UART1 TX verified through WCH to Mac (2026-11-11)

The user disconnected the servo expansion board and connected AX UART1_TXD to the
previously verified WCH adapter's RX, with the adapter on the Mac. The periodic UART
waveform process (PID 21112) was stopped cleanly before this test; its final log reported
32,700 bytes queued and event `stopped`. A transient SSH connection failure was recovered
through the AX debug console; the board remained at `10.126.20.146`.

A temporary native Rust receiver reused the project's existing `serialport` dependency.
It opened `/dev/cu.wchusbserial1320` at 1,000,000 baud, 8N1, no flow control and cleared
stale input before reporting READY. Only then did the AX sender transmit through
`/dev/ttyS1`, using standard Linux termios. The sender restored the saved UART settings
on exit. The receiver did not transmit on the Mac UART.

- Test payload: 100 frames, 279 bytes each; 15-byte magic, a little-endian u32 sequence,
  256-byte varying ramp and CRC32. Total: **27,900 bytes**.
- AX wrote 27,900 bytes; kernel UART1 TX counter advanced from 37,302 to 65,202,
  exactly +27,900.
- Mac received **27,900/27,900 bytes, byte-for-byte identical**. All 100 sequence numbers
  and CRC32 values validated; no missing, extra or changed bytes in this test.
- Sent/received SHA-256:
  `ee966295e651c4556c04c6718c8ab9e37846a0d4c3b8e6c95bf5cd334da9b759`.
- AX RX/error counters were unchanged during this send-only test (RX 241, FE 70,
  BRK 87 were already present before it). They are not evidence of validated AX reception.

This test validates the actual external **AX UART1 TX -> WCH RX -> Mac** path at
1 Mbps, beyond the earlier internal loopback. It does not validate AX RX, servo bus
half-duplex direction switching, voltage tolerance or long-term reliability. The earlier
failure to talk to the expansion board therefore cannot be treated as proof that UART1
TX or its pinmux is disabled. No servo command was sent in this isolated bench test.

Temporary receiver/sender source, payload, raw capture, frame checks and summary are in
`tmp/ax-uart-to-mac-20261111/`; the AX payload/sender are under
`/root/axeva_fw/tmp/ax-uart-to-mac-20261111/`. No production Rust source was changed.


## AX USB/WCH servo communication verified (2026-11-11)

The user moved the previously working WCH USB-UART adapter from Mac to AX USB.
AX native UART1 TX/RX were disconnected from the expansion board. The confirmed
expansion mapping is WCH TX -> H4-2/TX0, WCH RX <- H4-1/RX0, GND -> H3-2;
the expansion board has its own 8.4 V supply. This path uses `/dev/ttyUSB0`, not
`/dev/ttyS1`; it therefore does not exercise AX native UART1 voltage translation.

### Missing kernel driver and installation

AX at `10.126.20.146` enumerated USB VID/PID `1a86:7523`, but initially exposed no
USB serial device. Its running Linux 5.15.73 configuration had `CONFIG_USB_SERIAL=y`
and `# CONFIG_USB_SERIAL_CH341 is not set`. No ch341 module was installed.

An unmodified generic Linux `drivers/usb/serial/ch341.c` from the local 5.15.73
source was copied into `tmp/ax-ch341-20261111/`. Source commit, path and SHA-256
are recorded in `source.json`. The AX SDK tree was not modified. This is a standard
Linux USB serial kernel driver, not an AX proprietary userspace C library; the Rust
firmware still uses standard Linux serial interfaces and has no AX SDK linkage.

The board's prepared `/usr/src/linux-headers-5.15.73` provided `Module.symvers` and
native build tools; its `.config` matched `/proc/config.gz` byte-for-byte. The
standalone module was built on AX, separately from the existing Mac-cross-built
Rust program:

```sh
# In /root/axeva_fw/tmp/ax-ch341-20261111; Makefile contains: obj-m += ch341.o
make -C /lib/modules/5.15.73/build \
  M=/root/axeva_fw/tmp/ax-ch341-20261111 \
  ARCH=arm64 CROSS_COMPILE= CC=gcc HOSTCC=gcc modules
```

Module vermagic: `5.15.73 SMP preempt mod_unload aarch64`.
Module SHA-256: `45f91df11c8791de16a27121fe6ba7389ea00e4995a103c2f52ba4ea0d80a4ce`.
The build warned that native GCC 11.4 differs from the kernel's GCC 9.2.1. Loading
and the bounded hardware tests below passed; this does not substitute for broader
kernel compatibility qualification.

After the communication tests passed, the module was installed at
`/lib/modules/5.15.73/extra/ch341.ko`, followed by `depmod -a 5.15.73`.
`modprobe -r ch341` and `modprobe ch341` succeeded; the USB modalias resolved to
`ch341`, the installed file hash matched, and `/dev/ttyUSB0` returned. A fresh
PING/position-read round passed for all 15 IDs after this reload. Boot-time autoload
has not been tested by rebooting. The installed module is specific to this kernel;
rebuild against matching headers when changing kernels.

### Wiring correction and measured results

Initial Rust scans and an independent standard-termios Python PING test received
zero bytes. The chip reported version 0x31; line control was 8N1 with TX/RX enabled,
flow control disabled and the baud divisor consistent with 1 Mbps. After the user
rewired the adapter, the same Rust binary and driver immediately received valid
responses. No speculative driver patch was required.

- Full PING scan of IDs 0-253: exactly **15** responses, IDs **10-14, 20-24, 30-34**;
  every response status was zero. The other 239 addresses are unused in this setup.
- Full register inspection succeeded for all 15 servos. Mode = 4, torque enable = 0,
  EEPROM lock = 1, fault = 0 and moving = 0 for every servo.
- Reported supply: **8.2-8.5 V**; reported temperature: **28-31 degrees C**.
- Ten rounds across the 15 IDs: **150/150 successful PING + position-read pairs**,
  no timeouts or nonzero response status, in approximately 2.61 s. This is a short
  communication check, not a sustained control-loop or motion qualification.
- Following installation/module reload: **15/15** additional PING/position checks passed.
- Only PING and READ servo instructions were issued. No torque, target position, ID
  or EEPROM write occurred. Existing `robotd` service behavior remains FakeIo.

The tested command on AX is:

```sh
/root/axeva_fw/tmp/ax650n-20261110/servo-probe \
  --port /dev/ttyUSB0 --baud 1000000 --id 30 --read-position --inspect
```

Rust binary SHA-256 matches the existing Mac cross-build:
`9f95bcd6240e8875bba63450793b7e768fb4c42da0d0b901fc8f85521a19e47e`.
No production Rust source was changed for this test. The successful full servo path
made the proposed standalone WCH TX/RX short-circuit loopback unnecessary; that
loopback was not performed.

Evidence is retained both under the Mac project's `tmp/` and the board's
`/root/axeva_fw/tmp/`:

- `ax-ch341-20261111/`: source provenance, build log, matching configs, module,
  chip/register diagnostics, load and installation results.
- `ax-usb-servo-20261111-102041/`: initial failed scan and Python comparison.
- `ax-usb-servo-rewired-20261111-102755/`: successful scan, per-servo inspection,
  all 150 repeated reads, summary and after-module-reload verification.


## Simultaneous IMU and 15-servo communication retest (2026-11-11)

The existing Mac-cross-built Rust probes were retested on AX Ubuntu/Linux 5.15.73
at `10.126.20.146`. Their SHA-256 hashes matched the local ARM64 build artifacts.
IMU access used `/dev/i2c-0`, QMI8658A address `0x6a`; servo access used the installed
CH341 driver at `/dev/ttyUSB0`, 1 Mbps, 8N1. Native AX UART1 was not used.

A full address scan and per-servo state inspection preceded the concurrent run.
The IMU acquired 3,000 samples at a requested 50 Hz while a bounded Python harness
invoked the existing Rust servo probe for repeated sweeps of all 15 IDs. Each servo
operation sent a PING followed by a position READ. The requested sweep interval was
200 ms; actual throughput includes process startup and Linux scheduling. Full servo
state inspection was repeated after acquisition. The harness did not implement a new
servo driver or send torque, target-position, ID or EEPROM writes. IMU sampling used
the existing volatile register configuration; no persistent calibration was written.

Measured results:

| Check | Result |
| --- | --- |
| Combined test duration | 60.683 s |
| IMU identity | WHO_AM_I `0x05`, revision `0x7c` |
| IMU sampling | 3,000/3,000 fresh samples, effective 49.842 Hz, exit status 0 |
| IMU data checks | No duplicate counters, nonfinite values, or raw full-scale rail values; counter increments 1-4 |
| IMU host timing | Median 19.999 ms, p99 30.008 ms, maximum 30.071 ms between samples |
| IMU period overruns | 9; these are scheduling-deadline overruns, not I2C transaction failures |
| Servo scan | Exactly IDs 10-14, 20-24, 30-34; every response status 0 |
| Concurrent servo reads | 289 complete sweeps; 4,335/4,335 PING + position-read pairs succeeded |
| Independent raw packet checks | 9,075 response frames passed header, ID, length, checksum and zero-status checks |
| Servo operation latency | p50 9.743 ms, p99 11.459 ms, max 14.710 ms; includes process startup and both transactions |
| Servo state before/after | All mode 4, torque disabled, EEPROM locked, fault 0, moving 0 |
| Servo telemetry | 8.2-8.5 V; 29-32 degrees C |
| Kernel log | No additional messages between the before/after snapshots |

The IMU reported 25.96-26.46 degrees C. Mean acceleration in sensor coordinates was
`[4.0702, -1.9676, 8.1325] m/s^2`; mean acceleration magnitude was `9.3047 m/s^2`.
Mean angular velocity was `[0.04562, 0.04159, 0.000880] rad/s`.
If the assembly was stationary, the gravity-magnitude discrepancy and nonzero gyro
mean need calibration follow-up. This communication check did not establish stationary
reference ground truth, sensor accuracy, mounting rotation or attitude fusion. It did
not alter any scale factors or subtract inferred offsets. The output remains raw
sensor-frame data with `orientation_wxyz: null`.

These results validate concurrent peripheral communication for this bounded run.
The harness launches a separate process for each servo read; its latency numbers are
not a persistent-bus real-time controller benchmark. The existing `robotd` systemd
service still runs `--fake`; neither probe has been integrated into a real robotd
control loop by this test. No motion, reboot or USB reconnect test was performed.

Reproduction and evidence are under `tmp/ax-imu-servo-20261111-103840/` on Mac and
`/root/axeva_fw/tmp/ax-imu-servo-20261111-103840/` on AX:

- `run.py`: the exact bounded test harness and probe arguments; rerunning writes logs
  in its own directory, so copy it to a fresh project `tmp/` subdirectory for a new run.
- `manifest.json`: target identity, commands, expected IDs and binary hashes.
- `imu.jsonl` / `imu.stderr`: complete sensor acquisition output and error stream.
- `scan.json`, `inspect-before.json`, `inspect-after.json`, `servo-repeat.jsonl`:
  raw servo responses and process results.
- `analyze.py` / `summary.json`: independent frame validation and measured statistics.
- `kernel-before.log`, `kernel-after.log`, `kernel-delta.log`: kernel evidence.

The executed IMU command was:

```sh
/root/axeva_fw/tmp/ax650n-20261110/imu-probe \
  --bus /dev/i2c-0 --address 0x6a --samples 3000 --hz 50
```

The concurrent per-servo command was the existing `servo-probe --port /dev/ttyUSB0
--baud 1000000 --id <id> --read-position`; `--inspect` was added only for the before
and after state captures. No production Rust source or service configuration changed.


## First AX USB servo motion check: ID 30 (2026-11-11)

The user requested a small movement while noting that the current placement could
restrict joints, then confirmed clearance for IDs 30, 14 and 24. Only ID 30 was
selected for this first AX-driven movement. The existing Rust `servo-probe` binary
and its voltage, temperature, mode, fault, position-stability and torque-off guards
were used unchanged. No guard threshold was relaxed.

All 15 servos were inspected before movement: torque disabled and fault zero.
The command executed on AX was:

```sh
/root/axeva_fw/tmp/ax650n-20261110/servo-probe \
  --port /dev/ttyUSB0 --baud 1000000 --id 30 \
  --timeout-ms 100 --nudge-steps 8
```

ID 30 preflight reported 8.4 V and 31 degrees C. The probe preloaded the current
position while torque was off, briefly enabled torque, sent the small position target,
read position feedback, then disabled torque and confirmed its readback:

- Initial encoder position: **158**.
- Commanded target: **166**, a change of **+8 counts** toward the encoder midpoint.
- First motion feedback: **167**, a measured change of **+9 counts** and target error
  **+1 count**, within the probe's 2-count arrival tolerance.
- `reached=true`, `torque_off_confirmed=true`; command exited successfully.
- A subsequent read with torque disabled returned **168**, fault 0, moving 0.
- Full after-check: all **15/15** still replied, every torque and fault register zero.

Only ID 30 received movement/torque commands. This verifies one small commanded
movement by encoder feedback; it does not validate all joints' travel, loaded accuracy
or the physical mechanics by visual observation. The read-only preflight also observed
ID 11 at 4096, outside this nudge tool's 0-4095 single-turn guard; it was not commanded.
No persistent configuration, firmware code or service configuration changed.

Raw before/after inspections, exact command and motion feedback, summary, and independent
validation of 390 before/after response frames are retained in
`tmp/ax-servo-small-motion-20261111-104518/` on Mac. Raw test outputs and summary are
also under `/root/axeva_fw/tmp/ax-servo-small-motion-20261111-104518/` on AX.


## AX900 USB Wi-Fi driver and powered-hub verification (2026-11-11)

Installed the UGREEN AX900 CM845-75109 / Realtek RTL8851BU driver on the AX board
running Ubuntu 22.04.5, aarch64, Linux `5.15.73`. The adapter is connected through the
AX Type-C hub and identifies as USB `0bda:b851`, Wi-Fi interface `5-1.3.2:1.2`.
The Linux module is `8851bu`; its USB driver name is `rtl8851bu`; the network interface
is `wlan0`. Bluetooth was not part of this Wi-Fi installation; its subsequent
installation is recorded below.

The procedure follows the [AX Wi-Fi/BT guide](https://wiki.aixin-chip.com/pages/viewpage.action?pageId=244804196).
The source archive was obtained from the [official UGREEN CM845-75109 download page](https://www.lulian.cn/download/213.html),
using `UGREEN_CM845-75109_V1.1.zip` (20,454,478 bytes). This is the manufacturer package
for the documented model; its identity with the internal Wiki attachment was not verified.
Only its `Linux/WIFI/` source was extracted, with no source edits.
Driver version: `v1.19.10-95-gd09729e85.20241205`.

The running kernel already enables `CONFIG_WIRELESS`, `CONFIG_CFG80211`,
`CONFIG_CFG80211_WEXT`, `CONFIG_RFKILL`, and `CONFIG_WLAN` as built-ins. Prepared headers
at `/lib/modules/5.15.73/build` have a configuration identical to `/proc/config.gz`.
No kernel, DTB, rootfs or AX SDK change was needed. This kernel module was built natively
on AX; the existing Mac-to-AX Rust cross-build remains unchanged and has no new C-library
dependency.

Executed from `/root/axeva_fw/tmp/ax-wifi-20261111/src/WIFI`:

```sh
# TMPDIR was set to the sibling project artifact directory's build-tmp/.
make -j4 all ARCH=arm64 CROSS_COMPILE= CC=gcc HOSTCC=gcc \
    KSRC=/lib/modules/5.15.73/build
install -D -m0644 8851bu.ko /lib/modules/5.15.73/extra/8851bu.ko
depmod -a 5.15.73
modprobe 8851bu
```

The build exited 0 after 545.473 s. GCC 11.4 differs from the kernel's GCC 9.2.1;
the build emitted that warning and three vendor-source warnings. They are retained
in `build.log`. The module loaded successfully, with vermagic
`5.15.73 SMP preempt mod_unload aarch64`. USB modalias resolution returns `8851bu`,
so the installed module has normal hotplug/autoload metadata; reboot was not tested.
An OS/kernel upgrade requires rebuilding for the new kernel.

SHA-256:

- Source ZIP: `a5bbe1b14efecde42306c92cdc637b76de9df0e30b057f5b5dc6f445c0dff53b`.
- Installed and archived module: `ebdf2df61dc7e2931be41f4296c107f7311e02e39e675b775cb3ac799b03b93f`.

### USB power comparison and measured outcome

With no separate hub power, enabling Wi-Fi caused the whole Type-C hub to repeatedly
disconnect and re-enumerate approximately every 19 s. This included both USB 2 and USB 3
hub devices, not only `wlan0`. The driver also emitted cleanup warnings after USB loss.
The user confirmed no manual unplugging. Runtime autosuspend delay was `-1000`.

Two bounded controls preserved the same USB device numbers: module unloaded for 60 s,
and module loaded with NetworkManager Wi-Fi disabled for 40 s. After the user connected
an external power supply to the hub, Wi-Fi was re-enabled and scans succeeded without
hub disconnects. This supports a hub power limitation under active Wi-Fi load; no rail
voltage or current measurement was taken, so the precise electrical cause is not proven.
Keep the hub's external power connected for this tested arrangement.

| Verification | Result |
| --- | --- |
| Powered observation | 95.953 s, 19 USB snapshots, all device numbers unchanged |
| Three Wi-Fi scans | 64, 64, and 65 BSS entries; all commands exited 0 |
| Kernel log during powered observation | No USB disconnect, WARNING, BUG or Call trace entries |
| Wi-Fi final state | `wlan0` present, NetworkManager radio enabled, not associated |
| IMU regression after enabling Wi-Fi | QMI8658A WHO_AM_I `0x05`, revision `0x7c` |
| Servo regression | ID 30 PING and position read succeeded, response status 0 |
| Wired networking | Existing default route via `eth0`, metric 100, unchanged |

BSS entries count radio access points, not unique SSID names. The initial immediate
scan after enabling the radio returned an empty list; the subsequent three scans above
returned access points. No Wi-Fi network credentials were configured, and association,
DHCP, Internet traffic, sustained throughput and reboot recovery were not tested.
IMU/servo regression was a short identity/PING/read check, with no motion or torque writes.
No production Rust source or existing robotd service configuration changed.

To inspect the installed driver and nearby networks on AX:

```sh
modinfo 8851bu
nmcli device status
nmcli device wifi list ifname wlan0 --rescan yes
```

Evidence is in `tmp/ax-wifi-20261111/` on Mac and
`/root/axeva_fw/tmp/ax-wifi-20261111/` on AX: source provenance, native build log,
installation records, unloaded/radio-off USB controls, powered USB observations,
three scan results, kernel logs, peripheral responses and `final-summary.json`.
The Mac folder also contains the original ZIP and an identical copy of `8851bu.ko`.
Use `final-summary.json` for the completed powered run; `verification-summary.json`
retains the initial immediate scan with zero BSS entries.


## AX900 USB Bluetooth installation and discovery verification (2026-11-11)

The follow-up request explicitly added Bluetooth. Installed the USB Bluetooth portion
of the same official UGREEN archive identified above: source `Linux/BT/usb/`, with
`rtl8851bu_fw` and `rtl8851bu_config` from `Linux/BT/rtkbt-firmware/lib/firmware/`.
No vendor source or firmware bytes were modified. USB driver version:
`3.1.e237f31.20230921-183412`.

The running Linux 5.15.73 kernel already contains `CONFIG_BT=y`, `CONFIG_BT_BREDR=y`
and `CONFIG_BT_LE=y`. BlueZ 5.64 and the enabled, active `bluetooth.service` were already
installed. There was no controller and no USB Bluetooth driver bound before this change;
`CONFIG_BT_HCIBTUSB` is unset. The vendor module supplies that USB transport without
replacing the kernel or rebuilding the existing Rust applications.

Built natively on AX from
`/root/axeva_fw/tmp/ax-bt-20261111/src/BT/usb/bluetooth_usb_driver`:

```sh
make -j4 ARCH=arm64 CROSS_COMPILE= CC=gcc HOSTCC=gcc \
    KDIR=/lib/modules/5.15.73/build
```

`TMPDIR` was set to `/root/axeva_fw/tmp/ax-bt-20261111/build-tmp`.
Build result: exit 0 in 8.926 s; matching vermagic
`5.15.73 SMP preempt mod_unload aarch64`. The only build warning was the existing
GCC 11.4 versus kernel GCC 9.2.1 difference. Matching headers and kernel configurations
were rechecked. The official package's broad automatic installer was not needed;
only these three files were installed with mode 0644:

| Installed file | Purpose |
| --- | --- |
| `/lib/modules/5.15.73/extra/rtk_btusb.ko` | USB Bluetooth kernel module |
| `/lib/firmware/rtl8851bu_fw` | Controller firmware patch |
| `/lib/firmware/rtl8851bu_config` | Matching controller configuration |

Then ran `depmod -a 5.15.73` and `modprobe rtk_btusb`. The adapter's interfaces `1.0`
and `1.1` bind to `rtk_btusb`; interface `1.2` remains bound to Wi-Fi `rtl8851bu`.
The USB modalias resolves to `rtk_btusb`, providing normal hotplug/autoload metadata.
No permanent blacklist, DTB edit or new systemd unit was introduced.

The driver log confirms firmware/config loading, project ID matching, completed
firmware download and `Rtk patch end 0`. The controller is `hci0`, address
`6C:1F:F7:DC:43:01`, name `ax650`, HCI revision `0x04ea`, LMP subversion `0x83fd`.
`hciconfig -a` reports `UP RUNNING`; BlueZ reports both BR/EDR and LE capability.
Capability reporting does not establish every Bluetooth application profile works.

A pre-existing Bluetooth soft rfkill block was cleared with `rfkill unblock bluetooth`.
Initial power commands raced asynchronous controller initialization (`No default
controller available`, then `org.bluez.Error.Busy`); waiting for BlueZ readiness resolved
them. The retained `install.py` now waits for readiness and preserves existing-file
backups, and an idempotent rerun passed with all three installed hashes unchanged.
Original failed readiness attempts are retained separately rather than reported as
successful installation runs.

### Measured verification

Ran `bluetoothctl --timeout 30 scan on`, with a Wi-Fi scan and the existing read-only
IMU/servo probes during Bluetooth discovery:

| Check | Result |
| --- | --- |
| Controller | `hci0`, powered, BlueZ service active and enabled |
| Bluetooth discovery | 65 distinct observed Bluetooth addresses in 30 s |
| Concurrent Wi-Fi scan | 47 BSS entries, exit 0 |
| HCI transport | RX errors 0, TX errors 0 |
| USB comparison | Hub and adapter device numbers unchanged |
| Kernel log during verification | No new USB disconnect, WARNING, BUG, Call trace, command timeout or firmware request failure |
| IMU | QMI8658A identity read passed |
| Servo | ID 30 PING and position read passed; no motion or torque writes |
| Networking | Existing Ethernet default route retained |
| Final discovery state | Stopped; controller remains powered and not discoverable |

Addresses may include private/randomized advertising addresses; the count is not a
count of distinct physical devices. No remote device was paired, trusted or connected.
Pairing, GATT/application data transfer, audio, reboot recovery and sustained Wi-Fi/BT
traffic coexistence remain untested. The short simultaneous discovery test validates
basic operation, not throughput under combined traffic.

The existing kernel does not enable `CONFIG_BT_RFCOMM`, `CONFIG_BT_BNEP` or
`CONFIG_BT_HIDP`. BlueZ logged RFCOMM profile-server failures for related profiles at
controller registration. In particular, Bluetooth serial/SPP is not available from this
kernel configuration; installing the USB driver does not add these optional protocols.
BLE discovery and HCI communication passed as recorded above. No kernel protocol
configuration was changed during this driver installation.

SHA-256 of the installed artifacts:

- Module: `f95cd3821b8fcf49ba380ebdf614afff34ac9e8511976f794f71c87fac3c054c`.
- Firmware: `e6852868b550f5a3beb6a698bff45515c68dd2b8b11cec75f34fc64b86a9ff5e`.
- Config: `2f9968b88d3f434fd67ffa00387fb7eaf0f04e2f9d04e6c5e22f39d359a53c4a`.

Source provenance, untouched source files, the native build script/log, installer,
controller readiness records, USB bindings, scan output, regression commands and
`summary.json` are retained in `tmp/ax-bt-20261111/` on Mac and
`/root/axeva_fw/tmp/ax-bt-20261111/` on AX. The Mac folder also contains the identical
compiled `rtk_btusb.ko`. Keep the hub externally powered as established by the Wi-Fi test.
The Rust core, probes, robotd service and AX SDK were unchanged by this work.


## Maintained tooling and commit validation (2026-11-11)

The repository now retains the QMI8658A register driver and Linux i2c-dev transport,
standalone IMU/servo probes, probe deployment and offline UART1 image preparation,
and `scripts/ax-drivers.py` with `drivers/ax650n/sources.json`. The unmodified CH341
source and its GPL-2.0 license are included directly; the 43 MB Realtek Wi-Fi source
and companion BT firmware are prepared from a checksum-pinned official ZIP, with an
offline archive option. No generated modules, boot images, scan logs or credentials
are included in the Git commit.

Commit validation passed: 20 Rust tests, 9 driver-packaging tests, `cargo fmt`, the
14-joint model-contract check, and the ARM64 cross-build/ELF checks for all three
executables. The IMU/servo binary hashes match the previously hardware-tested builds.
The UART image helper revalidated the retained image signatures and exact allowed
DTB property changes, and rejected a corrupted-payload fixture.

The new tool prepared 1,027 files and performed fresh native AX builds in an isolated
checkout. All three modules passed vermagic checks:

| Module | Native build duration | New build SHA-256 (not installed) |
| --- | --- | --- |
| CH341 | 5.689 s | `ed8ecd7ca23848804a8a1987a0511db379c0a507f6a87b990361c6e4eaacd2c5` |
| Wi-Fi | 568.411 s | `dcb6be27d9db99cc2da31b7fe199e55b603b4ac7400baa7cb39899d7dad0cff6` |
| Bluetooth | 9.464 s | `ec4eea1938a062b4ba47b052684417dc1d89d7854a197b3010806305df6c7969` |

The loaded-module replacement guard was exercised with `install --dry-run`: it
refused replacing the loaded CH341 with a differently hashed new artifact, before
system-file writes. Hashes of all three installed modules and both BT firmware files
remained unchanged. New-build hashes differ from the earlier installation artifacts;
identical source/ABI is not a claim of byte-identical builds at different paths.
CH341 status verification passed and `/dev/ttyUSB0` remained bound.

**Later USB instability remains unresolved.** The final all-device check reported
`wlan0` absent. At 12:03:09 CST the AX900 and entire Type-C hub were absent from `lsusb`,
while WCH and wired Ethernet remained available. The kernel log again recorded hub
re-enumeration, disconnects around 12:01-12:02, and the vendor Wi-Fi cleanup warning.
The hub power/wiring state during this later period was not re-confirmed at the time
of this record. No new modules were loaded by the rebuild, and no USB controller
reset, pairing or motion was performed by commit validation. The earlier bounded
Wi-Fi/BT scan successes remain valid historical results; they do not establish
long-term USB stability or a successful all-device check in this later run.

Local validation evidence: `tmp/commit-validation-20261111/` (Rust tests/build logs,
UART image check, complete native build logs, source lock, install-guard/state check
and filtered USB recurrence log). AX build evidence:
`/root/axeva_fw/tmp/commit-drivers-20261111/checkout/tmp/ax-drivers/`.


## Direct USB connection and reboot retest (2026-11-11, 13:21 CST)

After the previous hub instability, the user changed to a USB-A/Type-C adapter
cable. Initially SSH did not respond and a serial-console `ip` query stalled;
`date` and console echo still worked. No blocked-task trace was obtained, so the
cause of that stall is not established. The user then rebooted AX without changing
the new wiring. Ethernet DHCP assigned `10.126.19.156`.

The new observed USB topology has no external hub between AX and AX900:

- AX900 `0bda:b851`: `5-1`, USB bus 5/device 3, 480 Mbps; interfaces 0/1 bind
  `rtk_btusb`, interface 2 binds `rtl8851bu`.
- WCH `1a86:7523`: `1-1`, USB bus 1/device 2, 12 Mbps; CH341 exposes `/dev/ttyUSB0`.
- QMI8658A remains on `/dev/i2c-0`, address `0x6a`.

All three installed modules loaded automatically after this reboot, without a
manual `modprobe` or reinstall. Wi-Fi was enabled, Bluetooth `hci0` was powered,
and neither radio was rfkill-blocked. Installed module/firmware hashes and the two
Rust probe hashes match the previous verified artifacts. `scripts/ax-drivers.py
verify` passed. Ethernet remained the default route; no network profile was changed.

| Check | Measured result |
| --- | --- |
| Direct USB observation | 180.040 s, 176 snapshots; both device paths/numbers unchanged |
| Wi-Fi discovery | Three scans: 59, 61, 60 BSS entries; both 2.4 and 5 GHz observed |
| Bluetooth discovery | Three 30 s scans: 52, 58, 56 distinct observed addresses per scan |
| Radio coexistence | Each Wi-Fi scan ran during Bluetooth discovery; final HCI RX/TX errors 0/0 |
| IMU/servo concurrent run | 60.684 s during radio tests |
| IMU sampling | 3,000/3,000 fresh samples; effective 49.735 Hz; no duplicate counters or raw saturation |
| IMU scheduling | 14 period overruns; p99 interval 30.026 ms, maximum 49.981 ms; no I2C transaction failure |
| Servo communication | Exactly IDs 10–14, 20–24, 30–34; 4,335/4,335 PING + position READ pairs successful |
| Servo frame validation | 9,075 response frames passed ID, length, checksum and zero-status checks |
| Servo state | Before/after: all mode 4, torque disabled, EEPROM locked, fault 0, moving 0 |
| Servo telemetry | Final temperatures 32–36 degrees C; reported supply 8.2–8.5 V |
| Kernel retest window | No USB disconnect/reset, warning, bug, call trace or selected firmware/command-timeout error |

No servo movement or persistent writes were requested by the test. In particular,
ID 11 returned raw position 4097, outside the probe's guarded single-turn motion
range; successful protocol reads do not establish calibrated joint positions or
permission to command that position. IMU sensor-frame accuracy/mounting calibration,
attitude fusion, servo mechanics, Wi-Fi association/DHCP/traffic, and Bluetooth
pairing/GATT/audio remain outside this check. `robotd` still runs FakeIo.

Startup included one `0bda:1a2b` DISK -> `0bda:b851` WLAN re-enumeration before the
test. This differs from the earlier recurring hub loss. The board clock also moved
back by eight hours during boot. The first collector's ISO `journalctl --since`
argument was rejected; its failed collection report is retained. Kernel evidence
was successfully recollected using the current boot ID and monotonic timestamps,
covering 168.580–428.266 s after boot (4,978 messages), excluding that startup event.
The corrected `final-summary.json` passes; no hardware test failures were hidden by
this collection correction.

Evidence on Mac: `tmp/ax-reconnect-20261111/`; on AX:
`/root/axeva_fw/tmp/ax-reconnect-20261111/`. `wireless-check.py` and `hardware/run.py`
record the commands; `hardware/analyze.py` validates protocol/sampling data;
`finalize.py` performs the monotonic kernel check. Raw reports, boot/USB logs and the
status-verifier output are retained under these ignored directories. This bounded
reboot/direct-connection result does not establish long-term reliability or prove
the root cause of the earlier hub/OS stall.
