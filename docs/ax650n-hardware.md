# AX650N UART1 and I2C0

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


## Build and check

Rust hardware access uses standard Linux UART/termios and I2C_RDWR. No AX-specific
C library is linked. `qmi8658.rs` handles sensor decoding and `linux_i2c.rs`
provides the Linux transport. `hd1910.rs` and `servo-probe` handle servo packets.

```sh
scripts/build-ax.sh --offline
scripts/deploy-probes.sh root@BOARD_IP
# On AX, cd to the deployment directory printed by deploy-probes.sh:
./imu-probe
./imu-probe --samples 150 --hz 50
./servo-probe --port /dev/ttyS1 --id 30 --inspect --read-position
```

The deployment script stages files directly in that directory, without a
`bin/` subdirectory. For the launcher's normal `bin/` layout, follow
[deployment](bringup.md#probe-deployment).

The QMI8658A is fixed inside the blue belly board; the yellow external board is
the UART level converter. Sensor output is in sensor axes; mounting rotation
and fused body orientation have not been calibrated. Stationary gyro bias has
been observed. Pose replay estimates a fresh bias before every run.

UART1 needs the enabled AX boot device tree (`boards/ax650n/uart1-enable.dtsi`).
`scripts/prepare-ax-uart1.py` prepares and verifies an image using the matching
SDK DTC/signing tools; it does not flash the board. Preserve the original image
before an independently authorized boot configuration change. A tty node alone
does not prove the pinmux or external wiring. External loopback can distinguish
AX/level-converter transport from expansion-board/servo issues.

Native UART1 is `/dev/ttyS1`; WCH USB serial is normally `/dev/ttyUSB*` on AX and
`/dev/cu.wchusbserial*` on Mac. They are different paths. Verify devices after
replugging. P1/P2/P3 share the servo bus; IDs must be unique across all branches.
The assigned groups are 10–14, 20–24 and 30–34. Torque activation is explicit.

## UART1 DTB installation record

This is the historical installation record from 2026-11-10, restored from
`9cd67a3:docs/ax650n-hardware.md`. It describes that board and boot image;
it is not a new hardware verification or a generic partition-flashing recipe.
The earlier record can be inspected from the repository root:

```sh
git show 9cd67a3:docs/ax650n-hardware.md
```

Image preparation ran on the Mac. Given the original full DTB partition backup,
the offline command was:

```sh
python3 scripts/prepare-ax-uart1.py \
  --sdk /Users/lyj/Desktop/nn/ax_sdk \
  --partition-backup tmp/ax650n-uart1/dtb-partition-original.bin
```

The helper verifies the original AX header, payload hash and RSA signature,
checks the SDK signing key matches, applies the UART1 fragment, compares the DTB,
and signs/verifies `tmp/ax650n-uart1-prepared/boot-uart1.signed.dtb`.
The recorded comparison preserved 2,541 nodes and checked 6,611 properties;
only UART1 `status`, `pinctrl-names`, `pinctrl-0`, and the TX/RX pin groups'
phandles changed. Signing keys remain in the SDK. This preparation is separate
from the Rust build; its `verification.json` explicitly reports `flashed: false`.

Installation was a separate, explicitly authorized board-side operation:

1. Preserve the original full `/dev/mmcblk0p6` partition (1,048,576 bytes;
   signed header before the FDT at offset `0x400`).
2. Write the signed candidate (197,252 bytes) to the beginning of that partition
   and synchronize the write. The original report says "partition and fsynced"
   (`fsync`); the one-off flashing command/source was not retained in this repository.
3. Read back the entire partition and compare it against the candidate followed
   by the unchanged trailing bytes from the original partition.
4. Reboot, confirm Linux 5.15.73 starts, and recheck the partition hash.
   The recorded UART1 registration was `16550A`, MMIO `0x02017000`, IRQ 37,
   with TX/RX assigned to `uart1_txd` / `uart1_rxd`.

Recorded SHA-256 values:

| Artifact | SHA-256 |
| --- | --- |
| Original full partition | `e478b1f6c0d0e9d99139246b578da21c0d2cc7a004c58676db1454afe44f5bc1` |
| Signed candidate | `65462c8ac2ab85544a3fcb8314859496fb5fe655ec5992c650333c3e2f431386` |
| Full partition after installation and reboot | `aa69d4cc95ff3d8ac5832172a161838da16d4381b4745cc3af3fa7e3f8c2264e` |

The historical evidence paths were Mac `tmp/ax650n-uart1/partition-install.json`
and `tmp/ax650n-uart1/serial-recovery.log`, with board backups/reports under
`/root/axeva_fw/tmp/uart1-20261110/`. These temporary artifacts are excluded from
Git; their continued existence has not been checked for this documentation update.
The repository contains the offline preparation helper, not an automated
write-partition-and-reboot script. A new installation must identify that board's
actual boot partition and preserve its own backup before any authorized write.

## Native UART1 validation

After the TX/RX routing, common ground and external 1.8/3.3 V translation were
corrected, native `/dev/ttyS1` read all 15 assigned IDs. Later supported motion
retests on 2026-11-20 completed a full 16x init/stand cycle and independently
confirmed all 15 torque/fault states zero, matching offsets and 150 fresh IMU
samples. A 32x trial stopped on the IMU direction guard; see the
[recorded conditions and limits](init-stand-switch.md).

These are historical results, not a live check of the present wiring. The
original DTB-installation stage only established UART registration/internal
loopback; external communication was validated afterward. Native UART1 uses the
system controller driver and does not require the CH341 USB module.

## Troubleshooting and scope

Historical UART tests read all 15 IDs successfully; other attempts failed after
power/wiring changes. Recheck power, common ground, translation and TX/RX routing
before interpreting all-ID silence as a driver error. Periodic USB enumeration
loss was also observed with both adapters/hubs; its physical cause remains
unresolved. Independent hub power helped some setups but is not proof of repair.
AX300 is Wi-Fi only; AX900 is a different Wi-Fi/BT device. See the
[driver guide](ax650n-linux-drivers.md) for matching modules and installation.

For current supported motion use [init/stand](init-stand-switch.md).
For status faults, read-only tracing and coordinate operations use
[servo diagnostics](servo-tools.md). Old IPs and chronological run directories
are not current device configuration.
