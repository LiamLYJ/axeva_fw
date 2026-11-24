# AX650N Ubuntu USB serial, Wi-Fi, and Bluetooth

The supported baseline is Ubuntu 22.04.5 with Linux 5.15.73 on aarch64.
Check the USB chipset and the running kernel before proceeding. The AX900
RTL8851BU Wi-Fi and Bluetooth package is specific to the AX900. The AX300
uses AIC8800DC and provides Wi-Fi only. Its pinned sources and device rules
are under `drivers/ax650n/aic8800/`. See the [AX300 support scope](#ax300).
The installer below uses `wifi` and `bt` for the AX900. The AX300 build and
installation are handled separately.

The historical installation and scan results cover the tests described here.
USB devices have also re-enumerated periodically. External power, cables, and
wiring affect the results, and the root cause is still open. Verify driver
binding, access-point discovery, network traffic, Bluetooth discovery, and
pairing separately. See the [hardware guide](ax650n-hardware.md) for native
UART and I²C wiring.

## Build tools in the repository

The repository includes the [driver sources and manifests](../drivers/ax650n/README.md)
and [ax-drivers.py](../scripts/ax-drivers.py). Git contains the CH341 source.
The tool checks the UGREEN Wi-Fi and Bluetooth vendor archive against a pinned
SHA-256 and accepts an offline copy. A fresh checkout contains the installation
tool. The manual commands below document each step and help diagnose failures.

Prepare the sources from the project root on either Mac or AX.

```bash
python3 scripts/ax-drivers.py prepare --archive tmp/ax-drivers/UGREEN_CM845-75109_V1.1.zip
# Download the pinned release explicitly if it is absent from the cache.
# python3 scripts/ax-drivers.py prepare --download
```

Copy `scripts/ax-drivers.py`, `drivers/ax650n/`, and the vendor ZIP to AX in the
same project layout. From the project root on AX, prepare the sources, then
build and install them with headers that match the running kernel.

```bash
python3 scripts/ax-drivers.py build
python3 scripts/ax-drivers.py install --dry-run
python3 scripts/ax-drivers.py install
python3 scripts/ax-drivers.py verify
```

If a loaded module on disk differs from the new build, the installer stops
before writing system files. Schedule the programs using that module to stop
and unload it before trying again. Wireless activation, rfkill changes, and
connection settings are separate steps covered in sections 7 and 8. Once the
devices are active, `python3 scripts/ax-drivers.py verify --scan` runs a bounded
discovery scan without pairing or connecting to devices. Use
`--driver ch341|wifi|bt` to work on one component. Build products and logs go
under the project's `tmp/` directory.

<a id="evidence"></a>

## 1. Installation results and software layers

| Function | Hardware and USB VID:PID | Linux driver | Device interface | Verified results |
| --- | --- | --- | --- | --- |
| USB to UART | WCH CH340/CH341-series adapter, `1a86:7523`, version register `0x31` in this test | `ch341.ko` | `/dev/ttyUSB0` | Communicated with 15 HD-1910 servos, including a retest after unloading and reloading the module |
| Wi-Fi | UGREEN AX900 CM845-75109, RTL8851BU, `0bda:b851` | `8851bu.ko`, USB driver name `rtl8851bu` | `wlan0` | Discovered 2.4 and 5 GHz access points. The externally powered hub stayed connected for about 96 seconds |
| Bluetooth | Bluetooth USB interfaces on the same AX900 | `rtk_btusb.ko` plus two firmware files | `hci0`, BlueZ / D-Bus | Enabled the controller and ran a 30-second discovery scan, including simultaneous Wi-Fi discovery |
| AX native UART1 | AX650N UART1 through an external 1.8/3.3 V level shifter | System UART controller driver with pinmux and DTB configuration | `/dev/ttyS1` | Read all 15 IDs after level shifting and completed supported pose replay. See the [validation scope](ax650n-hardware.md#native-uart1-validation) |

Most USB installation and wireless discovery results are from 2026-11-11.
The native UART results include later checks. Interface numbers reflect the
recorded setup. Adding USB serial or wireless devices can change `ttyUSB0`,
`wlan0`, and `hci0`. Confirm the device by its USB ID and sysfs binding.

The data paths run through these layers.

```text
HD-1910 protocol (Rust servo-probe)
  → Linux serialport / termios → /dev/ttyUSB0 → ch341.ko
  → WCH UART → expansion board half-duplex circuit → HD-1910

NetworkManager / iw → cfg80211 → 8851bu.ko → AX900 Wi-Fi
BlueZ / bluetoothctl → Linux Bluetooth core → rtk_btusb.ko → AX900 Bluetooth
                                                     ↳ loads rtl8851bu_fw / config
```

The `.ko` files are Linux kernel modules. Rust userspace code builds and checks
HD-1910 packets and accesses the protocol registers. The Bluetooth controller
loads its firmware files at startup. `axeva-core` and `robotd` continue to use
standard Linux interfaces. These drivers provide device access for existing
Wi-Fi and Bluetooth services.

Cross-compile the Rust programs on Mac. Build the three `.ko` modules natively
on AX with headers matching the running kernel. The repository includes the
standard Linux CH341 source from the SDK and its license under
`drivers/ax650n/ch341/`. These Rust and USB driver builds are SDK-independent.
Offline native UART1 DTB signing still uses the SDK tools.

## 2. Wiring and power

### 2.1 WCH adapter to the servo expansion board

This wiring passed the communication test.

| WCH pin | Expansion board schematic pin | Function |
| --- | --- | --- |
| TX (3.3 V logic) | H4-2 / TX0 | Input to the expansion board transmit and direction-control circuit |
| RX | H4-1 / RX0 | Receives the output of the expansion board receive buffer |
| GND | H3-2 / GND | Common ground |

Power the expansion board separately. The test used about 8.4 V and connected
the WCH adapter to AX over USB. Disconnect native UART1 TX and RX from the
expansion board when using this path. The H4 labels TX0 and RX0 use the
controller's perspective. Follow the schematic pin numbers, since the physical
left-to-right order depends on how the board is viewed. Turn off expansion
board power and disconnect USB before rewiring.

### 2.2 AX900 through a Type-C hub

Connect the AX Type-C host to an **externally powered hub**, then attach the
AX900. USB ID `0bda:b851` identifies the wireless device after enumeration.
The tested wireless interface operated at USB High-Speed (480 Mbps).

With an unpowered hub, enabling Wi-Fi caused both the USB 2 and USB 3 parts of
the hub to disconnect and re-enumerate about every 19 seconds. Device numbers
stayed stable for 60 seconds with the Wi-Fi module unloaded and for 40 seconds
with the module loaded but Wi-Fi disabled. With external power, Wi-Fi scanning
also stayed stable. This points to insufficient power under load. Identifying
the electrical fault would require measuring the supply voltage and current
under load. **Keep the hub externally powered in this setup.**

<a id="prerequisites"></a>

## 3. Build prerequisites on AX

Run these AX commands as root on a system with a matching `5.15.73` kernel.

```bash
set -eu
uname -a
test "$(uname -m)" = aarch64
test "$(uname -r)" = 5.15.73
readlink -f /lib/modules/5.15.73/build
test -s /lib/modules/5.15.73/build/Module.symvers
```

The running kernel exposes its configuration as `/proc/config.gz`. Compare the
decompressed configuration with the headers as follows.

```bash
python3 - <<'PY'
import gzip
from pathlib import Path
running = gzip.decompress(Path('/proc/config.gz').read_bytes())
headers = Path('/lib/modules/5.15.73/build/.config').read_bytes()
assert running == headers, 'Kernel headers do not match the running kernel configuration. Stopping the build.'
print('running config matches headers')
PY
```

In the recorded setup, the build link pointed to `/usr/src/linux-headers-5.15.73`.
Its `.config` matched the running kernel, and it already contained
`Module.symvers` and generated headers. Use the prepared headers from the
matching BSP. A similarly named `linux-headers` package, `.config` alone, or
Ubuntu generic headers lack those guarantees. Match the target kernel's
version string, configuration, generated headers, exported symbols, and any
required symbol versions.

The board already had `gcc`, `make`, `bc`, `python3`, `unzip`,
`kmod` (`modinfo/modprobe/depmod`), `lsusb`, `nmcli`, `iw`, `rfkill`,
`bluetoothctl`, `btmgmt`, and `hciconfig`.
Install the relevant Ubuntu packages if a new image lacks those tools.
Install and enable BlueZ and NetworkManager according to the image's existing
network configuration.

The tested kernel had the following settings.

| Setting | Running kernel | Meaning |
| --- | --- | --- |
| `CONFIG_USB_SERIAL` | `y` | USB serial core was available |
| `CONFIG_USB_SERIAL_CH341` | Disabled | Installed external `ch341.ko` |
| `CONFIG_WIRELESS/CFG80211/CFG80211_WEXT/RFKILL/WLAN` | All `y` | Wi-Fi infrastructure was available |
| `CONFIG_BT/BT_BREDR/BT_LE` | All `y` | Bluetooth core, Classic Bluetooth, and BLE were available |
| `CONFIG_BT_HCIBTUSB` | Disabled | Used the vendor `rtk_btusb.ko` |
| `CONFIG_BT_RFCOMM/BT_BNEP/BT_HIDP` | All disabled | Each profile requires separate kernel support |

The native compiler was GCC 11.4, while the kernel was built with GCC 9.2.1.
The build logs therefore include a compiler mismatch warning. Module loading
and the limited tests below passed. Full kernel compatibility was outside the
scope of those tests.

<a id="sources"></a>

## 4. Preparing and transferring pinned sources from Mac

The sources used were as follows.

- CH341 comes unchanged from `linux-5.15.73/drivers/usb/serial/ch341.c` in `ax_sdk/kernel/linux` at commit `17ea399b0154abe05f42b32a6a5caa9d6fc7cac7`.
- Wi-Fi and Bluetooth both use the [official UGREEN CM845-75109 package](https://www.lulian.cn/download/213.html), `UGREEN_CM845-75109_V1.1.zip`, which is 20,454,478 bytes.
- The [AX USB Wi-Fi and Bluetooth guide](https://wiki.aixin-chip.com/pages/viewpage.action?pageId=244804196) is the operating reference. The recorded installation used the public UGREEN archive. Byte-for-byte equivalence with the wiki attachment was outside the scope of verification.

Run on Mac, replacing `BOARD_IP` with the board's actual address.

```bash
set -eu
cd /Users/lyj/Desktop/nn/axeva_fw
AX_SSH=root@BOARD_IP
stage="$PWD/tmp/ax-linux-drivers"
mkdir -p "$stage/ch341"
cp drivers/ax650n/ch341/ch341.c drivers/ax650n/ch341/Makefile \
  drivers/ax650n/ch341/LICENSE "$stage/ch341/"

cached_zip="$PWD/tmp/ax-drivers/UGREEN_CM845-75109_V1.1.zip"
if test -f "$cached_zip"; then
  cp "$cached_zip" "$stage/UGREEN_CM845-75109_V1.1.zip"
else
  curl --fail --location \
    --referer https://www.lulian.cn/download/213.html \
    --output "$stage/UGREEN_CM845-75109_V1.1.zip" \
    https://download.lulian.cn/2025-drive/UGREEN_CM845-75109_V1.1.zip
fi

cd "$stage"
shasum -a 256 -c <<'SHA'
f66d070eab6235b8a5c7a06a283d2feecb8fa3d81bc1323c847c2d2cbf7bd410  ch341/ch341.c
a5bbe1b14efecde42306c92cdc637b76de9df0e30b057f5b5dc6f445c0dff53b  UGREEN_CM845-75109_V1.1.zip
SHA
ssh "$AX_SSH" 'mkdir -p /root/axeva_fw/tmp/ax-linux-drivers'
scp -r ch341 UGREEN_CM845-75109_V1.1.zip \
  "$AX_SSH:/root/axeva_fw/tmp/ax-linux-drivers/"
```

If checksum verification fails, stop and check the source and version before
changing the expected hash. The procedure leaves the SDK checkout intact.
Download only when the local cache is missing the archive. The recorded
installation used a previously verified vendor archive.

Set up the working directory on AX, then run the following installation blocks
in order in the same shell.

```bash
set -eu
driver_root=/root/axeva_fw/tmp/ax-linux-drivers
mkdir -p "$driver_root/src" "$driver_root/build-tmp"
export TMPDIR="$driver_root/build-tmp"
cd "$driver_root"
sha256sum -c <<'SHA'
f66d070eab6235b8a5c7a06a283d2feecb8fa3d81bc1323c847c2d2cbf7bd410  ch341/ch341.c
a5bbe1b14efecde42306c92cdc637b76de9df0e30b057f5b5dc6f445c0dff53b  UGREEN_CM845-75109_V1.1.zip
SHA
unzip -q -n UGREEN_CM845-75109_V1.1.zip 'Linux/WIFI/*' 'Linux/BT/*' -d src
```

Keep build intermediates under the project's `tmp/`. If the source directory
already contains another version, use a separate working directory.

## 5. Backups and module loading

Before replacing a module or firmware file, back it up and record any files
that were absent.

```bash
backup="$driver_root/backup-$(date +%Y%m%d-%H%M%S)"
mkdir "$backup"
for f in \
  /lib/modules/5.15.73/extra/ch341.ko \
  /lib/modules/5.15.73/extra/8851bu.ko \
  /lib/modules/5.15.73/extra/rtk_btusb.ko \
  /lib/firmware/rtl8851bu_fw \
  /lib/firmware/rtl8851bu_config
do
  if test -e "$f"; then
    cp -a --parents "$f" "$backup/"
    printf 'present %s\n' "$f" >> "$backup/manifest.txt"
  else
    printf 'absent %s\n' "$f" >> "$backup/manifest.txt"
  fi
done
```

The `modprobe` commands below are for initial loading. A `.ko` already loaded
into memory stays there until unloaded. To update a running module, first stop
its consumers and confirm that no active connections depend on it. Then unload
and reload the specific module and verify it again. Close any open USB serial
ports before unloading their driver. This procedure covers module maintenance.
Reboots, system flashing, and bus resets are separate operations.

<a id="usb-serial"></a>

## 6. Building, installing, and testing CH341 USB serial

Run these commands on AX.

```bash
make -C /lib/modules/5.15.73/build \
  M="$driver_root/ch341" ARCH=arm64 CROSS_COMPILE= CC=gcc HOSTCC=gcc modules
modinfo "$driver_root/ch341/ch341.ko"
test "$(modinfo -F vermagic "$driver_root/ch341/ch341.ko" | xargs)" = \
  '5.15.73 SMP preempt mod_unload aarch64'
install -D -m0644 "$driver_root/ch341/ch341.ko" /lib/modules/5.15.73/extra/ch341.ko
depmod -a 5.15.73
modprobe ch341
udevadm settle --timeout=10
lsusb -d 1a86:7523
ls -l /dev/ttyUSB*
dmesg | tail -n 40
```

Expect the CH341 converter to bind and create `ttyUSB0`. If `lsusb` lists the
device while `ttyUSB*` is absent, USB enumeration succeeded. Check the module,
USB ID match, and driver binding next.

Check the actual driver binding.

```bash
readlink -f /sys/class/tty/ttyUSB0/device/driver
udevadm info --query=property --name=/dev/ttyUSB0
```

In this setup, sysfs lists the driver as `ch341-uart`. The module is named
`ch341`. Use **1,000,000 baud, 8N1, with flow control disabled**.

Use the deployed Rust probe for these read-only checks.

```bash
probe_dir=/root/axeva_fw/bin
"$probe_dir/servo-probe" --port /dev/ttyUSB0 --baud 1000000 --id 30 --read-position
"$probe_dir/servo-probe" --port /dev/ttyUSB0 --baud 1000000 --scan
```

Expect IDs `10–14`, `20–24`, and `30–34`, with status 0 in the PING and READ
replies. These commands leave torque and position targets untouched. Verify
mechanical limits, joint zeros, and motion separately.

If `bin/` is absent, follow the [probe deployment guide](bringup.md#probe-deployment)
or set `probe_dir` to the staging directory printed by `deploy-probes.sh`.
The deployment script leaves installation into `bin/` to the operator.

<a id="wifi"></a>

## 7. Building, installing, and scanning with AX900 Wi-Fi

Run these commands on AX.

```bash
cd "$driver_root/src/Linux/WIFI"
make -j4 all ARCH=arm64 CROSS_COMPILE= CC=gcc HOSTCC=gcc \
  KSRC=/lib/modules/5.15.73/build
modinfo ./8851bu.ko
test "$(modinfo -F vermagic ./8851bu.ko | xargs)" = \
  '5.15.73 SMP preempt mod_unload aarch64'
install -D -m0644 ./8851bu.ko /lib/modules/5.15.73/extra/8851bu.ko
depmod -a 5.15.73
modprobe 8851bu
udevadm settle --timeout=10
iw dev
nmcli device status
rfkill list
```

This Wi-Fi build embeds its firmware (`CONFIG_FILE_FWIMG=n`). The separate
`rtl8851bu_fw` file belongs to Bluetooth. If Wi-Fi is disabled in software,
run `nmcli radio wifi on`.

```bash
nmcli device wifi list ifname wlan0 --rescan yes
iw dev wlan0 link
ip route
```

In the recorded test, the first query immediately after enabling the radio
returned an empty list. Wait for a full scan and query again. A successful
scan should list access points. If `wlan0` itself repeatedly disappears,
check for USB disconnects and verify hub power first.

**These tests covered access-point discovery.** SSID and password configuration,
DHCP, and network connectivity were outside the scope of testing. To connect
later, run the command below interactively and enter the password at the
prompt so it stays out of shell history.

```bash
nmcli --ask device wifi connect 'YOUR_SSID' ifname wlan0
```

Creating the connection may affect route priority. Check `ip route` and SSH
connectivity afterward. The recorded driver installation preserved the existing
Ethernet default route, firewall, and network configuration.

<a id="bluetooth"></a>

## 8. AX900 Bluetooth modules, firmware, and initialization

Run these commands on AX.

```bash
cd "$driver_root/src/Linux/BT/usb/bluetooth_usb_driver"
make -j4 ARCH=arm64 CROSS_COMPILE= CC=gcc HOSTCC=gcc \
  KDIR=/lib/modules/5.15.73/build
modinfo ./rtk_btusb.ko
test "$(modinfo -F vermagic ./rtk_btusb.ko | xargs)" = \
  '5.15.73 SMP preempt mod_unload aarch64'
install -D -m0644 ./rtk_btusb.ko /lib/modules/5.15.73/extra/rtk_btusb.ko
install -D -m0644 "$driver_root/src/Linux/BT/rtkbt-firmware/lib/firmware/rtl8851bu_fw" \
  /lib/firmware/rtl8851bu_fw
install -D -m0644 "$driver_root/src/Linux/BT/rtkbt-firmware/lib/firmware/rtl8851bu_config" \
  /lib/firmware/rtl8851bu_config
depmod -a 5.15.73
modprobe rtk_btusb
udevadm settle --timeout=10
systemctl start bluetooth
rfkill list
rfkill unblock bluetooth
```

Use the two USB firmware filenames shown above in `/lib/firmware/`. These are
the files requested by the driver for PID `0xb851`. The UART variant uses
`rtl8851bs_*`, and this driver expects the USB files in the firmware root.

Controller registration, firmware download, BlueZ discovery, and power-up are
asynchronous. When `hci0` first appears, `bluetoothctl` may still report
`No default controller available`. Powering on immediately after clearing
rfkill can also briefly return `org.bluez.Error.Busy`. Give the controller
time to become ready before considering a module reload. This bounded wait
handles both automatic power-up and manual power-on requests.

```bash
python3 - <<'PY'
import subprocess
import time

for attempt in range(40):
    state = subprocess.run(['bluetoothctl', 'show'], capture_output=True,
                           text=True, timeout=5)
    if state.returncode == 0 and 'Powered: yes' in state.stdout:
        print(state.stdout)
        break
    if state.returncode == 0 and attempt in (4, 12, 24):
        result = subprocess.run(['bluetoothctl', 'power', 'on'], capture_output=True,
                                text=True, timeout=10)
        if result.returncode:
            print(result.stdout.strip())
    time.sleep(0.5)
else:
    raise SystemExit('Controller is still off. Check rfkill, firmware, and the Bluetooth service logs.')
PY
bluetoothctl list
btmgmt info
hciconfig -a
systemctl is-active bluetooth
systemctl is-enabled bluetooth
```

The service was active and enabled on this board. If a new image lacks boot
activation, run `systemctl enable bluetooth`. Expect `hci0` to report
`UP RUNNING`, `Powered: yes`, and zero RX and TX errors. Driver logs should
show firmware and configuration loading, download completion, and `Rtk patch end 0`.

Run a bounded discovery test.

```bash
bluetoothctl --timeout 30 scan on
bluetoothctl show
hciconfig -a
```

After the process exits, confirm `Discovering: no`. This test was limited to
receiving advertisements. Pairing, trusting, and connecting to devices, as
well as GATT, audio, and file transfer, require separate tests.

**Profile support.** The current kernel lacks RFCOMM, BNEP, and HIDP. BlueZ can
report `Protocol not supported (93)` when registering an RFCOMM server, which
keeps Bluetooth serial SPP unavailable. USB firmware can still load and BLE
scanning can work. For a specific profile, add and verify the required kernel
and userspace support.

<a id="native-uart"></a>

## 9. AX native UART1 and USB serial

| Item | AX native UART1 | WCH USB–UART |
| --- | --- | --- |
| Device node | `/dev/ttyS1` | `/dev/ttyUSB0` in this test |
| Enablement | DTB `status`, `pinctrl`, and the existing UART controller driver | USB enumeration and `ch341.ko` binding |
| Logic level | 1.8 V on AX J21 UART1 | 3.3 V measured on the adapter |
| Servo results | All 15 communicated and supported pose replay passed after level shifting and correcting the wiring | All 15 communicated |
| Validation scope | Internal loopback, external transmission, and subsequent full servo communication. See the [record](ax650n-hardware.md#native-uart1-validation) | Full servo PING/READ path |

AX650N pin mapping is TXD = BH26 / GPIO0_A28 / J21-2 and RXD = BF26 /
GPIO0_A29 / J21-1. UART1 uses `/soc/ax_uart@2017000` with controller MMIO at
`0x02017000`. Use the following read-only check to verify enablement after
`/dev/ttyS1` appears.

```bash
tr -d '\000' < /sys/firmware/devicetree/base/soc/ax_uart@2017000/status
cat /proc/tty/driver/serial
```

After the recorded update, the node status was `okay` and UART1 reported
`16550A`. The enablement fragment is
[uart1-enable.dtsi](../boards/ax650n/uart1-enable.dtsi). The offline utility
[prepare-ax-uart1.py](../scripts/prepare-ax-uart1.py) verifies, modifies, and
signs a candidate using a backup of the board's original DTB partition. It
operates locally. See the [UART1 DTB installation record](ax650n-hardware.md#uart1-dtb-installation-record)
for backup, signing, property comparisons, `fsync`, readback, and reboot.
Verify the target board's partition layout and signing requirements before
using an image from a different board. DTB installation is separate from
module loading with `modprobe`.

For a native UART1 connection, use appropriate 1.8↔3.3 V level shifting on
both TX and RX. Wire AX TX to H4-2/TX0 and AX RX to H4-1/RX0. The U28 level
shifter covers I²C only. After the external UART1 transmit test, verify the AX
receive path, voltage tolerance, and half-duplex servo communication separately.

<a id="troubleshooting"></a>

## 10. Troubleshooting

| Symptom | First checks | Recorded findings and scope |
| --- | --- | --- |
| No device in `lsusb` | Host mode, USB cable, hub, and power | Start with enumeration before checking driver binding |
| AX900 appears as `0bda:1a2b` / DISK | Check whether it is still in installer mode, and consult the modeswitch log and vendor instructions | The system switched automatically to `0bda:b851` in this test |
| `1a86:7523` appears without `ttyUSB*` | `modinfo ch341`, binding, and `dmesg` | The CH341 module was missing in this case |
| The device node exists but servo reads fail | Wiring, common ground, power, 1 Mbps/8N1, and duplicate IDs | Correcting the wiring restored communication with the same driver and Rust binary |
| The whole hub disconnects repeatedly after Wi-Fi is enabled | Check both USB buses for disconnect messages in `journalctl -k` and check power | External power helped during a limited observation period, but later re-enumeration still occurred. The cause remains unresolved |
| `modprobe` reports Invalid module format or Unknown symbol | `uname -r`, vermagic, kernel headers, `Module.symvers`, and kernel logs | Resolve the ABI mismatch before loading the module |
| `No default controller available` | `hci0`, binding, firmware logs, and BlueZ readiness | Wait for initialization with a bounded timeout after loading the module |
| Bluetooth is Blocked or Busy | `rfkill list` and whether initialization or power-up is still in progress | The device recovered after clearing the soft block and waiting |
| Bluetooth `request_firmware` fails | The two filenames, location, permissions, and package version | This driver expects the files in the root of `/lib/firmware/` |
| Bluetooth scanning works but SPP or another service fails | Profile-specific support such as `CONFIG_BT_RFCOMM` | Verify each required profile separately |

Use these commands to inspect the current state.

```bash
lsusb -t
lsmod | grep -E 'ch341|8851bu|rtk_btusb'
modinfo -F filename ch341
modinfo -F filename 8851bu
modinfo -F filename rtk_btusb
journalctl -k --since '5 minutes ago' --no-pager
journalctl -u bluetooth --since '5 minutes ago' --no-pager
nmcli device status
rfkill list
```

<a id="maintenance"></a>

## 11. Automatic loading, updates, and rollback

The three modules were installed under `/lib/modules/5.15.73/extra/`.
After `depmod`, each device modalias resolved to its module. Device enumeration
normally loads the modules. The recorded setup added neither a separate systemd
service nor entries in `modules-load.d` or a blacklist.

CH341 passed unloading, reloading, and readback from all 15 servos afterward.
Wi-Fi and Bluetooth module loading and driver binding also passed. On
2026-11-11, after switching to a direct connection and rebooting, all three
drivers loaded automatically, `ttyUSB0`, `wlan0`, and `hci0` reappeared, rfkill
was clear, and the Bluetooth controller was powered. IMU and servo communications
and wireless scans then passed. Automatic Wi-Fi association remains unverified.

For an update or rollback, follow these steps.

1. Keep the working wired management connection. Stop programs that use the target device and confirm that unloading the module is safe for current users.
2. Unload only the module being replaced. Restore the pre-installation backups to their original paths, and use the backup manifest to handle files absent before installation.
3. Run `depmod -a 5.15.73`, load the target module, and repeat the applicable read-only or discovery test.
4. After a kernel upgrade, rebuild for the new kernel. Retain the previous modules and build records.

Rollback of a USB module is local to the affected module and firmware files.
Before restoring or removing firmware, check whether another device of the
same model shares it.

<a id="ax300"></a>

## 12. AX300 and AIC8800DC sources and support scope

The replacement UGREEN AX300 provides Wi-Fi only. It uses its own driver and
firmware. The repository records the following pinned sources and mode-switch rule.

| Item | Current repository record |
| --- | --- |
| Source manifest | [`aic8800/sources.json`](../drivers/ax650n/aic8800/sources.json) |
| Vendor archive | `UGREEN_AIC-AX300_LinuxDriver_V1.7.zip`. See the manifest for its size in bytes and SHA-256 |
| Source directory in archive | `aic8800_linux_drvier` (vendor spelling) |
| Modules | `aic_load_fw`, `aic8800_fdrv` |
| Firmware directory in archive | `fw/aic8800DC` |
| Kernel baseline | Linux `5.15.73`, aarch64, with matching prepared headers and module ABI |
| Virtual disk and wireless USB IDs | `a69c:5722` / `a69c:88de` |

The udev rule [`70-axeva-ax300.rules`](../drivers/ax650n/aic8800/70-axeva-ax300.rules)
calls `/usr/bin/eject` when the matching whole-disk device is added. This switches
it to wireless adapter mode. Install the rule in the board's udev rules directory,
ensure `eject` is available, and reload the rules. Build kernel modules, install
firmware, and configure networking separately.

`scripts/ax-drivers.py` reads only the top-level `drivers/ax650n/sources.json`.
Both `--driver wifi` and `--driver bt` refer to AX900. To build and install AX300,
obtain the pinned vendor archive, verify its size and hash against the manifest,
and follow the vendor build instructions in the board's kernel environment.
The AX300 manifest supplies provenance and the mode switch rule. The vendor
source archive and automated AX300 installation are outside the current scope.

After periodic USB disconnects, verify the identity and continued enumeration
in `lsusb`, then check driver binding, the wireless interface, and scan results.
The AX300 is a Wi-Fi-only device. An absent `hci0` is expected for this adapter.
