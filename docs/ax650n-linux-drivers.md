# AX650N Ubuntu 驱动安装指南：USB 串口、Wi-Fi 与蓝牙

命名说明：本文工程名和示例路径已统一为 Axeva。历史日志及既有板端目录仍以各自
原始 manifest 为准；本地仓库改名不会自动迁移板端文件。
改名前 Mac 侧的 `tmp/` 原始证据现位于仓库外的
`../axeva_fw_archive/pre-rename-20261111/tmp/`，历史记录中的目录以该归档根目录查找。

整理日期：2026-11-11。适用于本次实际调通的 AX650N Demo + Ubuntu 22.04.5 +
Linux 5.15.73（aarch64）。本文将已执行的操作整理成安装、验证和排障流程；
完整测试过程保留在 [AX650N 实机记录](ax650n-hardware.md)。

**现有开发板已经完成这三类驱动的安装，不需要重复执行安装步骤。**
下文用于同版本系统的重建与维护。手工示例目录为 `tmp/ax-linux-drivers/`，
统一工具默认使用 `tmp/ax-drivers/`；
历史测试使用的目录名、散列和验证范围见末尾记录。更换内核、板卡或 USB 型号后，应重新核对兼容性。

阅读入口：[构建前提](#prerequisites) · [源码准备](#sources) · [USB 串口](#usb-serial) ·
[Wi-Fi](#wifi) · [蓝牙](#bluetooth) · [原生 UART1](#native-uart) ·
[排障](#troubleshooting) · [更新与回退](#maintenance) · [验证记录](#evidence)

最新复测（13:21）：用户改用 USB-A/Type-C 转接线并重启后，AX900 直接挂在 USB 总线，
中间不再经过扩展坞。三类驱动自动加载；180.040 秒观察无重枚举/断连，三轮 Wi-Fi/蓝牙
并发扫描及 IMU/15 舵机通信均通过。新 IP 为 `10.126.19.156`。
12:01–12:03 的旧扩展坞断连记录仍保留；此次结果不能证明其根因或长期稳定性。
详见[直连与重启复测](ax650n-hardware.md#direct-usb-connection-and-reboot-retest-2026-11-11-1321-cst)。

## 已纳入版本管理的构建工具

本次提交包含 [驱动目录与来源锁](../drivers/ax650n/README.md) 和
[ax-drivers.py](../scripts/ax-drivers.py)。CH341 源码直接在 Git 中；绿联 Wi-Fi/BT
原厂包按固定 SHA-256 获取，也可传入离线归档。新 checkout 不再依赖本机旧 `tmp/`
里的临时 Python 安装脚本。下文手工命令仍用于解释各阶段和故障定位。

在项目根目录准备源码（Mac 或 AX，二选一）：

```bash
python3 scripts/ax-drivers.py prepare --archive tmp/ax-wifi-20261111/UGREEN_CM845-75109_V1.1.zip
# 缓存不存在时显式下载固定版本：
# python3 scripts/ax-drivers.py prepare --download
```

将 `scripts/ax-drivers.py`、`drivers/ax650n/` 和原厂 ZIP 按相同项目布局复制到 AX，
在 AX 项目根目录执行准备后，使用匹配内核的 headers 构建并安装：

```bash
python3 scripts/ax-drivers.py build
python3 scripts/ax-drivers.py install --dry-run
python3 scripts/ax-drivers.py install
python3 scripts/ax-drivers.py verify
```

已有模块若正在运行且文件与新产物不同，安装器会在改写系统文件之前停止，要求先安排
目标模块的使用者退出和卸载；不会自动中断当前工作的链路。`install` 不替用户开启无线、
清除 rfkill 或修改网络连接，激活流程见第 7、8 节。激活后可运行
`python3 scripts/ax-drivers.py verify --scan` 做有限时长扫描；不配对或连接设备。
`--driver ch341|wifi|bt` 可单独处理一个组件。所有产物和日志仍留在项目 `tmp/`。

## 1. 当前安装结果与软件分层

| 功能 | 硬件 / USB VID:PID | Linux 驱动 | 设备接口 | 已验证结果 |
| --- | --- | --- | --- | --- |
| USB 转 UART | WCH CH340/CH341 系列适配器，`1a86:7523`，本次版本寄存器 `0x31` | `ch341.ko` | `/dev/ttyUSB0` | 15 只 HD-1910 通信；模块卸载/重载后复测通过 |
| Wi-Fi | 绿联 AX900 CM845-75109，RTL8851BU，`0bda:b851` | `8851bu.ko`，USB driver 名 `rtl8851bu` | `wlan0` | 2.4/5 GHz 热点扫描；扩展坞独立供电后约 96 秒无断连 |
| 蓝牙 | 同一只 AX900 的 Bluetooth USB interfaces | `rtk_btusb.ko` + 两个固件文件 | `hci0`，BlueZ / D-Bus | 控制器启用、30 秒发现扫描、与 Wi-Fi 同时扫描 |
| AX 原生 UART1 | AX650N UART1，非 USB 设备 | 系统已有串口控制器驱动 + pinmux / DTB | `/dev/ttyS1` | 内部回环及 AX TX → Mac 接收通过；直接连接舵机未打通 |

设备序号是本次实测值。增加 USB 串口或无线设备后，`ttyUSB0`、`wlan0`、`hci0`
可能变化，应通过 USB ID 和 sysfs 绑定确认实际对象。

数据经过的层次如下：

```text
HD-1910 协议（Rust servo-probe）
  → Linux serialport / termios → /dev/ttyUSB0 → ch341.ko
  → WCH UART → 扩展板半双工电路 → HD-1910

NetworkManager / iw → cfg80211 → 8851bu.ko → AX900 Wi-Fi
BlueZ / bluetoothctl → Linux Bluetooth core → rtk_btusb.ko → AX900 Bluetooth
                                                     ↳ 加载 rtl8851bu_fw / config
```

这里的 `.ko` 是 Linux 内核模块；HD-1910 的报文构造、校验、寄存器操作仍在 Rust
用户态实现。固件文件是蓝牙控制器启动时加载的数据，不是 Rust 库。
`axeva-core` / `robotd` 没有因此链接 AX 专用 C 库，也没有新增 Wi-Fi/蓝牙业务服务。

构建方式也分开：Rust 程序继续在 Mac 交叉编译；这次三个 `.ko` 都在 AX 上，
使用与运行内核匹配的 headers 原生编译。CH341 原始来源是 SDK 内的标准 Linux 源文件，本次已连同许可纳入 `drivers/ax650n/ch341/`；
重建三个 USB 驱动及 Rust 程序均不需要 SDK。原生 UART1 离线 DTB 签名工具仍单独依赖 SDK。

## 2. 硬件连接与供电

### 2.1 WCH → 舵机扩展板

本次正常通信的接法：

| WCH 引脚 | 扩展板原理图引脚 | 含义 |
| --- | --- | --- |
| TX（3.3 V 逻辑） | H4-2 / TX0 | 输入扩展板的发送及方向控制电路 |
| RX | H4-1 / RX0 | 接收扩展板接收缓冲器的输出 |
| GND | H3-2 / GND | 共地 |

扩展板独立供电，本次使用约 8.4 V；WCH 的 USB 插在 AX 上。
使用该路径时，AX 原生 UART1 的 TX/RX 与扩展板断开。
H4 的 TX0/RX0 是控制器视角，不能机械套用“TX 一律接标成 RX 的针脚”。
针号是原理图编号，不是照片上的左右顺序。改线前关闭扩展板电源并断开 USB。

### 2.2 AX900 → Type-C 扩展坞

本次接法：AX Type-C Host → **独立供电的扩展坞** → AX900。
USB ID `0bda:b851` 表示已枚举成无线设备；本次无线部分工作于 USB High-Speed（480 Mbps）。

没有独立供电时，开启 Wi-Fi 后整个 USB 2/3 扩展坞约每 19 秒断开并重枚举，
并非只有 `wlan0` 消失。卸载 Wi-Fi 模块观察 60 秒、加载模块但关闭 Wi-Fi 观察 40 秒，
设备号均稳定；给扩展坞供电后，开启 Wi-Fi 扫描也稳定。
这支持负载下供电不足的判断，但未测量供电轨动态电压/电流，不能据此确定具体电气故障点。
**复用当前接法时保持扩展坞独立供电。**

<a id="prerequisites"></a>

## 3. AX 上的构建前提

以下 AX 命令以 root 执行。它们只适用于明确匹配的 `5.15.73` 系统。

```bash
set -eu
uname -a
test "$(uname -m)" = aarch64
test "$(uname -r)" = 5.15.73
readlink -f /lib/modules/5.15.73/build
test -s /lib/modules/5.15.73/build/Module.symvers
```

运行内核的 `/proc/config.gz` 是压缩文件；用下面这段检查解压后的配置一致性：

```bash
python3 - <<'PY'
import gzip
from pathlib import Path
running = gzip.decompress(Path('/proc/config.gz').read_bytes())
headers = Path('/lib/modules/5.15.73/build/.config').read_bytes()
assert running == headers, 'headers 配置与当前内核不一致，停止构建'
print('running config matches headers')
PY
```

本次 build 链接指向 `/usr/src/linux-headers-5.15.73`，其 `.config` 与运行内核一致，
并已有 `Module.symvers` 和生成的头文件。仅下载同名 `linux-headers` 包，或仅复制
`.config`，不能代替本 BSP 的 prepared headers；普通 Ubuntu generic 内核的头文件也不适用。
版本字符串、配置、生成头文件、导出符号及必要的符号版本必须与目标内核匹配。

所用工具已在这块板上具备：`gcc`、`make`、`bc`、`python3`、`unzip`、`kmod`
（`modinfo/modprobe/depmod`）、`lsusb`、`nmcli`、`iw`、`rfkill`、`bluetoothctl`、`btmgmt`、`hciconfig`。
新镜像若缺工具，先补相应 Ubuntu 软件包；BlueZ/NetworkManager 的安装与启用需要结合该镜像已有网络配置。

关键内核配置的已知状态：

| 配置 | 本次运行内核 | 含义 |
| --- | --- | --- |
| `CONFIG_USB_SERIAL` | `y` | USB 串口核心已有 |
| `CONFIG_USB_SERIAL_CH341` | 未启用 | 本次补装外部 `ch341.ko` |
| `CONFIG_WIRELESS/CFG80211/CFG80211_WEXT/RFKILL/WLAN` | 均为 `y` | Wi-Fi 基础设施已有 |
| `CONFIG_BT/BT_BREDR/BT_LE` | 均为 `y` | 蓝牙核心、经典蓝牙、BLE 已有 |
| `CONFIG_BT_HCIBTUSB` | 未启用 | 本次使用厂商 `rtk_btusb.ko` |
| `CONFIG_BT_RFCOMM/BT_BNEP/BT_HIDP` | 均未启用 | 安装 USB 驱动不会补齐这些协议 |

原生 GCC 为 11.4，内核编译器为 GCC 9.2.1，因此构建记录包含编译器差异警告。
模块加载和下文有限范围测试通过，不等于完整的内核兼容性认证。

<a id="sources"></a>

## 4. Mac 准备可追溯的源码并传到 AX

来源：

- CH341：`ax_sdk/kernel/linux` 的提交 `17ea399b0154abe05f42b32a6a5caa9d6fc7cac7`，
  路径 `linux-5.15.73/drivers/usb/serial/ch341.c`，未修改。
- Wi-Fi/BT：同一份 [绿联 CM845-75109 官方包](https://www.lulian.cn/download/213.html)，
  `UGREEN_CM845-75109_V1.1.zip`，20,454,478 字节。
- 操作参考：[AX USB Wi-Fi/BT 文档](https://wiki.aixin-chip.com/pages/viewpage.action?pageId=244804196)。
  实际使用的是公开的绿联原厂包，未声称它与 Wiki 附件逐字节一致。

Mac 执行；`AX_SSH` 是本次地址，DHCP 变化后需替换为板子的实际地址：

```bash
set -eu
cd /Users/lyj/Desktop/nn/axeva_fw
AX_SSH=root@10.126.20.146
stage="$PWD/tmp/ax-linux-drivers"
mkdir -p "$stage/ch341"
cp drivers/ax650n/ch341/ch341.c drivers/ax650n/ch341/Makefile \
  drivers/ax650n/ch341/LICENSE "$stage/ch341/"

cached_zip="$PWD/tmp/ax-wifi-20261111/UGREEN_CM845-75109_V1.1.zip"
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

校验失败应停下核对来源/版本，不要直接替换预期散列。该流程没有在 SDK 中切分支或写文件。
网络下载是缓存缺失时的重建路径；安装记录使用了已校验的原厂归档。

接下来在 AX 上统一准备工作区，之后的安装块在同一个 shell 顺序执行：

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

所有构建中间文件留在项目 `tmp/` 下。若该源码目录已有其他版本，另建工作目录，避免混合编译。

## 5. 安装前备份与加载规则

更换已有模块/固件时先备份，并记录哪些文件原先不存在：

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

下文 `modprobe` 用于首次加载。**替换磁盘上的 `.ko` 不会自动替换内存中已经加载的模块。**
更新运行中的模块应先停止使用者、确认没有业务连接，再定向卸载/加载并复验；
USB 串口被打开时不要强制卸载。下文不包含自动重启、整机刷写或总线复位。

<a id="usb-serial"></a>

## 6. CH341 USB 串口：构建、安装、读舵机

AX 执行：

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

预期看到 CH341 转换器绑定和 `ttyUSB0`。只在 `lsusb` 里看到设备、但没有 `ttyUSB*`，
只能证明 USB 枚举成功；还要检查模块、USB ID 匹配与绑定。

验证实际绑定：

```bash
readlink -f /sys/class/tty/ttyUSB0/device/driver
udevadm info --query=property --name=/dev/ttyUSB0
```

本次 sysfs driver 名为 `ch341-uart`，模块名为 `ch341`，两者并不相同。
通信参数为 **1,000,000 baud、8N1、无流控**。

复用当前已部署的 Rust probe，先做只读检查：

```bash
probe_dir=/root/axeva_fw/tmp/ax650n-20261110
"$probe_dir/servo-probe" --port /dev/ttyUSB0 --baud 1000000 --id 30 --read-position
"$probe_dir/servo-probe" --port /dev/ttyUSB0 --baud 1000000 --scan
```

预期 ID 为 `10–14、20–24、30–34`。PING/READ 回复状态应为 0。
这些命令不启用扭矩、不设置目标位置。串口有有效回复不能代替机构限位、零位和运动验证。

新镜像没有该历史 probe 目录时，在 Mac 项目根目录运行
`scripts/deploy-probes.sh root@<实际IP>`；它会构建、上传、核对 SHA-256 并输出新的部署目录。
据其输出设置 `probe_dir`，不要假定每次都部署到上面的历史路径。

<a id="wifi"></a>

## 7. AX900 Wi-Fi：构建、安装、扫描

AX 执行：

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

固件已嵌入该 Wi-Fi 构建（`CONFIG_FILE_FWIMG=n`），本次没有另外安装 Wi-Fi 固件文件。
蓝牙的 `rtl8851bu_fw` 不属于 Wi-Fi 驱动。若无线被软件关闭，可运行 `nmcli radio wifi on`。

```bash
nmcli device wifi list ifname wlan0 --rescan yes
iw dev wlan0 link
ip route
```

启用无线后首次立即查询曾返回空列表，等待一轮扫描完成后再查；不能把“命令退出 0、列表为空”
写成已成功发现热点。若 `wlan0` 本身反复消失，则优先检查 USB 断连与扩展坞供电。

**扫描成功不等于已经连接 Wi-Fi。** 本次没有配置 SSID/密码，没有测试 DHCP 或联网。
后续需要联网时，可交互执行下面的命令，在提示中输入密码，避免把密码写入 shell 历史：

```bash
nmcli --ask device wifi connect 'YOUR_SSID' ifname wlan0
```

这一步会创建网络连接并可能影响路由优先级；执行后检查 `ip route` 与 SSH 连通性。
本次驱动安装保持已有 Ethernet 默认路由，没有清空防火墙或删除网络配置。

<a id="bluetooth"></a>

## 8. AX900 蓝牙：模块、固件、异步初始化

AX 执行：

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

不要把 USB 型号的固件放成 UART 型号的 `rtl8851bs_*`，也不要放到本例驱动不请求的
`/lib/firmware/rtlbt/` 子目录。驱动源码为 PID `0xb851` 请求的就是上面两个文件名。

控制器注册、固件下载、BlueZ 发现和上电是异步过程。`hci0` 刚出现时，
`bluetoothctl` 仍可能显示 `No default controller available`；解除 rfkill 后立即再次请求上电，
也可能暂时返回 `org.bluez.Error.Busy`。先等待就绪，不必因此反复卸载模块。
下面这段有界等待适用于本例，既处理自动上电，也处理需要手动请求上电的情况：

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
    raise SystemExit('控制器尚未上电：检查 rfkill、固件和 bluetooth 服务日志')
PY
bluetoothctl list
btmgmt info
hciconfig -a
systemctl is-active bluetooth
systemctl is-enabled bluetooth
```

本板服务原本已 active/enabled；新镜像若没有开机启用，再执行 `systemctl enable bluetooth`。
预期 `hci0` 为 `UP RUNNING`，`Powered: yes`，rx/tx errors 均为 0。
驱动日志应能找到固件/config 加载、下载完成及 `Rtk patch end 0`。

有限时长发现测试：

```bash
bluetoothctl --timeout 30 scan on
bluetoothctl show
hciconfig -a
```

进程退出后确认 `Discovering: no`。本次发现测试没有配对、信任或连接任何附近设备。
扫描能看到设备广播不等于完成 GATT 通信、音频或文件传输。

**协议限制：** 当前内核未启用 RFCOMM / BNEP / HIDP。BlueZ 注册部分 profile 时出现
`Protocol not supported (93)` 的 RFCOMM 服务端错误；蓝牙串口 SPP 因此不可用。
这些错误与 USB 固件加载成功、BLE 扫描正常可以同时存在。以后需要具体 profile 时，
应按用途补充相应内核/用户态支持并验证，而不是重装同一个 USB 驱动。

<a id="native-uart"></a>

## 9. AX 原生 UART1 与 USB 串口的区别

| 项目 | AX 原生 UART1 | WCH USB-UART |
| --- | --- | --- |
| 节点 | `/dev/ttyS1` | 本次 `/dev/ttyUSB0` |
| 使能关键 | DTB status、pinctrl、已有 UART 控制器驱动 | USB 枚举、`ch341.ko` 绑定 |
| 实物电平 | AX J21 UART1 是 1.8 V | 本次适配器已测得 3.3 V 逻辑 |
| 与舵机结果 | 直接接扩展板未打通 | 15 只通信通过 |
| 已验证 UART1 能力 | 内部回环；AX TX → WCH RX → Mac 的 100 帧、27,900 字节逐字节一致 | 完整舵机 PING/READ 路径 |

AX650N 管脚映射：TXD = BH26 / GPIO0_A28 / J21-2；RXD = BF26 / GPIO0_A29 / J21-1。
UART1 使用 `/soc/ax_uart@2017000`，控制器 MMIO 为 `0x02017000`。
出现 `/dev/ttyS1` 本身不证明已使能，可只读检查：

```bash
tr -d '\000' < /sys/firmware/devicetree/base/soc/ax_uart@2017000/status
cat /proc/tty/driver/serial
```

本次更新后 status 为 `okay`，UART1 报告 `16550A`。
使能片段在 [uart1-enable.dtsi](../boards/ax650n/uart1-enable.dtsi)，
离线镜像准备工具在 [prepare-ax-uart1.py](../scripts/prepare-ax-uart1.py)。
工具以本板原始 DTB 分区备份为输入，验证/修改/签名候选镜像，不会自动连接或写板。
具体备份、签名、属性比较和写入验证见 [实机记录](ax650n-hardware.md)。
设备树安装不是 `modprobe` 操作，不能把旧板分区号和签名镜像无条件复制到另一块板。

要把原生 UART1 接到扩展板，需要 TX/RX 两个方向正确的 1.8↔3.3 V 电平转换，
再按 AX TX → H4-2/TX0、AX RX ← H4-1/RX0 接线。I²C 的 U28 电平转换不覆盖 UART1。
UART1 的外部发送测试不证明 AX 接收路径、3.3 V 耐受性或舵机半双工通信已经合格。

<a id="troubleshooting"></a>

## 10. 常见问题定位

| 现象 | 先检查什么 | 本次经验 / 判断边界 |
| --- | --- | --- |
| `lsusb` 都没有设备 | Host 模式、USB 线、扩展坞及供电 | 尚未到具体驱动绑定阶段 |
| AX900 显示 `0bda:1a2b` / DISK | 是否仍在安装盘模式，查看 modeswitch 日志和厂商说明 | 本次系统自动切换到 `0bda:b851`；未手动运行切换工具 |
| `1a86:7523` 存在但无 `ttyUSB*` | `modinfo ch341`、绑定和 `dmesg` | 本次原因是缺 CH341 模块 |
| 设备节点存在但舵机读不到 | 接线、共地、供电、1 Mbps/8N1、重复 ID | 本次修正接线后同一驱动和 Rust 程序立即正常 |
| Wi-Fi 开启后整个 hub 周期断连 | `journalctl -k` 中的 USB disconnect、两条 USB 总线、供电 | 加独立供电后恢复；不是只看 Wi-Fi 扫描超时 |
| `modprobe` 报 Invalid module format / Unknown symbol | `uname -r`、vermagic、headers、Module.symvers、内核日志 | 不能用强制加载掩盖 ABI 不匹配 |
| `No default controller available` | `hci0`、绑定、固件日志、BlueZ 就绪 | 刚加载后先有界等待 |
| 蓝牙 Blocked / Busy | `rfkill list`、初始化/上电是否仍在进行 | 本次解除 soft block 并等待后恢复 |
| 蓝牙 request_firmware 失败 | 两个文件名、路径、权限、包版本 | 本例位于 `/lib/firmware/` 根目录 |
| 蓝牙扫描正常但 SPP/部分服务失败 | `CONFIG_BT_RFCOMM` 等具体协议支持 | 基础驱动就绪不代表全部 profile 可用 |

常用观察命令：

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

## 11. 自动加载、更新与回退

三个模块已位于 `/lib/modules/5.15.73/extra/`，`depmod` 后，实际设备的 modalias
均能解析到对应模块。通常由设备枚举触发加载，不需要为这三个模块另写 systemd 服务。
这次没有新建 `modules-load.d` 或 blacklist 配置。

已验证 CH341 的模块卸载/重载和重载后的 15 只舵机读回；Wi-Fi/BT 的正常加载与设备绑定通过。
2026-11-11 用户改为直连并重启后的复测，还确认了三类驱动自动加载、`ttyUSB0/wlan0/hci0`
恢复、rfkill 未阻断、蓝牙控制器已上电，随后 IMU/舵机通信和无线扫描通过。
Wi-Fi 自动连接仍未验证；模块自动加载、无线发现和 AP 连接是不同环节。

更新或回退时：

1. 保留当前工作的有线管理通路，停止使用目标设备的程序；确认业务不会被模块卸载打断。
2. 只卸载需要替换的模块，恢复安装前备份到原路径；原来不存在的新增文件按备份 manifest 处理。
3. 执行 `depmod -a 5.15.73`，加载目标模块，再做对应只读/发现验证。
4. 内核升级后为新内核重新构建，不直接把旧 `.ko` 复制过去；保留旧模块及构建记录。

不需要为了回退一个 USB 模块去重刷 rootfs、DTB 或清空整个模块目录。
固件可能被其他同型号设备共用，恢复/移除前应确认使用关系。

<a id="evidence"></a>

## 12. 验证记录、版本和证据位置

下列结果来自 2026-11-11 的实机记录；最后一行为改接并重启后的最新复测。

| 项目 | 当次测量 | 尚未覆盖 |
| --- | --- | --- |
| 舵机初次 USB 验证 | 15 个 ID；150/150 次 PING+位置读成功；重载后 15/15 通过 | 全行程、承载运动与标定 |
| IMU + 舵机并发 | 60.683 s；3,000 个新鲜 IMU 样本；4,335/4,335 次舵机 PING+READ | 实时控制闭环；IMU 有 9 次调度超期，非 I²C 失败 |
| 独立供电 Wi-Fi | 95.953 s；三次 64/64/65 个 BSS；无新 USB 断连或内核告警 | AP 关联、DHCP、联网、吞吐和重启 |
| 蓝牙 + Wi-Fi | 30 s；65 个不同蓝牙地址；同时 Wi-Fi 47 个 BSS；HCI errors 0/0 | 配对、GATT 数据、音频、持续收发共存、重启 |
| 蓝牙期间外设复查 | QMI8658A 身份、ID 30 PING/位置读通过 | 不代表再次遍历全部 15 只 |
| 直连并重启复测 | 180.040 s 无 USB 变化；Wi-Fi 59/61/60 BSS，BT 52/58/56 地址；IMU 3,000 样本；15 舵机 4,335/4,335 次 PING+READ | 14 次 IMU 调度超期；未做舵机运动、无线关联/配对或长时间数据传输 |

BSS 数量不是去重 SSID 数；蓝牙地址可能包含随机/私有地址，不等于物理设备数量。
上述通信数据也不证明 `robotd` 已接入真实硬件闭环；其现有服务仍为 FakeIo。

版本与 SHA-256（下列 `.ko` 是当次二进制指纹；相同源码重建可能因工具链、路径等产生不同字节）：

| 文件 | 版本 / 来源 | SHA-256 |
| --- | --- | --- |
| `ch341.c` | Linux 5.15.73，提交见第 4 节 | `f66d070eab6235b8a5c7a06a283d2feecb8fa3d81bc1323c847c2d2cbf7bd410` |
| 绿联 ZIP | CM845-75109 V1.1 | `a5bbe1b14efecde42306c92cdc637b76de9df0e30b057f5b5dc6f445c0dff53b` |
| `ch341.ko` | 当次原生编译 | `45f91df11c8791de16a27121fe6ba7389ea00e4995a103c2f52ba4ea0d80a4ce` |
| `8851bu.ko` | `v1.19.10-95-gd09729e85.20241205` | `ebdf2df61dc7e2931be41f4296c107f7311e02e39e675b775cb3ac799b03b93f` |
| `rtk_btusb.ko` | `3.1.e237f31.20230921-183412` | `f95cd3821b8fcf49ba380ebdf614afff34ac9e8511976f794f71c87fac3c054c` |
| `rtl8851bu_fw` | 同包 USB 蓝牙固件 | `e6852868b550f5a3beb6a698bff45515c68dd2b8b11cec75f34fc64b86a9ff5e` |
| `rtl8851bu_config` | 同包 USB 蓝牙配置 | `2f9968b88d3f434fd67ffa00387fb7eaf0f04e2f9d04e6c5e22f39d359a53c4a` |

原始证据在 Mac 项目 `tmp/`，相应记录也保存在 AX `/root/axeva_fw/tmp/`：

| 目录 | 主要内容 |
| --- | --- |
| `ax-ch341-20261111/` | 源码来源、配置对比、build.log、ch341.ko、安装和绑定结果 |
| `ax-usb-servo-rewired-20261111-102755/` | 全 ID 扫描、150 次读回、模块重载后验证 |
| `ax-imu-servo-20261111-103840/` | 约一分钟的 IMU/舵机并发原始数据和统计 |
| `ax-wifi-20261111/` | 原厂 ZIP、构建/安装记录、USB 供电对照、final-summary.json |
| `ax-bt-20261111/` | 原厂源码/固件、构建/安装记录、异步就绪处理、scan log、summary.json |
| `ax-reconnect-20261111/` | 直连重启、180 秒 USB/无线观察、IMU/15 舵机复测、按单调时间核对的内核日志 |
| `ax650n-uart1/`、`ax-uart-to-mac-20261111/` | 原生 UART1 DTB 与外部 TX 测试证据 |

`tmp/` 被 `.gitignore` 排除，不随 Git 克隆传递；不要把以上路径当成仓库自带的二进制包。
源码出处、校验值、构建和安装步骤已经写入本文，因此新 checkout 可以按来源重新准备。
需要保留现场二进制或完整原始日志时，另行归档这些目录；无线扫描日志包含附近设备标识，
不应为整理文档而把它们批量加入 Git。仓库文档不保存 SSH 或 Wi-Fi 密码。
