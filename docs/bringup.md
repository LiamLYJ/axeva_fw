# AX IMU + HD-1910 bring-up

板端 USB 串口、Wi-Fi 和蓝牙的独立安装流程见 [AX650N 驱动安装指南](ax650n-linux-drivers.md)。
该指南包含源码、内核匹配、安装与验证命令；本文聚焦 Rust 构建与运行。

## 当前工程

工作区包含 `crates/axeva-core` 和 `crates/robotd` 两个 Cargo package，由根目录的
`Cargo.toml` 统一管理。`axeva-core` 提供一个库 crate；`robotd` 提供平台传输库及
`robotd`、`imu-probe`、`servo-probe` 三个可执行 crate。库调用发生在进程内。
`robotd` 主程序当前通过 `RobotIo` 读取 FakeIo 数据；
`Devices<I, S>` 将独立的 `Imu` 与 `ServoBus` 实现组合起来，不要求它们共享串口。
采样不会发位置或扭矩命令。库的写接口先检查非有限值和关节范围，再交给舵机后端。

关节模型取自相邻的 `axeva`：14 个 HD-1910，不含嘴部关节。
顺序是 MJCF 中的 actuator 顺序；将来接策略时还要核对训练框架导出的张量顺序。
`HOME_POSITION` 和限位都是仿真基线，尚未完成实物零位、方向、行程校准。
`1910_m6.json` 是 BAM 动力学参数，不是串口寄存器表；其中 `sts3215` 不能作为驱动选择依据。

## Mac → AX 的构建

2026-11-02 经 SSH 确认目标板是 Ubuntu 22.04.5、aarch64、glibc 2.35。
本项目固定采用 Linux 标准设备接口，不使用 AX 专用用户态 C 库，也不引入 AX SDK 头文件或链接路径。
交叉编译由 Zig 提供 GNU 链接环境，构建不需要 `ax_sdk` 目录，不编译 SDK 内核或 rootfs。
此前读取 SDK 内的 Ubuntu 镜像仅用于核对系统兼容性，SDK 不是固件的构建或运行依赖。

硬件接入由 Rust 驱动实现协议，使用板上 Linux 内核暴露的标准接口：

- HD-1910：通过 `/dev/tty*` 串口节点和 termios 配置 UART，再收发舵机协议报文。
- IMU：当前 QMI8658A 使用 `/dev/i2c-0` 的 i2c-dev 接口，地址默认 `0x6a`。仓内尚无 SPI 传输实现。

这些接口以板上内核、设备树和引脚配置已正确提供设备节点为前提。
Rust 标准库或 Rust 驱动 crate 对 Linux 系统调用、ioctl、libc 的使用属于通用系统接口；
它们不要求 AX 专用用户态库。AX 板在这里承担标准 Linux ARM64 运行平台的角色。

前提：Apple Silicon Mac、Xcode Command Line Tools、`rustup`、`uv`。

```sh
scripts/setup-mac.sh
scripts/build-ax.sh
# 依赖已缓存后可离线重建：
scripts/build-ax.sh --offline
```

工具版本由 `rust-toolchain.toml` 和 `scripts/requirements-build.txt` 固定。
Zig 和 cargo-zigbuild 放在项目 `.tools/ax-build/`，临时文件及缓存放在项目 `tmp/`。
`build-ax.sh` 会检查产物为 Linux ARM64 ELF、正确动态加载器、glibc 需求不超过 2.35。
构建末尾自动调用 `scripts/verify-ax.py`，只解析 ELF 文件，列出动态库依赖，
检查 AArch64、`/lib/ld-linux-aarch64.so.1` 和 GLIBC 上限。它不会执行 ARM 程序，
也不验证板端动态库是否齐全或硬件是否正常。

三个产物统一位于 `target/aarch64-unknown-linux-gnu/release/`：
`robotd`、`imu-probe`、`servo-probe`。

<a id="probe-deployment"></a>

## 独立 probe 与姿态入口部署

先将本仓以相同布局放到板端 `/root/axeva_fw/`，确保脚本和 `calibration/` 来自同一版本。
`init_stand_switch.py` 默认读取项目 `bin/` 中的 `servo-probe` 和 `imu-probe`；
`servo-status-audit.py` 也固定使用该位置。更新前先停止姿态控制并确认舵机卸力。

在 Mac 仓库根目录运行：

```sh
scripts/deploy-probes.sh root@BOARD_IP
```

此脚本只将三个二进制和 `SHA256SUMS` 上传到板端新的
`/root/axeva_fw/tmp/deploy-probes.*` 目录，打印路径并校验；不启动程序或更新 `bin/`。
在 AX 上把下面的 `REPLACE_WITH_PRINTED_NAME` 替换为脚本输出的实际目录名，再执行：

```sh
cd /root/axeva_fw
probe_stage=/root/axeva_fw/tmp/deploy-probes.REPLACE_WITH_PRINTED_NAME
(cd "$probe_stage" && sha256sum -c SHA256SUMS)
mkdir -p bin
install -m0755 "$probe_stage/servo-probe" "$probe_stage/imu-probe" bin/
python3 scripts/init_stand_switch.py --target cycle --speed 16 --check
```

这是预检，不执行姿态动作；IMU 采样会配置易失性采样寄存器，舵机仅被读取。
回放和保持命令见[init/stand 指南](init-stand-switch.md)。
单独使用 `init_stand_switch.py --binary-dir <目录>` 可改用暂存目录里的两个 probe，
但不会改变脚本所加载的标定文件位置。


## 板上运行

```sh
./robotd --fake --ticks 100 --print-every 50
```

每条 JSON 包含 tick、经过时间、14 个关节的位置和 IMU 读数。FakeIo 的角速度为零、
加速度为 `[0, 0, 9.81]` m/s²、四元数为 `[1, 0, 0, 0]`；它不是实物测量或动力学仿真。
速度、电流未测量时输出 null。`--hz` 默认 50，范围 1–1000；`--ticks` 省略时持续运行。
这是普通 Linux 软实时采样，stdout 变慢也可能影响周期，尚不保证实时运动控制时序。

### systemd 服务

`crates/robotd/systemd/robotd.service` 把 robotd 注册为系统服务，ExecStart 固定 `--fake`；
实物驱动接入后需同步更新这一行。服务只启动采样循环，不带任何扭矩/位置命令，
启动进程不会让关节动作。

Mac 上一键构建并推送（板上以 root 走 SSH；将 `BOARD_IP` 替换为实际地址）：

```sh
scripts/deploy-ax.sh root@BOARD_IP
```

或手动分步：`scripts/build-ax.sh` 后把产物
`target/aarch64-unknown-linux-gnu/release/robotd` 和
`crates/robotd/systemd/robotd.service` 传到板上，再以 root 执行
`scripts/install-service.sh <binary> <unit>`。安装脚本会写入
`/usr/local/bin/robotd` 和 `/etc/systemd/system/robotd.service`，并
`systemctl enable --now robotd.service`（开机自启）。日常管理：

```sh
systemctl status robotd        # 状态
systemctl restart robotd       # 重新安装二进制后重启
journalctl -u robotd -f        # 采样 JSON 日志（每条记录都会 flush）
```

服务以 root 运行（实物驱动要访问串口/i2c/spi 设备节点），确定具体设备后再收紧到专用用户。

## 开发验证

```sh
cargo fmt --all --check
cargo test --workspace --locked
python3 scripts/check-model.py
```

Rust 单元测试在开发机上验证数学/接口，不连接硬件；交付程序仍由 AX 交叉构建脚本产生。
`check-model.py` 直接对照相邻 axeva 的 XML/Python 常量与 `crates/axeva-core/src/model.rs`，
不加载 MuJoCo 或训练依赖。可用 `--reference-root <路径>` 指定仿真仓。
`docs/model-source.json` 是导入时的模型来源记录，脚本没有读取它来选择运行文件；
其中历史硬件空值不代表当前尚未接入 IMU 或舵机。

## 实物接口与模型边界

独立 `imu-probe` 已在 AX 通过 Linux I²C 读取 QMI8658A；`servo-probe` 已通过
USB–UART 和经电平转换的原生 UART1 读取 15 只 HD-1910，并在支撑条件下执行示教回放。
其寄存器和协议实现已存在，剩余工作是将实物传输和单位转换统一接入
`Imu` / `ServoBus` / `RobotIo`；当前主程序 `robotd --fake` 尚未使用这些实物路径。

`calibration/init.json` 与 `stand.json` 保存的是编码器计数及预期偏移，部分关节已做
坐标重编号。这不等于建立了模型弧度与实物零位/方向的映射，也不等于标定了机械极限。
IMU 当前输出传感器轴下的数据；安装旋转、融合姿态、策略及自主平衡仍未接入。
硬件接线与历史验证见[AX650N 指南](ax650n-hardware.md)，
当前受支撑回放及其限制见[init/stand 指南](init-stand-switch.md)。
