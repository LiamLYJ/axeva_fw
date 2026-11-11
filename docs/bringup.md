# AX IMU + HD-1910 bring-up

板端 USB 串口、Wi-Fi 和蓝牙的独立安装流程见 [AX650N 驱动安装指南](ax650n-linux-drivers.md)。
该指南包含源码、内核匹配、安装与验证命令；本文聚焦 Rust 构建与运行。

## 当前工程

工作区只有 `rescuer-core` 和 `robotd` 两个 crate。`robotd` 的循环通过 `RobotIo` 读取数据；
`Devices<I, S>` 将独立的 `Imu` 与 `ServoBus` 实现组合起来，不要求它们共享串口。
采样不会发位置或扭矩命令。库的写接口先检查非有限值和关节范围，再交给舵机后端。

关节模型取自相邻的 `rescuer`：14 个 HD-1910，不含嘴部关节。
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
- IMU：按实际连接使用 `/dev/i2c-*` 的 i2c-dev 接口或 `/dev/spidev*` 的 spidev 接口。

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
脚本的 ABI 检查不代表已经在板子上执行。

产物：`target/aarch64-unknown-linux-gnu/release/robotd`。

## 板上运行

```sh
./robotd --fake --ticks 100 --print-every 50
```

每条 JSON 包含 tick、经过时间、14 个关节的位置和 IMU 读数。FakeIo 的角速度为零、
加速度为 `[0, 0, 9.81]` m/s²、四元数为 `[1, 0, 0, 0]`；它不是实物测量或动力学仿真。
速度、电流未测量时输出 null。`--hz` 默认 50，范围 1–1000；`--ticks` 省略时持续运行。
这是普通 Linux 软实时采样，stdout 变慢也可能影响周期，尚不保证实时运动控制时序。

### systemd 服务

`robotd/systemd/robotd.service` 把 robotd 注册为系统服务，ExecStart 固定 `--fake`；
实物驱动接入后需同步更新这一行。服务只启动采样循环，不带任何扭矩/位置命令，
启动进程不会让关节动作。

Mac 上一键构建并推送（板上以 root 走 SSH；将 `BOARD_IP` 替换为实际地址）：

```sh
scripts/deploy-ax.sh root@BOARD_IP
```

或手动分步：`scripts/build-ax.sh` 后把产物
`target/aarch64-unknown-linux-gnu/release/robotd` 和
`robotd/systemd/robotd.service` 传到板上，再以 root 执行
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
`check-model.py` 直接对照相邻 rescuer 的 XML/Python 常量，不加载 MuJoCo 或训练依赖。

## 接下来只接两类硬件

1. HD-1910：确认具体后缀和 UART 协议/寄存器表，再实现 `ServoBus`，配置每关节 ID、
   零位、方向和角度换算。先读状态，随后单关节验证扭矩和小幅目标；不沿用 XL330 地址或 ID。
2. IMU：确认型号、I²C/SPI 接口和安装方向，再实现 `Imu`。机体坐标为 x 前、y 左、z 上；
   角速度 rad/s、加速度 m/s²、姿态按 body→world 的 wxyz 表示，无融合时姿态为 None。

更新：独立 `imu-probe` 已在 AX650N 通过 I2C0 读取 QMI8658A，见 [AX650N 实机记录](ax650n-hardware.md)。
当前仍没有接入 `RobotIo` 的实物 IMU/HD-1910 `ServoBus` 后端、姿态融合、策略或步态。独立的 `servo-probe` 已在 Mac 经扩展板完成单电机串口探测与小幅动作，详见 [PC 舵机调试记录](servo-pc-bringup.md)。

## 2026-11-02 验证记录

- `scripts/setup-mac.sh`：完成，Rust 1.94.1、cargo-zigbuild 0.20.1、Zig 0.13.0。
- `scripts/build-ax.sh --offline`：release 交叉编译成功，ELF 为 AArch64，依赖
  `libpthread.so.0` 和 `libc.so.6`，实际最高 glibc 符号版本 2.34（目标上限 2.35）。
- `cargo test --workspace --locked --offline`：8 个测试通过。
- `python3 scripts/check-model.py`：14 个关节名称/顺序、姿态、限位与 rescuer 源文件一致。
- ARM64 二进制 SHA-256：`0bc17d69d80a43234979ca6dd1556be2427829ba0f8f21eb3495ca1d376dc25a`。
- 板上临时验证目录：`/root/rescuer_fw/tmp/mac-build.zbwCzo/`，包含 `robotd` 与 `smoke.jsonl`。
  上传前后 SHA-256 一致，动态库全部解析成功。
- 板上 `--fake --ticks 100 --print-every 50`：成功，最后一条记录为 tick 100、
  elapsed_us 1986942、overruns 0，14 关节与 IMU 字段均符合预期。

这次有限时长的 FakeIo 测试证明了编译链、ABI 和程序启动/采样路径；它不代表硬件驱动、
物理运动闭环或长期实时性验证。未安装自启动服务。

## 2026-11-08 robotd systemd 服务

- 新增 `robotd/systemd/robotd.service`：ExecStart 固定 `--fake`，只启动采样循环，
  不包含扭矩/位置命令；`Restart=on-failure`，root 运行，日志进 journald。
- 新增 `scripts/install-service.sh`：板上 root 安装二进制与 unit 并
  `systemctl enable --now robotd.service`。
- 新增 `scripts/deploy-ax.sh HOST`：Mac 上构建、scp 并在板上执行安装。
- 板上实测（ax650，Ubuntu 22.04.5，systemd 249.11）：scp 后执行 install-service.sh，
  服务 active/running，journal 每 50 tick 输出一条采样 JSON；`systemctl stop/start`
  循环正常，开机自启 enabled。板上遗留 /tmp 文件已清理。
