# axeva_fw

Axeva AX650N 固件，采用标准 Linux UART/termios、I²C 和 Rust 接口，
不链接 AX 专用用户态 C 库。与相邻 `../axeva` 仿真仓共享 14 关节模型约定。

## 工程分层

| 目录 | 职责 |
| --- | --- |
| [`crates/axeva-core/`](crates/axeva-core/) | 可复用的数据类型、IMU/ServoBus 接口、FakeIo、QMI8658A 寄存器逻辑和 HD-1910 报文协议 |
| [`crates/robotd/`](crates/robotd/) | Linux I²C、串口收发、采样入口、独立探测程序及受保护动作流程 |
| [`drivers/ax650n/`](drivers/ax650n/) | Linux USB 驱动源码、来源锁和设备规则；独立于 Cargo 构建 |
| [`boards/ax650n/`](boards/ax650n/) | 板级设备树片段，例如 UART1 使能 |
| [`scripts/`](scripts/) | Mac 环境配置、构建部署、模型检查、板端诊断及姿态入口 |
| [`calibration/`](calibration/) | `init.json`、`stand.json` 两份完整示教位姿及预期坐标偏移 |
| [`docs/`](docs/) | 接线、安装、协议和操作指南 |

`robotd` 包依赖 `axeva-core`，通过同一进程内的函数调用复用它。
Rust 通过 Linux 设备接口使用已安装的驱动，不直接编译或链接 `drivers/` 中的源码。
原生 UART1 使用系统 UART 控制器驱动；CH341 仅供对应的 USB–UART 适配器使用。

根目录的 `Cargo.toml` 和 `Cargo.lock` 统一管理工作区与依赖。
以下命令均从仓库根目录执行，构建产物输出到根目录的 `target/`。

## 构建与检查

前提：Apple Silicon Mac、Xcode Command Line Tools、`rustup`、`uv`。
首次构建需要获取依赖；`--offline` 用于依赖已缓存后的重建。

```sh
scripts/setup-mac.sh
scripts/build-ax.sh
# 后续可离线重建：scripts/build-ax.sh --offline
python3 -m unittest discover -s scripts/tests
cargo test --workspace --locked --offline
cargo fmt --all --check
python3 scripts/check-model.py
```

`check-model.py` 默认需要相邻的 `../axeva` 仓库，也可传 `--reference-root` 指定位置。
ARM64 产物位于 `target/aarch64-unknown-linux-gnu/release/`：

| 程序 | 当前用途 |
| --- | --- |
| `robotd` | `--fake` 采样循环；实物后端尚未统一接入主程序 |
| `imu-probe` | Linux QMI8658A 身份检查、配置和采样 |
| `servo-probe` | HD-1910 串口探测、诊断、受保护动作与保持 |

[`verify-ax.py`](scripts/verify-ax.py) 在构建末尾自动检查三个产物的 AArch64 ELF、
加载器和 GLIBC 版本要求；它不连接开发板。Rust 构建不需要 AX SDK；
[`prepare-ax-uart1.py`](scripts/prepare-ax-uart1.py) 是独立的离线 DTB 准备工具，
使用匹配 SDK 的编译和签名工具，本身不刷写或重启板子。

## 板端部署与姿态回放

`scripts/deploy-probes.sh root@BOARD_IP` 构建并上传三个二进制到板端
`/root/axeva_fw/tmp/deploy-probes.*`，校验哈希并打印目录，不自动安装到 `bin/`。
姿态入口默认需要 `/root/axeva_fw/bin/` 下的两个 probe、同版本脚本和两份标定 JSON；
具体复制步骤见[部署说明](docs/bringup.md#probe-deployment)。
`scripts/deploy-ax.sh` 则是单独的 FakeIo systemd 服务安装流程。

在 AX 上进行动作前预检（不写舵机目标或扭矩）：

```sh
python3 /root/axeva_fw/scripts/init_stand_switch.py --target cycle --speed 16 --check
```

[`init_stand_switch.py`](scripts/init_stand_switch.py) 是唯一 init/stand/cycle 入口：
Python 生成分段路径，Rust 子进程持续插值、收发和检查反馈。
动作需显式 `--execute`，机身受支撑且双脚离地；单目标持续保持，cycle 返回 init 后卸力。
停止卸力不等于回到 init。当前示教回放不是自主平衡控制，嘴部 ID 34 不参与动作。

2026-11-20 的受支撑复测中，16 倍速完整往返通过；32 倍速触发 IMU 方向保护停止。
具体使用的编码状态复核选项和验证边界见[操作与实测记录](docs/init-stand-switch.md)。
[`servo-status-audit.py`](scripts/servo-status-audit.py) 是独立的板端舵机只读审计工具，
运行前要求舵机已卸力；说明见[诊断指南](docs/servo-tools.md#read-only-inspection)。

## 文档入口

- [构建、部署、采样和服务](docs/bringup.md)
- [AX650N 接线与 UART1 DTB 历史安装](docs/ax650n-hardware.md)
- [USB 串口、Wi-Fi/BT 安装与回退](docs/ax650n-linux-drivers.md)
- [Mac 单舵机接线](docs/servo-pc-bringup.md)
- [init/stand 操作与保护](docs/init-stand-switch.md)
- [位姿格式](calibration/README.md)
- [舵机协议](docs/servo-protocol.md) · [诊断与坐标维护](docs/servo-tools.md)
