# axeva_fw

Axeva（AXEVA）机器人固件。默认与 `../axeva` 仿真仓库相邻放置。

AX Ubuntu 上的最小 Rust 固件工程，目前只保留 IMU 和 HD-1910 舵机接口。
沿用 Microduck 的分层方式：`robotd` 管运行循环，`axeva-core` 管数据和设备接口。

硬件通过 Linux 标准 UART、I²C/SPI 设备接口接入。项目不使用 AX 专用 C 库，
Rust 程序的构建和运行均不依赖 `ax_sdk` 目录。
单独的 UART1 启动设备树准备工具 `scripts/prepare-ax-uart1.py` 使用 SDK 的 DTC/签名工具，
不向 Rust 程序引入 SDK 库；详见实机记录。

- `axeva-core/`：14 关节模型、IMU/舵机 trait、数据校验和 FakeIo。
- `robotd/`：默认 50 Hz 的采样循环，输出带时间戳的 JSON。
- `scripts/`：Mac 交叉编译环境安装、AX 构建、ELF 检查和探测程序部署。
- [drivers/ax650n](drivers/ax650n/README.md)：CH341 源码、Wi-Fi/BT 固定来源与统一构建安装工具。
- [AX650N 驱动安装指南](docs/ax650n-linux-drivers.md)：USB 串口、Wi-Fi、蓝牙的来源、构建安装、验证、排障与回退。
- `docs/ax650n-hardware.md`：AX650N 管脚映射、QMI8658A 实测、UART1 启用前提与运行命令。
- `docs/bringup.md`：构建、板上运行和当前能力边界。
- `docs/servo-pc-bringup.md`：Mac 经 XGO-Duck 扩展板对单只舵机的探测与小幅动作记录。

```sh
scripts/setup-mac.sh
scripts/build-ax.sh
```

产物：`target/aarch64-unknown-linux-gnu/release/robotd`。
板上验证：`./robotd --fake --ticks 100 --print-every 50`。
板上服务化安装：`scripts/deploy-ax.sh root@<板子IP>`，之后用 `systemctl` 管理（见 docs/bringup.md）。

当前 `servo-probe` 默认只读；显式指定 `--nudge-steps` 时，可对单只舵机执行有前置检查的小幅动作，已在 Mac 经扩展板实测。
它还不是 `ServoBus` 实物后端；零位换算和机构限位标定尚未接入。
`imu-probe` 已通过 Linux i2c-dev 在 AX650N 读取扩展板 QMI8658A；输出传感器坐标系原始数据，尚未融合姿态。
`robotd` 的采样循环和现有服务仍使用 FakeIo；真实硬件用独立 probe 调试。
FakeIo 用于构建和接口验证，不模拟 BAM 电机动力学。IMU 采样与默认舵机探测不会下发扭矩或位置命令。

关节顺序与姿态依据相邻的 `axeva` 仿真项目；详见 [模型来源](docs/model-source.json)。
Rust 固件中已移除 XL330、策略推理、相机、ToF、手柄、蓝牙业务、网络配置、OTA、声音、Web 和上游部署脚本。
AX Ubuntu 已另行安装 USB 串口、Wi-Fi/蓝牙内核驱动；这不改变上述 Rust 固件范围。
