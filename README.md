# rescuer_fw

AX Ubuntu 上的最小 Rust 固件工程，目前只保留 IMU 和 HD-1910 舵机接口。
沿用 Microduck 的分层方式：`robotd` 管运行循环，`rescuer-core` 管数据和设备接口。

硬件通过 Linux 标准 UART、I²C/SPI 设备接口接入。项目不使用 AX 专用 C 库，
构建和运行均不依赖 `ax_sdk` 目录。

- `rescuer-core/`：14 关节模型、IMU/舵机 trait、数据校验和 FakeIo。
- `robotd/`：默认 50 Hz 的采样循环，输出带时间戳的 JSON。
- `scripts/`：Mac 交叉编译环境安装、AX 构建和 ELF 检查。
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
它还不是 `ServoBus` 实物后端；零位换算、机构限位标定及 AX IMU 驱动尚未接入。
FakeIo 用于构建和接口验证，不模拟 BAM 电机动力学。进程启动和采样均不会下发扭矩或位置命令。

关节顺序与姿态依据相邻的 `rescuer` 仿真项目；详见 [模型来源](docs/model-source.json)。
已移除 XL330、策略推理、相机、ToF、手柄、蓝牙、网络配置、OTA、声音、Web 和上游部署脚本。
