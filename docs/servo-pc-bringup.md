# Mac → XGO-Duck V1.1 → 单只 HD-1910-C001

## 接线与实物条件

- Mac 串口为 WCH USB–UART 的 `/dev/cu.wchusbserial1310`；每次使用前核对实际设备名。
- 适配器 TX → 扩展板 H4-2 (`TX0`)，RX ← H4-1 (`RX0`)，GND 共地。扩展板带 UART 与单线舵机总线的收发切换电路，适配器 TX/RX 不短接。
- 单只舵机初次接入时先只读确认 ID；更改接线前断电。动作测试需要明确活动空间。
- 既有测试采用 8.4 V 舵机供电、3.3 V UART、1,000,000 baud、8N1。示例 ID 1 需替换为实际 ID。

## 命令

在仓库根目录执行：

```sh
cargo run --locked -p robotd --bin servo-probe -- --dry-run --inspect --id 1
cargo run --locked -p robotd --bin servo-probe -- \
  --port /dev/cu.wchusbserial1310 --id 1 --timeout-ms 300 --read-position --inspect
# 下面一条会让舵机实际转动；仅在需要小幅动作时执行：
cargo run --locked -p robotd --bin servo-probe -- \
  --port /dev/cu.wchusbserial1310 --id 1 --timeout-ms 300 --nudge-steps 8
```

默认及 `--inspect` 均只读；`--dry-run` 不打开串口。`--nudge-steps N` 必须显式指定，范围 1–50。它先读模式、扭矩、限位、故障、电压、温度与两次位置，确认位置稳定；在扭矩关闭时把目标预置为当前位置，回读确认后开扭矩，朝 2048 的方向移动 N 个计数并轮询位置，最后关扭矩且回读确认。只写 0x2A 的两个目标位置字节，以保留该电机原有的目标电流与速度字段。进程正常退出的清理路径也尝试关扭矩；意外断电或进程被强制终止不在此保证范围内。

本页聚焦 PC 上的单电机诊断；同一个 `servo-probe` 还提供 AX 上的多关节受保护动作。
`robotd --fake` 未接实物舵机，启动该服务不会触发动作。已保存的编码器示教位姿和
部分关节的坐标重编号，不等于完成模型零位、方向和机构行程标定；设备数值范围不能代替机构限位。


## 全机接入

现有分组为 P1:10–14、P2:20–24、P3:30–34；三个口共享总线。
未改号的同 ID 舵机不能同时接入改号。先单只或逐只增量接入，验证读回后再继续。
ID 30/31 属于颈部，34 为不参与全身动作的嘴部。完整姿态回放在 AX 上使用
[统一入口](init-stand-switch.md)，不是默认的 PC 探测操作。
