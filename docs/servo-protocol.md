# HD-1910 协议与常量

舵机协议集中定义在 `crates/axeva-core/src/hd1910.rs`，由
`crates/robotd/src/bin/servo-probe/` 下的 `main`、`hold`、`rebase`、
`cycle` 和 `encoder_review` 共用。

Rust 使用带类型的 `const` 表达 C 中通常用 `#define` 定义的地址和固定值；
这些名称在编译时解析，不需要字符串查表或运行时配置，也不需要 `macro_rules!`。

## 查找定义

| 命名空间 | 内容 | 示例 |
| --- | --- | --- |
| `reg` | 舵机绝对寄存器地址 | `TORQUE_ENABLE`、`GOAL_POSITION`、`PRESENT_POSITION` |
| `instruction` | 协议指令码 | `READ`、`WRITE`、`REBASE_CURRENT_TO_CENTER` |
| `torque` / `lock` / `status` | 状态值 | `DISABLED`、`LOCKED`、`MAGNETIC_ENCODER_ERROR` |
| `position` | 编码范围及符号位 | `MIN`、`CENTER`、`MAX`、`COUNTS_PER_TURN` |
| `verified` | 当前诊断已验证并要求匹配的固件标识、PID 基线 | `IDENTITY`、`BASELINE_PID` |
| `config` | 配置快照的字段范围和读取分块 | `IDENTITY`、`POSITION_OFFSET`、`LOCK_INDEX` |
| `feedback` | 连续反馈报文中的字段下标 | `POSITION`、`FAULT`、`PHASE_CURRENT` |

`hd1910` 同时提供请求报文构造、校验和、应答帧筛选、符号数解码。
串口打开、超时与收发仍在 `servo-probe/main.rs`；运动、卸力和
故障复核流程仍在各功能模块中。该整理没有把 probe 接入 `ServoBus` 实物后端。

## 地址与数组下标

- `reg::*` 是发到舵机上的绝对地址。例如扭矩地址是 `0x28`。
- 配置快照读取地址 `0..39`，再追加 `0x37` 的锁字节。
  因而 `config::LOCK_INDEX` 是数组下标 40，不能把它当作扭矩地址。
- 连续反馈从 `feedback::START` 开始读取 `feedback::BYTES` 个字节。
  各字段下标从绝对地址减去起始地址得到，例如当前位置的下标是 16。
- 两字节数值按小端序解析；带符号反馈使用符号位加绝对值编码。
  这些编码定义不代表关节机械零位或机构极限。

示例：

```rust
use axeva_core::hd1910::{reg, torque};

if hold::bytes(bus, id, reg::TORQUE_ENABLE, 1)? != [torque::DISABLED] {
    return Err("coordinate rebase requires torque already off".into());
}
```

## 保持的行为与验证

此重构只抽取和命名既有协议定义，不扩大寄存器支持范围，不改变报文、
日志字段、读写顺序、校准规则、增益或生产保护阈值。
`verified` 的标识是当前 HD-1910 3.46 路径的前提，不推广为其他型号通用值。
只读探测范围沿用原来的 `candidate_*` 标签，定义地址不代表允许任意写入。
运动时间、跟踪容差和 IMU 保护等控制策略保留在功能模块，避免混入设备寄存器表。

现有测试中的原始字节、寄存器下标和预期报文有意保留为独立基准，
防止实现和测试同时引用一个错误常量而一起通过。
配置前置检查测试还逐字节破坏固件标识、ID、波特率、限位、模式和锁状态，
确认每种情况均在校准命令发送前拒绝。

离线验证：

```sh
cargo fmt --all --check
cargo test --workspace --locked --offline
cargo build -p robotd --bin servo-probe --locked --offline
scripts/build-ax.sh --offline
```

这些命令验证代码和构建产物，不连接舵机、不执行硬件动作。
