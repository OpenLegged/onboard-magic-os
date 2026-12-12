# 机型适配包

按 [OMO 目标架构](../docs/omo-architecture.md)，只有真机模式使用机型适配包。纯软件仿真和 HIL 共用通用仿真 ROS 节点，无需原厂话题、机型 YAML 或设备校准。

每个包一个目录，入口是 `adapter.yaml`。机型适配模块读取原厂接口、消息布局、关节映射、增益与控制权规则。已支持的同类接口应当只换配置即可接入，无需为每个机型增加独立的 ROS 节点。

| 目录 | 状态 |
| --- | --- |
| [`_template/`](_template/adapter.yaml) | 空白模板，列出所有必填字段 |
| [`example/`](example/adapter.yaml) | 虚构的两关节机械臂，附示例校准和两帧录制数据 |
| `q1/` | 启元 Q1，占位：只有可以公开的事实（含两条停止/启动命令），其余待核实 |

## 字段规则

- 清单必须列出全部规定字段。未核实的值填 `null`，运行时不会补默认值。
- 真机策略输出前必须核实清单、现场接口、控制权与保护条件。

在仓库根目录用项目 Python 环境检查 Q1 清单。

    PYTHONPATH=src python -m omo adapter check adapters/q1

退出码 0 表示当前校验器未发现待核实项，2 表示有待核实项，1 表示清单读取或校验失败。此命令仅检查本地文件，不查询现场 ROS 图，也不授权输出。

## 只读检查与回放

安装 OMO 后，在仓库根目录用示例文件离线核对端点、关节顺序和单位。以下命令无需 ROS 或硬件。

```sh
omo adapter list-io adapters/example
omo adapter replay adapters/example adapters/example/recording.json \
  --device-id demo --calibration adapters/example/calibration.yaml --json
```

在已加载 ROS 2 环境和原厂消息包的板上，使用自己的机型目录和设备代号。第一条命令只查询 ROS 图。第二条命令只订阅关节状态和 IMU，记录十对样本。报告可能包含设备标识和原厂消息，保留在本地。

```sh
omo adapter inspect "$PROFILE" --timeout 6 --json
omo adapter inspect "$PROFILE" --samples 10 --device-id "$DEVICE_ID" --json > capture.json
```

采样时，`quality` 独立汇总原始输入，不要求校准或项目。以下为虚构的双关节设备摘要。

```json
{
  "calibrated": false,
  "pairs": 10,
  "joint_state": {"count": 12, "hz": 60.0, "age_ms": 3.0, "max_age_ms": 5.0, "joint_count": 2},
  "imu": {"count": 10, "hz": 50.0, "age_ms": 2.0, "max_age_ms": 4.0, "complete": true},
  "issues": []
}
```

`count` 和 `hz` 按每路本地回调计算，未配对的输入也计数。其余指标只看配对样本。年龄为本机 ROS 接收时间与消息时间戳之差，时钟未核实时只供排查。频率或年龄无法计算时显示 `null`。IMU 完整表示四元数、角速度和线加速度格式有效，仍需确认物理单位与数据来源。

加入 `--calibration "$CALIBRATION"` 可在采样后立即映射状态。也可将采样文件带回离线环境，指定可信的本地 BotLab 项目，比较已校准状态、策略动作和命名关节目标。加载项目会执行项目入口代码，请使用没有设备访问权限的离线环境。

```sh
omo adapter replay "$PROFILE" capture.json --device-id "$DEVICE_ID" \
  --calibration "$CALIBRATION" --project "$PROJECT" --json
```

可用 `--reference baseline.json --atol 0.000001` 比对同一录制的已核实回放报告。绝对容差默认零。若有差异，报告指明第一个不匹配的字段。回放对照覆盖输入、动作与目标，未比较模型内部张量或实机执行效果。

以上三个命令的退出码 `0` 表示本次只读操作未发现差异，`2` 表示有差异，`1` 表示操作失败。报告中的 `pending` 独立列出机型包待核实项，`output_enabled` 始终为 `false`。原厂指令话题已有写入者时会报告冲突，仍可只读采集可识别的输入。任何命令都不会调用清单中的服务、启停其他写入者或创建原厂指令发布者。

## 指令过期与停止确认

发送端按本地时钟检查指令有效期，重复帧不续期。宿主崩溃或链路断开时，停止帧可能无法送达。指令到期后，发送端必须独立执行已验证的机型停止行为。

2026-12-11 在板端 ROS 2 Humble 上观察到，节点库默认处理 Ctrl-C 时会先关闭节点。OMO 宿主自行处理中断并尝试在退出前发送停止帧，2026-12-12 已在板端隔离 ROS 域通过网页验证仿真宿主的中断与确认流程，真机停止行为仍待现场授权和验证。

分别验证宿主失效时的发送端到期行为（`sender_watchdog`）和发送端自身失效时的底层独立保护（`hal_or_hardware_watchdog`）。两项未确认前禁止启用真机策略输出。

[发送端监督状态机](../src/omo/real/supervisor.py)供本地软件验证，默认禁用。只有完整清单、只读设备检查、机型保护验证、校准、控制权和明确的现场证据同时通过，才能进入待发送状态。状态机分别记录批准、实际发出、设备确停与控制权恢复。它不包含设备驱动，也不从 CLI 或网络接收写请求。独立进程部署及真实保护行为须在现场另行验证。

## 什么可以提交

这个仓库是公开的。

- 可以提交：Q1 的两条停止/启动命令，即机上运行时的 systemd unit 和原厂运控的停止/启动。
- 确认可以公开之后才能提交：原厂消息定义（`.msg` 原文）、其他原厂命令的名称、开关和路径、增益数值。
- 一律不提交：绑定单台设备的信息，包括序列号、地址、账号、实例校准。

机型清单与单台设备的校准分别保存，运行时按版本绑定。字段定义和当前校验范围见[配置与运行契约](../docs/s1-config-and-lifecycle.md)第 2.1 节。
