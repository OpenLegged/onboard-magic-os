# Sim2Real 项目配置与设备接口

将[精简模板](config/sim2real.yaml)复制到项目的 `config/sim2real.yaml`，先接入关节反馈，再按操作补充输出和标定。需要分话题收发时，可对照[双关节多话题示例](config/sim2real-mapped.yaml)。两个文件中的设备参数都只供示范。

**新版不兼容旧清单。** 请按实际操作重新配置项目。清单只接受本文列出的字段，旧键即使留空也会被拒绝。部署前请核对目标设备支持的项目格式和所需能力。

| 操作 | 需要准备什么 |
| --- | --- |
| 网页仿真、离线仿真 | 使用项目模型、预设和运行参数，无需设备清单 |
| [网页 HIL](hil.md) | 普通 HIL 可省略清单。只调整推理或执行交接命令时可单独写相应段。启停命令和停止阻尼都可能操作真机 |
| [只读采集](real-ros-port.md#只读监控) | 配好关节反馈和所需传感器。可逐项添加实测标定，不执行启停步骤 |
| [关节标定](real-ros-port.md#关节标定) | 关节反馈、每个关节的位置输出、发送频率、预设工作增益和限位、启停列表。无需 IMU 或完整标定 |
| [真机策略](real-ros-port.md#真机输出和停止) | 所需反馈、指令接口、发送频率、预设限位、启停列表和匹配设备的完整标定。每次启动另行确认本次动作 |
| [录制回放](#22-只读发现采样与回放) | 核对项目、录制设备和标定。可选执行项目计算，不发布指令 |

## 1. 配置归属

| 文件 | 负责声明 |
| --- | --- |
| [`controller.py`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/controller.py) | 唯一的 `Robot` 绑定模型和机器人预设，控制图定义观测、动作和控制逻辑 |
| [`config/runtime.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/runtime.yaml) | 项目名、策略频率 `control_hz`、物理频率 `physics_hz` 等运行参数 |
| [`*.preset.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/arm.preset.yaml) | 模型原生关节名和顺序、默认姿态、工作增益、动作缩放与[各端共用的限位](#23-预设中的控制限制) |
| [`config/sim2real.yaml`](config/sim2real.yaml) | 原厂 ROS 映射和发送频率、启停步骤、单机标定，以及可选的推理和发送超时设置 |

例如，双关节项目在 `controller.py` 中按项目相对路径声明资源。

```python
from botlab import Robot, project, read_config

runtime = read_config("config/runtime.yaml")
project(runtime["name"], control_hz=runtime["control_hz"], physics_hz=runtime["physics_hz"])
robot = Robot("assets/robot.xml", preset="arm.preset.yaml")
```

板端只读检查静态识别唯一的机器人绑定，无需导入或执行项目代码。源码项目建议像上例一样直接写出模型和预设路径。部署包可携带构建时生成的资源信息。缺少绑定、绑定不唯一或路径无法识别时，先修正项目声明。清单不提供第二套绑定方式。

`config/runtime.yaml` 的最小示例与上面的声明配套。项目使用的起始过渡和重力偏差检查等运行参数也留在这里。

```yaml
name: OMO arm
control_hz: 50
physics_hz: 200
```

## 2. 真机适配

### 2.1 机型配置清单

`config/sim2real.yaml` 仅允许以下六个顶层字段。按实际操作填写，省略未使用的可选项。重复键、未知字段和错误类型会导致校验失败。按报错中的字段路径修改，拼写相近时可能给出建议。

| 顶层字段 | 内容 |
| --- | --- |
| `io` | 只允许 `inputs`、`outputs`、`command_hz`、`vendor_map`、`services`、`clocks` |
| `lifecycle` | 有序列表 `on_start`、`on_stop` 和可选的 `command_timeout_s`。真机输出须显式声明两个列表 |
| `calibration` | 仅含 `device_id` 和按需填写的 `joints`、`imu`。标定版本自动计算 |
| `inference` | 可选的 `ort_threads` 和 `cpu_affinity`，供板端 HIL 和真机策略使用 |
| `sender_watchdog` | 可分别启用 `ttl_s`、`health_s`、`target_timeout_s`。[未填写的时限不启用](#43-真机输出保护) |
| `selfcheck` | 可省略或写 `[]`。非空自检列表尚未实现，校验会报错 |

#### 按项目名称绑定 ROS 话题

`io.inputs` 和 `io.outputs` 下的键是项目别名。每项填写节点全名 `node`、话题全名 `topic` 和消息类型 `type`。输入指定发布方，输出指定接收方。以下片段使用标准关节与 IMU 输入，只有 `joint0` 在原厂消息中叫 `A`。

```yaml
io:
  vendor_map: {joint0: A}
  inputs:
    feedback:
      node: /bench/driver
      topic: /bench/joints
      type: sensor_msgs/msg/JointState
    imu:
      node: /bench/driver
      topic: /bench/imu
      type: sensor_msgs/msg/Imu
  services:
    status: {node: /bench/driver, service: /bench/status, type: std_srvs/srv/Trigger}
```

`io.vendor_map` 从项目关节名映射到原厂关节名，只填名称不同的项，输入和输出共用。省略的关节按同名处理，补齐后原厂名必须唯一。`joint`、`joints`、限位和标定始终使用预设的 `jointNames`。例如预设顺序为 `[joint0, joint1]`，反馈名为 `[joint1, A]` 时，按名称重排反馈，默认输出名仍为 `[A, joint1]`。

| 输入形式 | 写法 |
| --- | --- |
| 标准整包 | `sensor_msgs/msg/JointState` 自动读取消息头时间、关节名、位置、速度和力矩。`sensor_msgs/msg/Imu` 自动读取消息头时间、姿态、角速度和线加速度。两者都可省略 `fields` 和 `units`。IMU 角速度默认 `rad/s`，线加速度默认 `m/s^2` |
| 自定义消息 | 用 `fields` 把测量量映射到点分路径，如 `{stamp: header.stamp, position: q, velocity: dq, effort: tau}`。自定义 IMU 可用 `role: imu` 指明用途 |
| 单关节 | `joint: joint0` 绑定标量。可加从零开始的 `index` 选择原厂数组元素。不同话题可分别提供同一关节的不同测量量 |
| 并列数组或结构体列表 | `fields.name` 指定名称字段。无名称时用 `joints: [joint1, joint0]` 声明数组顺序，未指定时按预设顺序。`fields.items` 指向列表时，关节字段相对每个元素解析，时间戳相对消息根解析 |
| 具名传感器 | `sensor`、`size`、`field` 对应项目传感器名、维度和消息路径。`field` 可为路径列表，分量可写成 `{field: values, index: 2}`。多路拼成一个向量时，用 `indices` 指明各自在项目向量中的下标，从零开始 |

每个项目关节的位置、速度和力矩各需一个实测来源。具名传感器的每个分量也只能有一个来源。多个别名共用同一物理话题时，节点、类型和 QoS 要一致。映射中的 `fields.device_ok` 和 `fields.manual_takeover` 可选，声明后必须收到有效布尔值。任何一路报告故障或人工接管都会阻止继续写入。

[多话题示例](config/sim2real-mapped.yaml)可替换 [`examples/arm`](https://github.com/OpenLegged/onboard-magic-os/tree/main/examples/arm) **副本**中的 `config/sim2real.yaml`。`q1` 和 `q2` 分别订阅 `/q1` 和 `/q2`。`pressure` 从 `/q1` 的同一条消息读取 `foot.pressure`，控制器可用 `robot.sensor_data("pressure", size=1)` 访问。`motor0` 向 `/target0` 发送五个数值字段，`motor1` 向 `/target1` 只发送目标角。该示例用于离线校验。

#### 按字段定义发送内容

输出必须手写 `fields`，包括使用标准消息时。把下面的 `outputs` 和 `command_hz` 合并到上文已有的 `io` 中。驱动按关节名接收绝对目标角，自行设置增益。

```yaml
io:
  outputs:
    arm:
      node: /bench/driver
      topic: /bench/targets
      type: sensor_msgs/msg/JointState
      fields: {stamp: header.stamp, name: name, position: position}
  command_hz: 200
```

- 声明输出时必须填写 `io.command_hz`，发送频率须大于或等于 `config/runtime.yaml` 中的 `control_hz`。
- `joint` 发送单关节标量。`joints` 选择并排列数组，省略两者时按预设 `jointNames` 发送全部关节。数组顺序独立于反馈到达顺序和消息中的关节顺序。
- 每项至少映射一个数值字段，可另选 `name`、`stamp`、`sequence`、`meas_stamp` 和 `frame_id`。每个关节至少覆盖一个数值字段，同一关节的同一字段只可指定一次。可按关节或字段拆分话题。共用输出话题时，载荷路径不能冲突，消息头路径要一致。
- 输入和输出的 `units` 都可省略，默认采用 SI 单位。显式填写时按映射的数值字段列出单位，如 `units: {position: deg, velocity: deg/s}`。具名传感器按项目约定的单位提供原值。

| 数值字段 | 发送内容 | 默认单位 | 可选单位 |
| --- | --- | --- | --- |
| `position` | 目标角 `q_des` | `rad` | `deg` |
| `velocity` | 目标角速度 `dq_des` | `rad/s` | `deg/s` |
| `effort` | 直接力矩 `tau` 或前馈 `tau_ff` | `Nm` | — |
| `kp` | 刚度 | `Nm/rad` | `Nm/deg` |
| `kd` | 阻尼 | `Nm/(rad/s)` | `Nm/(deg/s)` |

当所有输出只选择 `effort` 这一种数值字段时，控制器提供直接力矩 `Effort.tau`。其余组合使用 `PositionPd`，其中 `effort` 默认发送前馈 `tau_ff`，即使力矩单独占用一个话题也是如此。可在对应输出的 `fields` 同级写 `effort_mode: zero` 固定前馈为零，默认是 `feedforward`。该选项不改变直接力矩。

若输出 `kp` 或 `kd`，须在机器人预设的 `limits.gains` 中声明相应范围。请核对驱动怎样处理未赋值字段和周期重发。若驱动把目标当成相对增量，每次重发都可能累加。正弦标定要求每个关节都映射 `position`，停止阻尼要求每个关节五个数值字段齐全。

#### QoS、服务与时钟

每个话题都可省略 `qos`，也可只覆盖其中几项，例如在某个输出的 `type` 同级写 `qos: {reliability: reliable}`。本地队列 `depth` 默认是 1。ROS 2 从对应端点发现未指定的可靠性和持久性。**发现结果不唯一时禁止自动选择**，请检查节点、话题、类型和端点数量。显式配置仍须通过现场检查。

- `depth` 为正整数。`reliability` 可用 `best_effort`、`reliable`。输入 `durability` 可用 `volatile`、`transient_local`。输出只允许 `volatile`，避免新订阅者收到历史指令。ROS 1 的能力差异见[类型和队列](real-ros-port.md#ros-1-的类型和队列)。
- `io.services` 可选，按别名列出节点、服务全名和服务类型。声明服务只供发现与核对，不会自动调用服务或使驱动失能。
- `io.clocks` 可选。板端默认使用接收时间。各输入已使用同一 ROS 时钟且有源时间戳时，可按输入别名写 `clocks: {feedback: ros, imu: ros}`。观测年龄和多路时间差只作指标，详见[时钟与调度](#42-时钟与调度)。

#### 单机标定

以下为虚构的标定片段。换设备时核对设备 ID 和实测数据。标定内容变化后，版本由 OMO 自动计算，不手填版本或格式标识。

```yaml
calibration:
  device_id: demo
  joints:
    joint0: {direction: 1, zero_rad: 0.1}
    joint1: {direction: -1, zero_rad: 0}
  imu:
    sensor_to_body_wxyz: [1, 0, 0, 0]
    gyro_bias_rad_s: [0, 0, 0]
    accel_bias_m_s2: [0, 0, 0]
```

- 角度先换算为弧度，再按 `direction × (传感器角度 − zero_rad)` 校正。`direction` 取 +1 或 −1，`zero_rad` 是关节在模型零位时的传感器读数。速度和力矩只调整符号。发送目标时做逆变换。
- IMU 先在传感器坐标系扣除三轴零偏，再用安装四元数按 `w,x,y,z` 旋转到机体系。只读采集可逐轴扣除已填的偏置，四元数完整时才旋转。
- 只读采集和关节标定允许省略未标定的关节或单项。缺方向暂按 +1、缺零位按 0 rad 换算，不写回项目。未绑定设备时只换算单位。若已写 `device_id` 且与现场设备不符，只读采集仍可显示传感器值，真机输出被拒绝。
- 策略运行要求 `device_id` 匹配、所有所用关节标定完整。需要 IMU 时补齐安装旋转和两组三轴零偏。不要用模型默认姿态推算传感器零位。

#### 板端控制权交接

**HIL 的启停命令和停止阻尼也可能操作真机。** 只部署、选择版本、只读采集和离线回放都不会运行这些步骤。

```yaml
lifecycle:
  command_timeout_s: 5
  on_start:
    - command: [echo, "prepare"]
  on_stop:
    - command: [echo, "finish"]
```

上例的命令只演示执行顺序。每个 `command` 是程序名和参数组成的非空列表，板卡服务直接执行，不经过 shell。命令应能非交互、可重复执行，成功时返回 0。`command_timeout_s` 默认 25 秒，限制每条命令，也限制整个 HIL 阻尼子进程。

1. 无交接步骤时两个列表均写 `[]`。非空步骤首次使用或有效配置改变后，在 BotLab 核对项目、设备、构建、命令与阻尼参数并保存授权。保存授权不会启动任务。真机动作每次仍须单独确认。
2. 板端在设备锁内依次执行 `on_start`。中途失败、超时或取消时不自动回滚，也不执行 `on_stop`。已运行的命令可能改变设备状态。
3. 启动步骤完成后，真机发送进程检查 ROS 端点、独占写入权和接管后的新反馈。HIL 启动仿真宿主，暂停、继续和原地重置都不重复执行交接命令。
4. 正常结束时先停发周期指令，再按 `on_stop` 的顺序执行。外部命令前先移除指令发布者。某一步失败即中止后续步骤。空停止列表表示停发后没有额外动作。

`action: damping` 只能作为 `on_stop` 首项，需提供正数 `kd` 和 `duration_s`，并满足预设和接口要求。写法如 `- {action: damping, kd: 1.0, duration_s: 0.25}`，示例数值不能直接用于真机。HIL 发阻尼还需确认仿真停止、配对仍有效等条件。首帧前撤销、接管失败和异常中断的处理见[正常结束与故障停机](real-ros-port.md#正常结束与故障停机)。命令成功或阻尼已发布都不能证明真机已停稳。

### 2.2 只读发现、采样与回放

在仓库根目录对[双关节示例工程](https://github.com/OpenLegged/onboard-magic-os/tree/main/examples/arm)执行以下命令。前两条检查项目和列出接口，不访问 ROS。回放使用示例原配的录制文件和映射。`--compute` 会执行项目代码，只对可信项目使用。

```sh
omo adapter check examples/arm --json
omo adapter list-io examples/arm
omo adapter replay examples/arm examples/arm/recording.json --device-id demo --json
omo adapter replay examples/arm examples/arm/recording.json --device-id demo --compute --json
```

检查自己的项目时，先将模板复制到项目的 `config/sim2real.yaml`，再运行 `omo adapter check <项目目录> --json`。直接检查文档目录里的模板会缺少 `controller.py`、模型和预设。报告中的 `pending` 列出待补充项。精简模板省略了单机标定，仍可用于只读采集和正弦标定。

完成[ROS 环境准备](real-ros-port.md#板端依赖)后，可在设备上查询现场图并保存十组原始样本。`PROJECT` 指向板上的项目目录，`DEVICE_ID` 为实际设备标识。

```sh
omo adapter inspect "$PROJECT" --timeout 6 --json
omo adapter inspect "$PROJECT" --samples 10 --device-id "$DEVICE_ID" --raw --json > capture.json
```

`inspect` 比对节点、端点、类型和可用的 QoS 信息，报告缺失端点、多个输入发布者和现有指令写入者。采样时可查看 `quality` 中的频率、时间戳与数据完整性。回放核对录制信息、设备和标定，`--compute` 可生成 `command_preview`。用 `--reference baseline.json --atol 0.000001` 可比较回放结果。上述命令都不发布真机指令，检查通过不会授予控制权。

### 2.3 预设中的控制限制

将下面的 `limits` 写在机器人的 **`*.preset.yaml`** 中。网页仿真、HIL、离线仿真、实测回放和真机控制共用同一套限制。示例数值仅说明格式。

```yaml
kind: robot
actionDimension: 2
jointNames: [joint0, joint1]
kp: [10, 20]
kd: [0.5, 0.8]
limits:
  position: {joint0: [-2, 2], joint1: [-1.5, 1.5]}
  velocity: [-5, 5]
  effort: {joint0: [-8, 8], joint1: [-10, 10]}
  gains:
    kp: [0, 25]
    kd: [0, 1]
    safe_damping: 1.0
  slew: {joint0: 2.0, joint1: 3.0}
  torqueSpeed:
    joint0: {max_effort: 8, rated_speed: 2, no_load_speed: 5}
    joint1: {max_effort: 10, rated_speed: 2, no_load_speed: 6}
```

`jointNames` 按模型原生顺序列出 `actionDimension` 个唯一名称。以下每一项都按项目关节名解释。采用逐关节映射时必须恰好覆盖全部 `jointNames`。

| 预设中的字段 | 格式和含义 |
| --- | --- |
| 顶层 `kp`、`kd` | 实际工作增益，也用于正弦标定和保持。可写统一数值或按 `jointNames` 排列的数组 |
| `limits.position`、`limits.velocity`、`limits.effort` | 目标角（rad）、角速度（rad/s）、力矩（N·m）范围。每项独立选择统一的 `[min, max]` 或逐关节范围映射 |
| `limits.gains.kp`、`limits.gains.kd` | 允许的增益范围。每项可写统一的 `[min, max]` 或逐关节范围映射，增益不能为负。工作增益须在相应范围内 |
| `limits.gains.safe_damping` | 仅供停止阻尼使用的固定正数 `kd`。不改变正常运行的增益范围，也不会自行启用阻尼 |
| `limits.slew` | 统一正数或逐关节正数映射。限制相邻目标角或直接力矩每秒的变化量。与目标速度分开检查，原样重发不重置计时 |
| `limits.torqueSpeed` | 每个关节一条曲线，峰值力矩 `max_effort`（N·m）、额定转速 `rated_speed` 和空载转速 `no_load_speed`（rad/s）均为正数，额定转速须低于空载转速 |

例如 `slew: 2` 限制目标角每秒变化 2 rad。相邻新目标相隔 20 ms 时，允许变化 0.04 rad，目标速度写成零也须满足这项限制。转速限矩曲线从额定转速到空载转速线性降低驱动方向的允许力矩，制动方向仍受峰值和静态力矩范围约束。

启用的预设范围和变化率用于校验指令。目标角、目标速度、增益或变化率越界时拒绝指令。预设顶层的 `limitPdTargetToJointRange` 控制 PD 参考角范围检查，默认开启。OMO 可在 `config/runtime.yaml` 中用 `limit_pd_target_to_joint_range` 覆盖这一开关。关闭这项检查不会解除模型的机械限位或力矩约束。标定阶段的坐标处理见[关节标定](real-ros-port.md#关节标定)。

使用对称 PD 力矩上限时，`limits.effort` 须满足 `min < 0 < max`，上限取正反两个方向中较小的幅值。仿真按物理子步限制执行力矩。真机使用同一预设检查指令，实际执行 PD 和限矩的驱动能力还需在部署时核实。

## 3. 板端推理

`inference` 可单独用于 HIL，也可与真机配置并存。以下两项都可省略。修改后重新部署并启动新一轮运行。

```yaml
inference:
  ort_threads: 2
  cpu_affinity: big
```

### 板端推理线程数

`ort_threads` 是 ONNX Runtime 单算子线程数，接受 1 到 64 的整数，默认 1。板端服务设置的 `OMO_ORT_THREADS` 优先。该项不影响浏览器本地仿真。

### 板端控制器选核

`cpu_affinity` 接受小写的 `auto`（默认，沿用调度）、`big`（大核）或 `little`（小核）。只影响板端 HIL 控制器和真机策略计算进程。Linux 上在服务允许的 CPU 范围内按 `cpu_capacity` 区分大小核，无法区分时保留继承的绑定。运行日志 `omo-affinity` 会记录选择结果。

## 4. 运行与保护

### 4.1 生命周期

选择部署版本不会开始控制。网页真机请求还要绑定当前连接、采集流、项目构建、设备和动作确认。启动和停机的执行顺序见[板端控制权交接](#板端控制权交接)。

### 4.2 时钟与调度

[HIL](hil.md#时钟与调度) 按模拟时间步进。真机按板端单调时钟调度，按 `config/runtime.yaml` 的 `control_hz` 请求计算，按 `io.command_hz` 发送。例如 50 Hz 控制、200 Hz 发送时，两次策略请求间隔 20 ms，发送间隔 5 ms，期间可重复发布同一个目标。

观测年龄（age）和多路时间差（skew）只用于诊断，没有默认阈值，也不能在清单中设置阈值。每次读取各路最新可用数据，不会因时间差回退到上一组样本。必需测量缺失、时间戳格式错误、设备故障或人工接管仍需单独处理。板端接收时间无法反映采样到接收的延迟。

### 4.3 真机输出保护

`sender_watchdog` 的三项都是独立可选的有限正数，单位为秒。无需时限时省略整段。省略哪项就不启用哪项，不从控制周期或其他字段推算。示例仅演示格式，实际时限须结合现场测量和设备要求确定。

```yaml
sender_watchdog:
  ttl_s: 0.04
  health_s: 0.06
  target_timeout_s: 0.1
```

| 字段 | 计时范围 | 省略时的风险 |
| --- | --- | --- |
| `ttl_s` | 从计算完成到首次发布的发送时限 | 计算结果可能很晚才首次发出 |
| `health_s` | 每路必需反馈自上次有效更新起允许的静默时间 | 连接仍在而某路反馈停更时，发送器可能继续使用旧反馈 |
| `target_timeout_s` | 从新目标首次确认发布到换帧的时限，重发不续期 | 策略计算卡住时，发送器可能不断重发最后一个目标 |

**只设置首发时限，无法防止旧目标持续重发。** 网页续租、动作确认、控制权检查和故障处理独立生效。板端发送器失效时，软件时限无法保证停机。底层看门狗、断链和失电后的行为要在部署时对照设备能力核实，清单不声明硬件保护。现场检查和日志说明见[真机输出的时钟与超时](real-ros-port.md#真机输出的时钟与超时)。
