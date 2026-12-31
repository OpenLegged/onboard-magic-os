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
| [`config/sim2real.yaml`](config/sim2real.yaml) | 原厂 ROS 映射和发送频率、启停步骤、单机标定，以及可选的推理、发送超时和真机遥控设置 |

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

`config/sim2real.yaml` 仅允许下表列出的顶层字段。按实际操作填写，省略未使用的可选项。重复键、未知字段和错误类型会导致校验失败。按报错中的字段路径修改，拼写相近时可能给出建议。

| 顶层字段 | 内容 |
| --- | --- |
| `io` | 只允许 `inputs`、`outputs`、`command_hz`、`vendor_map`、`services`、`clocks` |
| `lifecycle` | 有序列表 `on_start`、`on_stop` 和可选的 `command_timeout_s`。真机输出须显式声明两个列表 |
| `calibration` | 仅含 `device_id` 和按需填写的 `joints`、`imu`。标定版本自动计算 |
| `inference` | 可选的 `ort_threads` 和 `cpu_affinity`，供板端 HIL 和真机策略使用 |
| `teleop` | 可选的[真机键盘遥控权限](#真机键盘遥控权限)，只影响配对网页对真机策略的控制 |
| `sender_watchdog` | 可分别启用 `ttl_s`、`health_s`、`target_timeout_s`。[未填写的时限不启用](#43-真机输出保护) |
| `selfcheck` | 可省略或写 `[]`。非空自检列表尚未实现，校验会报错 |

#### 真机键盘遥控权限

项目在 `robot.commands()` 中绑定按键，通常从 [`config/keyboard.yaml`](project-setup.md) 读取绑定表。用 `config/sim2real.yaml` 的 `teleop.keyboard` 选出真机允许使用的轴和动作。网页仿真和 HIL 仍按原项目运行。

**省略整个 `teleop` 时沿用原有行为。** OMO 只开放 `target_velocity`、`target_lateral_velocity` 和 `target_yaw_rate` 三个轴上绑定的 W、S、A、D、Q、E 和方向键。没有直接开放的方向键可代替对应的 W、S、A、D。默认不开放离散动作。

**填写 `teleop` 后，以下配置会取代默认权限。** 假设项目用 W/S 控制 `forward_velocity`，A/D 控制 `yaw_rate`，X 和 Z 分别绑定两个动作。以下配置只开放 W、S、A、D 和 X，Z 和方向键都不会转发。

```yaml
teleop:
  keyboard:
    axes: [forward_velocity, yaw_rate]
    actions: [KeyX]
```

- `axes` 填项目命令轴的参数名。每个轴开放对应键盘 `bindings` 中的增减键。
- `actions` 填离散 `mappings` 中的单键动作键码，使用完整的 `KeyboardEvent.code`，如 `KeyX` 或 `Space`。单字母、显示标签和动作数值都不能代替键码。更改动作绑定后要同步核对这里的授权。
- 两个列表各自可省略，省略的列表为空。可用 `teleop: {keyboard: {}}` 关闭真机键盘遥控。`teleop: {}`、空值、重复项和首尾有空格的名称会报错。
- 不要使用项目复活键、查看器的 Backspace 复位键或 Ctrl、Alt、Meta 修饰键。OMO 在启动策略时根据实际控制计划核对权限，不能通过重复使用同一按键带动未授权的命令。

修改后重新部署项目。连接、启用时机和输入超时见[真机运行时的键盘控制](real-ros-port.md#真机运行时的键盘控制)。

#### 按项目名称绑定 ROS 话题

`io.inputs` 和 `io.outputs` 下的键是项目别名。标准 ROS 端点填写节点全名 `node`、话题全名 `topic` 和消息类型 `type`。输入指定发布方，输出指定接收方。以下片段使用标准关节与 IMU 输入，只有 `joint0` 在原厂消息中叫 `A`。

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

`io.vendor_map` 用项目关节名作为键，保留键 `$unused` 用于声明空槽。普通字符串表示收发共用的原厂名，以 `joints[` 开头的字符串表示收发共用的数组选择器。省略的关节按同名处理，补齐后原厂名必须唯一。`joint`、`joints`、限位和标定始终使用预设的 `jointNames`。例如预设顺序为 `[joint0, joint1]`，反馈名为 `[joint1, A]` 时，按名称重排反馈，默认输出名仍为 `[A, joint1]`。

| 输入形式 | 写法 |
| --- | --- |
| 标准整包 | `sensor_msgs/msg/JointState` 自动读取消息头时间、关节名、位置、速度和力矩。`sensor_msgs/msg/Imu` 自动读取消息头时间、姿态、角速度和线加速度。两者都可省略 `fields` 和 `units`。IMU 角速度默认 `rad/s`，线加速度默认 `m/s^2` |
| 自定义消息 | 用 `fields` 把测量量映射到点分路径，如 `{stamp: header.stamp, position: q, velocity: dq, effort: tau}`。自定义 IMU 可用 `role: imu` 指明用途 |
| 单关节 | `joint: joint0` 绑定标量。可加从零开始的 `index` 选择原厂数组元素。不同话题可分别提供同一关节的不同测量量 |
| 并列数组或结构体列表 | `fields.name` 指定名称字段。无名称时用 `joints: [joint1, joint0]` 声明数组顺序，未指定时按预设顺序。`fields.items` 指向列表时，关节字段相对每个元素解析，时间戳相对消息根解析 |
| 具名传感器 | `sensor`、`size`、`field` 对应项目传感器名、维度和消息路径。`field` 可为路径列表，分量可写成 `{field: values, index: 2}`。多路拼成一个向量时，用 `indices` 指明各自在项目向量中的下标，从零开始 |

每个项目关节的位置、速度和力矩各需一个实测来源。具名传感器的每个分量也只能有一个来源。多个别名共用同一物理话题时，来源（同一个 `node` 或同为 `source: bare_dds`）、类型和 QoS 要一致。映射中的 `fields.device_ok` 和 `fields.manual_takeover` 可选，声明后必须收到有效布尔值。任何一路报告故障或人工接管都会阻止继续写入。

[多话题示例](config/sim2real-mapped.yaml)可替换 [`examples/arm`](https://github.com/OpenLegged/onboard-magic-os/tree/main/examples/arm) **副本**中的 `config/sim2real.yaml`。`q1` 和 `q2` 分别订阅 `/q1` 和 `/q2`。`pressure` 从 `/q1` 的同一条消息读取 `foot.pressure`，控制器可用 `robot.sensor_data("pressure", size=1)` 访问。`motor0` 向 `/target0` 发送五个数值字段，`motor1` 向 `/target1` 只发送目标角。该示例用于离线校验。

#### 使用原生 DDS 收发话题

在 ROS 2 上查看 `ros2 topic info -v /joint_states`。如果唯一发布者的 `node_name` 和 `node_namespace` 都精确显示为 `_CREATED_BY_BARE_DDS_APP_`，可在 `io.inputs` 下用 `source: bare_dds` 替代 `node`。以下示例假设发布标准关节消息，使用自定义消息时仍要按实际类型填写字段映射。

```yaml
io:
  inputs:
    feedback:
      source: bare_dds
      topic: /joint_states
      type: sensor_msgs/msg/JointState
      qos: {reliability: reliable, durability: volatile}
```

仅在节点列表里找不到发布方、只有一个占位符、名称未知或存在多个发布者，都不能匹配。标准节点仍填完整名称，例如 `node: /device_manager_node`。同时填写 `node` 和 `source`（包括 `node: null`）、使用 `source: auto`，或在服务上填写 `source` 都会被拒绝。

指令接收端也显示这两个占位符时，在 `io.outputs` 的对应话题下用 `source: bare_dds` 替代 `node`。每个话题独立选择一种写法。ROS 服务仍须声明节点名。见 [Go2 收发示例](config/sim2real-go2.yaml)。

- **输入**要求同一话题只有一个发布者。**输出**要求同一话题只有一个接收者，包括记录器在内的额外订阅者也会阻止裸 DDS 输出。OMO 创建指令发布者前，原厂指令发布者必须退出。两侧均检查消息类型、可靠性与持久性。
- **真机运行、主动标定及停止阻尼**优先使用原生 ROS 2 C++ 扩展。扩展未安装或缺少裸 DDS 支持时，回退到 `rclpy`，需要安装对应消息的 Python 类型支持。两条路径都通过 ROS 图检查裸 DDS 端点的 GID，检测到端点变化时中止输出。C++ 还会逐条检查反馈消息的发布者 GID，Python 回退路径不做逐条检查。请在板端验证所需的收发频率。
- **检查时机**　采集只订阅反馈，不要求指令接收端在线。真机发送进程独立识别反馈来源，执行完 `on_start` 后再检查并绑定指令接收端。GID 由板端自动读取，无需写入工程。
- **升级提醒**　`source: bare_dds` 只描述通信方式。仅采集的工程请省略输出和硬件启停动作。已有输出的工程需重新核对标定、控制权和退出计划。占位符和 GID 都不能证明机身身份，首次使用前需现场确认网络只连接目标设备。

#### 按字段定义发送内容

普通输出需要手写 `fields`，包括使用标准消息时。选择提供默认字段的协议编码器后可省略 `fields`。把下面的 `outputs` 和 `command_hz` 合并到上文已有的 `io` 中。驱动按关节名接收绝对目标角，自行设置增益。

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
- `joint` 发送单关节标量。`joints` 选择并排列数组。普通输出没有指定选择项或发送路径时按预设 `jointNames` 发送全部关节。带 `encoder` 的数组必须显式指定顺序。数组顺序独立于反馈到达顺序和消息中的关节顺序。
- 每项至少映射一个数值字段，可另选 `name`、`id`、`stamp`、`sequence`、`meas_stamp` 和 `frame_id`。每个关节至少覆盖一个数值字段，同一关节的同一字段只可指定一次。可按关节或字段拆分话题。共用输出话题时，载荷路径不能冲突，消息头路径要一致。
- 输入和输出的 `units` 都可省略，默认采用 SI 单位。显式填写时按映射的数值字段列出单位，如 `units: {position: deg, velocity: deg/s}`。具名传感器按项目约定的单位提供原值。

| 数值字段 | 发送内容 | 默认单位 | 可选单位 |
| --- | --- | --- | --- |
| `position` | 目标角 `q_des` | `rad` | `deg` |
| `velocity` | 目标角速度 `dq_des` | `rad/s` | `deg/s` |
| `effort` | 直接力矩 `tau` 或前馈 `tau_ff` | `Nm` | — |
| `kp` | 刚度 | `Nm/rad` | `Nm/deg` |
| `kd` | 阻尼 | `Nm/(rad/s)` | `Nm/(deg/s)` |

当所有输出的数值字段都只有 `effort` 时，控制器提供直接力矩 `Effort.tau`，必须映射到动态字段。其余组合使用 `PositionPd`。项目可在 `PolicyController(robot, target=target, kp=kp, kd=kd, tau_ff=ff)` 中提供前馈力矩 `ff`，单位为 N·m。可传标量、按目标关节排列的向量或信号，省略时默认为零。仿真把前馈加到 PD 力矩后再限幅。真机发送前会检查实际映射的前馈是否在该关节的指令力矩范围内。

| `fields.joints` 中的写法 | 位置 PD 下的真机指令 |
| --- | --- |
| `effort: effort` 或 `effort: tau` | 将项目的 `tau_ff` 按标定方向写入对应的 ROS 字段，力矩可以单独使用一个话题 |
| `effort: {constant: 0}` | 保留 `effort` 字段并固定为零。若驱动的字段名为 `tau`，写 `effort: {field: tau, constant: 0}` |
| 省略 `effort` | 不映射力矩字段。停止阻尼要求保留该字段 |

旧配置需要删除输出层的 `effort_mode`。`feedforward` 保留原字段映射，`zero` 改用上表的常量写法。直接力矩项目只需保留原映射。旧选项会触发配置错误。固定零只作用于真机报文，仿真仍使用项目给出的前馈。

`limits.gains` 可省略。声明了某项增益范围时，工作值和实际下发值都须在该范围内。请核对驱动怎样处理未赋值字段和周期重发。若驱动把目标当成相对增量，每次重发都可能累加。正弦标定要求每个关节都映射 `position`，停止阻尼要求每个关节五个数值字段齐全。

#### 分别指定反馈和指令中的电机

收发使用同一下标、ID 或名称时，直接写 `joints[0]`、`joints[id=12]` 或 `joints[name=hip]`。例如 `FR_hip: joints[0]` 等价于在 `input` 写 `lowstate.joints[0]`、在 `output` 写 `lowcmd.joints[0]`。只配置了输入时，简写仅应用于输入。

同一个 `fields` 下只能有一个 `joints` 键，不同话题别名各有自己的 `fields`。使用简写时，每个已配置的方向都必须恰好有一个关节数组。编码器提供的默认数组和旧版平铺数组都计入，IMU、具名传感器和 `joint` 单关节标量不计入。原厂名称本身以 `joints[` 开头时，用 `joint_a: {name: "joints[0]"}` 指定字面名称。

同一方向有多个候选数组，或收发映射不同时，分开写明路径。`input` 引用 `io.inputs` 下的别名，`output` 引用 `io.outputs` 下的别名。只写一个方向时，另一侧保留项目同名和原有数组顺序规则。

```yaml
io:
  vendor_map:
    joint_a:
      input: lowstate.joints[3]
      output: lowcmd.joints[0]
    joint_b: joints[id=12]
    joint_c: motor_c
    joint_d:
      input: lowstate.joints[name=L_Ankle]
      output: lowcmd.joints[name=Motor_14]
```

| 选择方式 | 反馈 | 指令 |
| --- | --- | --- |
| `joints[3]` | 取收到的原始数组第 4 个元素，保留前面的空槽 | 写入发送数组第 4 个元素。收发两侧的下标都从 0 开始，与预设中的关节序号无关 |
| `joints[id=12]` | 每帧查找整数 ID 为 12 的元素 | 在该元素的 ID 字段写入整数 12。ID 要在 0 到 2⁶³−1 之间且符合 ROS 字段位宽 |
| `joints[name=X]` | 每帧按名称精确查找 | 写入名称 `X`。字符串简写 `joint_c: motor_c` 对收发两侧使用同一名称，`"12"` 也始终按名称处理 |

在 `fields.joints` 中用 `items` 指定实际数组，如 `motor_state`，用 `position`、`velocity` 等指定元素内的字段。并列数组可省略 `items`，也可沿用旧版平铺的 `fields`。路径中的 `joints` 指这组映射。名称和 ID 选择器默认使用 `name` 和 `id` 字段，原厂字段名不同可写 `name: label` 或 `id: motor_id`。使用 `fields.joints` 且未指定数组顺序时，仅有名称简写也会默认读写 `name`。旧版平铺字段未声明 `name` 时仍沿用原有顺序。

同一个输入的 `fields.imu` 可从消息根路径读取姿态、角速度和线加速度，和关节共用一次订阅、同一帧消息和外层时间戳。仅需关节反馈时可以省略 IMU。

使用 `source: bare_dds` 时只需在输入别名下声明一次，与 `topic` 同级。关节和 IMU 继承同一来源，不填写 `node`。

- 反馈允许有未用槽位。下标越界、找不到指定名称或 ID、重复命中、两个关节选中同一个槽位都会拒绝该帧。同一数组的路径集中写在一个别名下。多组数组无法唯一确定归属时，请显式写出路径。
- 发送时先保留指定下标，其余元素按预设顺序填入空位。显式 `joints` 顺序必须与下标一致。重复地址、冲突顺序和没有明确定义占位值的空槽会在加载时被拒绝。标定、策略和停机阻尼使用相同的发送映射。
- 并列 ID 数组要求每个发送元素都指定 ID。结构体列表混用 ID 和其他选择器时，未指定 ID 的元素保留消息默认值，此时不允许显式 ID 0。若驱动按 ID 分发全部指令，请为每个电机显式指定 ID。

[完整的单话题反馈示例](config/sim2real-routes.yaml)可用 `examples/arm` 副本离线校验。它从 `motor_state[3]` 读取 `joint0`，按名称查找 `joint1`，发送顺序为 `[joint1, joint0]`。使用新路径或共享 IMU 前，请同步更新 OMO 的原生 ROS 扩展。

#### 固定字段、补位与报文编码

用 `vendor_map` 指定关节与空槽的位置，用 `fields` 定义数据和常量，用 `encoder` 选择厂商协议。以下摘自 [Go2 离线示例](config/sim2real-go2.yaml)。完整示例从同一条 `LowState` 读取 12 个关节和 IMU，按实际电机顺序写入 `LowCmd`。

```yaml
io:
  outputs:
    lowcmd:
      source: bare_dds
      topic: /lowcmd
      type: unitree_go/msg/LowCmd
      encoder: unitree_go.lowcmd.v1
  vendor_map:
    FR_hip: joints[0]
    # 其余 11 个关节见完整示例
    $unused: joints[12:20]
```

`$unused` 只描述物理数组，不参与预设、标定、限位或控制维度。下标从 0 开始，`[12:20]` 包含 12、不含 20。收发共用空槽时可写单个下标、区间或路径列表，如 `$unused: ["joints[1]", "joints[4:6]"]`。只声明反馈空槽时可写 `$unused: {input: "lowstate.joints[12:20]"}`。下标必须小于 4096。重叠、空范围、与活动关节下标冲突都会阻止加载。

- 反馈在查找名称或 ID 前跳过空槽，保留原始下标。显式空槽超出实际消息长度时拒绝该帧。使用输入端 `$unused` 前须更新板端原生 ROS 扩展。
- 输出先排除空槽，再按指定下标和顺序放入关节。显式 `joints` 列表只列活动关节。空槽只可用于 `items` 数组，必须由编码器提供完整的单行占位值。指令中有未声明的空缺或协议没有定义占位值时，加载失败。
- Go2 的 `unitree_go.lowcmd.v1` 要求按 SI 单位写入前 12 项，显式保留 12 到 19 号发送槽。OMO 将协议规定的停止值写入这 8 项，最后按[宇树的原始结构布局](https://github.com/unitreerobotics/unitree_ros2/blob/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88/example/src/src/common/motor_crc.cpp)计算 CRC。示例未声明设备标定或控制权交接流程。现场仍须通过 ROS 端点身份和独占发送检查。

**常量写在对应字段下。** `fields` 中的常量从消息根赋值，`fields.joints` 中的常量写入每个活动元素。常量键使用实际 ROS 字段路径，值可为标量或标量数组。常量可独立使用，不能覆盖动态目标、重复赋值或用下标指定位置。下例展示了 Go2 编码器提供的完整默认字段，项目可以省略这段。若显式填写，协议会核对全部字段和常量。

```yaml
fields:
  head: {constant: [0xFE, 0xEF]}
  level_flag: {constant: 0xFF}
  gpio: {constant: 0}
  joints:
    items: motor_cmd
    position: q
    velocity: dq
    effort: tau
    kp: kp
    kd: kd
    mode: {constant: 1}
```

每个物理话题最多使用一个编码器。已编码的报文可周期重发，因此该话题不能同时映射发布时刷新的 `stamp`、`sequence` 或 `meas_stamp`。只使用字段常量的话题仍可使用这些字段。常量、空槽位置与占位值、编码器版本和解析后的字段均计入设备配置指纹。

#### 新增厂商编码器

在 OMO 仓库的 `src/omo/encoders/` 下增加一个 `<vendor>.py` 文件。文件名是厂商名，模块导出 `ENCODERS = {"packet.v1": PacketV1()}`，对应项目选择器 `vendor.packet.v1`。一个文件可导出多个报文和版本。安装包含该文件的 OMO 后即可按名称发现，无需修改注册表。项目 YAML 只能选择已安装的编码器，不能指定文件路径或导入项目代码。

每个编码器对象按以下约定实现。可参考同目录的 `unitree_go.py`。

| 成员 | 约定 |
| --- | --- |
| `message_type` | 匹配的 ROS 消息类型，如 `example_msgs/msg/Targets` |
| `fields` | 可选。与项目 `fields` 使用相同的语法，项目省略时生效 |
| `unused` | 可选。以相对元素的物理字段路径为键，给出单个空槽的完整值，包含所有动态字段和行常量。位置只由项目的 `$unused` 指定 |
| `validate(bindings)` | 加载时检查同一话题的全部绑定。参数是按声明顺序组成的元组。动态字段已平铺到 `fields`，常量按 `constants.packet` 和 `constants.joints` 分组，`unused` 是按升序排列的物理空槽下标。遇到不支持的组合抛出 `ValueError` |
| `encode(packet)` | 接收已完成关节映射、常量赋值和补位的字典，就地写入 CRC 等派生字段。不能改写已通过检查的目标值或依赖上次调用的状态。失败时抛出 `ValueError`，本批报文不会提交 |

协议布局或编码语义不兼容时，保留原版本并在同一文件增加新版本。提交前请用厂商提供的报文向量核对结果。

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

`action: damping` 只能作为 `on_stop` 首项，需提供正数 `kd` 和 `duration_s`，并单独核对设备和接口要求。停止增益直接写在生命周期中。旧预设中的 `limits.gains.safe_damping` 会触发迁移提示。保留该字段时，数值须与停止步骤的 `kd` 一致。未声明旧字段的阻尼步骤需要重新授权。写法如 `- {action: damping, kd: 1.0, duration_s: 0.25}`，示例数值不能直接用于真机。HIL 发阻尼还需确认仿真停止、配对仍有效等条件。首帧前撤销、接管失败和异常中断的处理见[正常结束与故障停机](real-ros-port.md#正常结束与故障停机)。命令成功或阻尼已发布都不能证明真机已停稳。

### 2.2 只读发现、采样与回放

**从已配对的 BotLab 项目助手开始**　设备空闲时可通过 [`robot.probe`](hil.md#项目助手的只读接口检查) 先查接口、再核对内存中的 I/O 草稿，无需先部署项目。

- `graph` 分页返回节点和话题，每页各最多 24 项。可用 `filter` 筛选话题，下一页将返回的 `next_offset` 作为 `offset`，保留同一筛选条件。只有订阅者的指令话题也会列出。ROS 1 未提供的 DDS QoS 值为 `null`。ROS 2 的裸 DDS 输入会标明 `source: bare_dds`，没有节点名。可查定义和核对草稿，不能用 `sample` 采样或授权输出。
- `schema` 要求现场已有的 `topic`、`type`。读取板上安装的消息定义，最多展开 24 种类型。若 `truncated` 为真，嵌套定义可能不完整。
- `sample` 还要求唯一发布方的 `node`。仅支持标准 `sensor_msgs/msg/JointState` 和 `sensor_msgs/msg/Imu`。最多等 2 秒、收 5 帧，返回最后一帧选定字段及完整性问题。短时接收频率不能用作 `io.command_hz`，反馈数组下标不能代替下发映射。
- `check` 接收解析后的 `profile`、关节和限制等 `preset` 字段及 `control_hz`，复用适配器编译规则，无需 ROS。`inspect` 还检查 ROS 端点、可用的 QoS、显式字段路径和已有的命令写入者。缺少厂商消息定义时应先核对 ROS 工作空间。现场定义只能证明字段存在，具体语义、单位和电机顺序需要驱动资料。

检查范围为 `draft_io_without_model`。`ready` 只反映当前草稿的 `pending` 是否为空，还需逐项查看 `differences`。这些查询不加载机器人模型、不创建指令发布者、不调用驱动服务，也不能替代完整的项目检查、标定和运行授权。网页会把选定的反馈数据与诊断提供给本轮配置的 AI 模型。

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

网页仿真、Python、HIL 和真机共用项目的 **`*.preset.yaml`**。在已安装运行时的环境中，执行 `botlab preset assets/robot.xml --out robot.preset.yaml` 可从编译后的 MJCF 新建预设。需要自动添加电机时加上 `--auto-actuators`。命令不会覆盖已有文件。示例数值仅说明格式。

```yaml
kind: robot
actionDimension: 2
jointQposOffset: 0
jointQvelOffset: 0
jointNames: [joint0, joint1]
limitPdTargetToJointRange: false
kp: [10, 20]
kd: [0.5, 0.8]
limits:
  position: {joint0: [-2, 2], joint1: [-1.5, 1.5]}
  velocity: [-5, 5]
  effort: {joint0: [-8, 8], joint1: [-10, 10]}
  gains:
    kp: [0, 25]
    kd: [0, 1]
  slew: {joint0: 2.0, joint1: 3.0}
  torqueSpeed:
    joint0: {max_effort: 8, rated_speed: 2, no_load_speed: 5}
    joint1: {max_effort: 10, rated_speed: 2, no_load_speed: 6}
```

`jointNames` 按模型原生顺序列出 `actionDimension` 个唯一名称。逐关节映射须恰好覆盖全部名称。主动机器人的维度、名称、状态偏移、位置和力矩范围可由模型补全。解析会提示缺项、旧字段和同义范围差异，不会回写用户文件。映射错误或无法可靠推导必需值时须补正。已完整声明旧布局的工程可保留仅仿真的兼容路径。真机输出前必须确定位置和力矩边界。

`initialQpos` 和 `initialQvel` 控制仿真初态。策略读取默认角时优先取 `defaultJointPositions`。缺省时会尝试截取 `initialQpos` 的关节段，首次使用会收到迁移提示。两者都无法提供所需数据时才报错。

| 预设中的字段 | 格式和含义 |
| --- | --- |
| 顶层 `kp`、`kd` | 实际工作增益，也用于正弦标定和保持。可写统一数值或按 `jointNames` 排列的数组 |
| `limits.position`、`limits.velocity`、`limits.effort` | 目标角（rad）、角速度（rad/s）、力矩（N·m）范围。每项独立选择统一的 `[min, max]` 或逐关节范围映射 |
| `limits.gains.kp`、`limits.gains.kd` | 允许的增益范围。每项可写统一的 `[min, max]` 或逐关节范围映射，增益不能为负。工作增益须在相应范围内 |
| `limits.slew` | 统一正数或逐关节正数映射。限制相邻目标角或直接力矩每秒的变化量。与目标速度分开检查，原样重发不重置计时 |
| `limits.torqueSpeed` | 每个关节一条曲线，峰值力矩 `max_effort`（N·m）、额定转速 `rated_speed` 和空载转速 `no_load_speed`（rad/s）均为正数，额定转速须低于空载转速 |

例如 `slew: 2` 限制目标角每秒变化 2 rad。相邻新目标相隔 20 ms 时，允许变化 0.04 rad，目标速度写成零也须满足这项限制。转速限矩曲线从额定转速到空载转速线性降低驱动方向的允许力矩，制动方向仍受峰值和静态力矩范围约束。

- **数值来源**　显式 `limits.position`、`limits.effort` 和 `limits.torqueSpeed` 优先于旧的 `jointPositionLimits`、`effortLimit` 和顶层 `torqueSpeed`。旧力矩幅值转换为对称范围。缺失的位置和力矩才从 MJCF 补全。原生位置或速度执行器的控制范围不能当作力矩范围。对称 PD 预算取 `min(-min, max)`，须为正数。
- **位置**　`position: {hip: [-1, 1], wheel: null}` 表示轮关节明确无界。模型未启用机械限位时，仿真可按无界运行。真机需显式确认无界关节。`limitPdTargetToJointRange` 只控制 PD 目标角检查。生成工具显式写入 `false`。省略开关时优先兼容 `runtime.yaml` 的 `limit_pd_target_to_joint_range` 并提示迁移。两处都省略时，手写 `limits.position` 会保留原来的检查并告警。旧顶层 `jointPositionLimits` 和从 MJCF 补齐的范围不会自动开启检查。
- **主动检查**　自动补全供策略读取，不会为仿真追加限幅。显式配置的速度、增益和变化率范围才参与相应校验。需要平台按转速限矩时写 `limits.torqueSpeed`。旧顶层 `torqueSpeed` 会提示迁移，浏览器和 Python SDK 仿真仍把它当作策略数据，OMO 仍对直接力矩电机执行原有限矩。两者同时存在时只启用嵌套曲线。模型的物理约束、真机输出校验和独立设备保护仍有效。
- **正弦标定**　速度和增益范围均可省略。标定时须有匹配 `calibration.device_id` 的 `calibration.sine_max_velocity`（统一正数或逐关节正数，rad/s），或提供 `limits.velocity`。两者都有时取交集。振幅 A 和频率 f 须满足双向峰值速度 `2πfA`、幅度的 PD 力矩预算以及 `2f < command_hz`，运行中继续检查反馈。详见[关节标定](real-ros-port.md#关节标定)。
- **部署**　网页把每个机器人解析后的值、参数来源及模型和预设文件的 SHA-256 放入归档中的 `.omo/robot.json`。板端用实际文件复核。旧归档仍可读取，检查设备配置时不会执行控制器。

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

`cpu_affinity` 接受小写的 `auto`（默认，优先大核）、`big`（大核）或 `little`（小核）。只影响板端 HIL 控制器和真机策略计算进程。Linux 上在服务允许的 CPU 范围内按 `cpu_capacity` 区分大小核，无法区分时保留继承的绑定。服务在启动控制器解释器前完成选核，模型加载、控制周期和新建的推理线程继承该绑定。运行日志 `omo-affinity` 会记录选择结果。服务解包和校验项目时可使用启动时允许的全部核心。选核不改变 ROS 指令发送、关节标定或 NPU 加速设置。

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
