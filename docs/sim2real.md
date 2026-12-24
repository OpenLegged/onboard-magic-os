# Sim2Real 机型配置与设备契约

`config/sim2real.yaml` 随 BotLab 项目部署，定义真机接口、单机标定与板端启停步骤。先按操作选择所需配置，再用[空白模板](config/sim2real.yaml)和[双关节示例](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/sim2real.yaml)对照填写。系统分工见 [OMO 架构](architecture.md)，网页同步步进和指标见 [HIL](hil.md)，现场操作见[真机调试](real-ros-port.md)。

| 操作 | 清单和接口要求 | 会执行项目启停步骤吗 |
| --- | --- | --- |
| 纯网页仿真、原生离线仿真 | 仿真本身使用运行参数和预设 | 不执行 |
| 网页 HIL | 清单可省略。仅需执行交接命令时可只写 `lifecycle`。含阻尼时须提供可解析的机型清单和[阻尼所需接口](real-ros-port.md#正常结束与故障停机) | 按声明执行。**可能操作真机** |
| 只读采集 | 需要关节状态及映射，IMU 可选。按设备匹配结果应用已有的标定项 | 不执行 |
| 真机关节标定 | 关节反馈、位置 PD 输出、保持增益和有效停止方式。无需 IMU 或完整标定 | 必须显式声明 `lifecycle` |
| 真机策略运行 | 关节及项目所需的传感器反馈、与设备 ID 匹配的完整标定、项目所需的指令接口和有效停止方式 | 必须显式声明 `lifecycle` |
| 录制回放 | 核对清单、录制设备和标定。可选执行项目计算 | 不执行 |

## 1. 配置归属

以 Q1 Boxing 为例，预设和运行参数由控制器与真机适配共用。

```text
Q1-Boxing/
  main.py
  controller.py
  q1.preset.yaml
  config/
    runtime.yaml
    sim2real.yaml
  assets/
```

| 配置来源 | 负责声明 | 使用场景 |
| --- | --- | --- |
| BotLab 项目 | 模型、控制器、策略和动作资源，观测来源、历史初始化、动作语义 | 全部 |
| [`config/runtime.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/runtime.yaml) | 项目名、策略频率、物理频率及可选的过渡时长、重力偏差检查和 PD 目标角范围开关 | 项目控制器、OMO 仿真与实测回放 |
| [`*.preset.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/arm.preset.yaml) | 原生关节名称、策略与电机顺序、默认姿态、动作缩放、增益、位置范围和转速限矩曲线 | 控制器和绑定预设的真机适配 |
| 项目中的 `config/sim2real.yaml` | 原厂接口、关节与传动映射、能力、硬件限位、控制权、保护、自检、板端推理线程数和 CPU 选核。其 `calibration` 段记录单机身份、标定版本、关节方向与零位、IMU 安装旋转与零偏 | 真机、录制回放及 HIL 的推理与项目启停 |
| 本次运行选择 | 项目版本、目标设备、场景、连接、命名空间、时钟与调度方式 | 全部 |

**运行参数**　以下为 `config/runtime.yaml` 示例。`_label` 只用于 BotLab 界面显示。`transition_s` 由需要起始过渡的控制器显式使用，单位为秒。

```yaml
_label: {en: Simulation, zh: 仿真配置}
name: Q1 Boxing
control_hz: 50
physics_hz: 500
transition_s: 0.4
gravity_guard: {reference: assets/gravity.csv, threshold_deg: 30.0, count_threshold: 1}
```

在 `controller.py` 中通过 `read_config("config/runtime.yaml")` 读取运行参数，将 `name`、`control_hz`、`physics_hz` 传给 `project()`，通过 `Robot(..., preset="q1.preset.yaml")` 加载预设。BotLab 工程树中的「已接入」只表示文件被项目代码引用，不代表设备已连接或启停步骤已授权。

运行参数、预设和真机清单都随项目打包。更改标定会改变项目内容摘要。共享项目时请检查设备标识与标定数据，换机时更新对应标定。

### 板端推理线程数

板端 HIL 和真机策略共用 ONNX Runtime 的单算子线程数，默认为 1。要将某个项目改为 2 个线程，请在 `config/sim2real.yaml` 顶层添加以下配置。HIL 项目可以只写这一段，无需补齐真机清单。

```yaml
inference:
  ort_threads: 2
```

`ort_threads` 只接受 1 到 64 的整数，不能写成字符串、浮点数或布尔值。板端服务显式设置的 `OMO_ORT_THREADS` 优先于项目配置。此设置不影响浏览器本地仿真。

### 板端控制器选核

板端 HIL 控制器和真机策略计算进程默认优先大核。要把某个项目固定在大核或小核上，在 `config/sim2real.yaml` 中添加以下配置。已有 `inference` 时，只需在同一段添加 `cpu_affinity`。

```yaml
inference:
  cpu_affinity: little
```

`cpu_affinity` 只接受小写的 `auto`（默认，优先大核）、`big`（大核）或 `little`（小核）。选核不改变常驻服务、ROS 指令发送进程或关节标定的 CPU 绑定，也不改变模型的 NPU 加速设置。

`auto` 下，服务启动时允许的 CPU 里认得出大核时，控制器在解释器启动之前就绑到大核：导入、项目模型与控制图的编译、推理会话的建立和控制周期都在大核上，进程之后建立的线程（含推理与数值库线程）继承同一份 CPU 掩码。运行日志写一行 `omo-affinity: auto requested, big CPUs [...]`。认不出大核时——拓扑未知（例如 systemd 或 `taskset` 已把服务限制在同一类核心上）、没有大核，或 cgroup cpuset / CPU 掩码不允许使用这些核心——控制器沿用启动时继承的 CPU 集合，同样写一行 `omo-affinity`（如 `omo-affinity: auto requested, no distinct CPU clusters available, inheriting affinity`）。显式选择 `big` 或 `little` 时控制器从头到尾只在所选核心上。服务自己解包、校验项目的一次性工作用服务启动时允许的全部核心，服务线程本身仍留在小核。

在 Linux 上，OMO 按 `cpu_capacity` 区分大小核，只在服务启动时允许的 CPU 范围内选择。若无法区分，例如 systemd 已将服务限制在同一类核心上，显式选择大核或小核时会保留继承的 CPU 绑定。运行日志中的 `omo-affinity` 会列出选定的 CPU 编号或沿用原绑定的原因。

修改线程数或选核设置后，重新部署项目并启动新一轮运行即可，无需重启板端服务。若 `lifecycle.on_stop` 包含阻尼，清单内容参与[启停授权](#板端控制权交接)校验，可能需要重新确认授权。

## 2. 真机适配

### 2.1 机型配置清单

将[空白模板](config/sim2real.yaml)复制到项目的 `config/sim2real.yaml`。传入项目目录时，OMO 只在这个固定路径查找清单，也可直接指定该文件。先填写 `robot.model`，再按操作补齐参数。保留模板中的必填键，尚未配置的值可先写 `null`。

**复用项目参数**　在 `robot` 下添加 `preset: q1.preset.yaml`，使用与 `Robot(..., preset=...)` 一致的项目相对路径。加载时，OMO 从指定的预设和 `config/runtime.yaml` 读取下表各项。未绑定预设时，在清单中直接填写关节顺序、频率和限位。

| 真机清单中可由项目提供的字段 | 来源 |
| --- | --- |
| `joints.canonical_order` | 预设中的 `jointNames`，按模型原生顺序排列，名称唯一，数量与 `actionDimension` 相同 |
| `io.rates.control_hz` | 运行参数中的 `control_hz`。设备发送频率 `io.rates.command_hz` 仍由真机清单声明 |
| `limits.position` | 预设中的 `jointPositionLimits`。设备侧可单独声明更窄的角度范围 |
| 关节标定使用的保持增益 | 预设的 `kp` 和 `kd`，按 `jointNames` 原生顺序读取，标量对所有关节生效。显式配置的 `behaviors.hold` 优先 |

绑定预设时，必须从清单中删除 `joints.canonical_order`、`io.rates.control_hz` 以及整个 `conditioning` 和 `simulation` 段，即使值为空也会被拒绝。预设含 `jointPositionLimits` 时，省略 `limits.position` 才会继承该范围，显式写 `null` 表示仍待填写。若预设不含范围，保留 `limits.position` 键。[实测计算](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/replay.py)要求项目只含一台机器人，并核对控制器实际使用的预设、模型原生关节顺序、转速限矩曲线和 PD 目标角范围开关。

字段和类型以[清单校验器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/adapter/manifest.py)为准。保留模板中的必填字段，未核实的值可填 `null`。读取完整清单时会拒绝重复键、已定义结构中的未知字段和缺失的必填字段。允许省略的项包括 `limits.slew`、`behaviors.hold`、`io.imu`、`io.clocks`、`io.freshness`、`protection` 及其子项、`calibration`、`inference` 和 `lifecycle`。是否允许启动由具体操作决定。

| 字段 | 子项与含义 |
| --- | --- |
| `adapter` | `id` 为项目内的真机配置标识，`version` 为配置版本，`interface_version` 当前为整数 `1` |
| `robot` | `model`、`hardware_revision` 标识型号和硬件修订。可选 `preset` 绑定项目预设。填写 `model_asset` 时，实测计算会核对 `path` 与工程机器人资源的相对路径，并校验该文件的 `sha256` |
| `conditioning`（仅未绑定预设的独立清单可选） | 逐关节转速与力矩曲线、目标角处理、实测初态过渡与重力偏差检查，详见 2.3 |
| `capabilities` | `sensors` 列出可提供的传感器。用[输出字段](#按字段定义发送内容)指定设备接收的指令 |
| `joints` | `canonical_order` 定义规范顺序，`vendor_map` 从规范名映射到原厂名，`groups` 按规范名分组 |
| `joints` 的传动项 | `state_space`、`command_space` 说明反馈与指令所在空间，`transmission_plugin` 标识转换实现 |
| `limits` | `position`、`velocity`、`effort` 和 `gains` 分别限制位置、速度、力矩和增益。可选的 `slew` 限制控制器目标角或直接力矩的变化率 |
| `behaviors` | `standby`、`stop`、`hold`、`stand` 分别描述待机、停止、保持和站立行为 |
| `io` | `inputs` 和 `outputs` 描述[话题映射](#按项目名称绑定-ros-话题)，兼容 `joint_state`、`imu` 和 `joint_command`，可选 `services` 列出服务，`rates`、`qos`、`clocks`、`freshness` 描述频率、服务质量、时钟和时效 |
| `inference` | `ort_threads` 指定[板端推理线程数](#板端推理线程数)，`cpu_affinity` 用于[板端控制器选核](#板端控制器选核) |
| `lifecycle` | `on_start`、`on_stop` 分别列出启动和停止步骤。可选 `command_timeout_s` 为单条命令的超时秒数，默认 25 |
| `protection` | `sender_watchdog` 和 `hal_or_hardware_watchdog` 分别描述发送端超时处理和底层独立保护 |
| `selfcheck` | 只读自检列表 |
| `calibration` | `schema` 为 `omo.calibration.v1`，`device_id` 标识目标设备，`version` 为标定版本。型号和适配版本沿用同一文件的 `robot`、`adapter` |
| `calibration.joints` | 按 `joints.canonical_order` 中的关节名填写 `direction`（+1 或 −1）和 `zero_rad`（模型零位时的传感器读数，单位为弧度）。只读采集和关节标定可省略未标定的关节或字段 |
| `calibration.imu` | 传感器到机体系的单位四元数 `sensor_to_body_wxyz`，以及传感器系三轴零偏 `gyro_bias_rad_s`、`accel_bias_m_s2` |

**标定版本**　省略 `calibration.version` 或写 `auto` 时，OMO 对去掉版本字段的标定内容按键排序、序列化为 JSON 并计算 SHA-256 作为版本号。也可填写非空字符串或非负整数，整数 `1` 与字符串 `"1"` 等价。显式写 `null` 表示标定仍未完成。自动版本只用于识别标定内容变化，不能证明参数经过实测。

**逐项换算**　只读采集和正弦标定仅应用与设备 ID 匹配的标定项。未绑定设备时，OMO 只换算单位。若指定了其他设备的 ID，仍可读取传感器坐标，但不能启动真机输出。

- 关节的方向和零位独立生效。省略或填 `null` 的方向按 +1、零位按 0 rad 计算，已填项照常生效。这些临时值不会写回项目。
- 只读采集时，IMU 的安装四元数须四项齐全才旋转。角速度和加速度的零偏按分量独立扣除。例如 `gyro_bias_rad_s: [0.01, null, -0.02]` 只修正传感器系的 X、Z 轴。四元数缺项时仍会扣除已填零偏，向量保留在传感器系。

**按操作检查**　[网页真机调试](real-ros-port.md#标定和策略各需要哪些数据)分别判断关节标定和策略运行能否启动。关节标定无需 IMU，未填的 IMU 参数不影响关节换算。策略运行仍需设备 ID 匹配、所用关节的完整标定和所有已配置的输入。若策略需要 IMU，还须补齐安装旋转和三轴零偏。

**检查整份清单**　在仓库根目录使用装有 PyYAML 的 Python 环境执行以下只读检查。

```sh
PYTHONPATH=src python -m omo adapter check examples/arm --json
```

退出码 `0` 表示没有待核实项，`2` 表示仍有 `pending` 字段，`1` 表示清单读取或校验失败。[机械臂示例](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/sim2real.yaml)包含虚构的标定数据，部分行为与保护项仍为空，预期返回 `2`。

**校验边界**　`ready: true` 仅表示整份清单通过结构检查且没有待核实项。`pending` 包括可选项和当前操作用不到的字段，不需要为清空列表虚构参数。机型配置拒绝用空映射代替未核实的接口、限位或保护条目，也拒绝多个规范关节映射到同一原厂名。检查命令不查询 ROS 图，不执行控制权命令，也不授权输出。

#### 按项目名称绑定 ROS 话题

先在预设的 `jointNames` 定义项目关节名。控制器可以按名称读取，也可以保留整组读取。换驱动时，只要项目关节名和输入语义不变，就能复用控制器。

```python
q = robot.joint("joint0").position()
dq = robot.joint("joint0").velocity()
pressure = robot.sensor_data("pressure", size=1)
```

[多话题示例](config/sim2real-mapped.yaml)可替换 `examples/arm` 副本中的 `config/sim2real.yaml`。它把两个关节分别绑定到 `/q1` 和 `/q2`，从第一条消息再读一个压力值。`/target0` 接收五个数值字段，`/target1` 只接收目标角。示例中的接口和标定仅用于离线校验。要在仿真中使用上面的压力信号，还需给模型添加同名传感器。

| 设备提供的数据 | 配置方式 |
| --- | --- |
| 一条标准关节状态消息 | 保留原来的 `io.joint_state`，或在 `io.inputs` 中声明一项，填写 `node`、`topic` 和 `type: sensor_msgs/msg/JointState`。标准整包可省略字段和单位 |
| 每关节一个话题 | 为每个关节写一项 `joint`。例如 22 路就声明 22 项。若别名与项目关节名相同，可以省略 `joint` |
| 多关节共用数组 | 用 `joints: [joint1, joint0]` 规定固定顺序，或通过 `fields.name` 按原厂名重排。标量绑定也可用从零开始的 `index` 选择数组元素 |
| 多关节共用结构体列表 | 用 `fields.items` 指向列表，关节名和数值路径相对单个元素解析。时间戳始终相对整条消息解析 |
| 同一关节的位置、速度和力矩分开发送 | 让多个输入绑定同一个 `joint`，各自只写所提供的字段及对应单位 |
| 独立传感器或已有消息中的附加数据 | 填写 `sensor`、`size` 和 `field`。控制器用同名、同维度的 `sensor_data` 读取标量或一维数值数组 |
| 整包、分组或逐关节下发 | 保留原来的 `io.joint_command`，或改用 `io.outputs`。用 `joint` 发送标量，用 `joints` 发送数组，省略两者时按项目顺序发送全部关节。输出分组独立于输入 |

**字段和名称**　`io.inputs` 和 `io.outputs` 下的键是本项目内的别名。每项都用 `node`、`topic`、`type` 指定 ROS 端点。字段路径用点分隔。多个别名可共用同一物理话题，节点、类型和 QoS 需要一致。OMO 只创建一个订阅或发布器。共享输出须使用不同的载荷字段路径和一致的消息头路径。单个绑定可设置 `qos`，输入和输出分别继承 `io.qos.joint_state` 和 `io.qos.joint_command` 的默认值。

**覆盖与校验**　关节空间控制要求每个项目关节的位置、速度、力矩各有一个实测来源。输出可按关节和字段拆分，每个关节至少发送一个数值字段，同一关节的同一数值字段只能映射一次。状态接口不要求存在名为 `/joint_states` 的话题。未填写 `vendor_map` 时，映射输入按同名处理。保留 `io.joint_state` 时可同时增配具名传感器。沿用原来的 `io.imu` 或在输入中用 `role: imu` 指定 IMU。使用映射且控制器、保护逻辑都不依赖 IMU 时，可省略 IMU 及其标定。

**时序与状态**　`io.clocks` 可逐别名指定 `ros`，也可用 `joint_state: ros` 设置默认值。采集时保留每个原始包和接收时间。回放时从原始包重建状态，按最早的测量检查时效，按最早与最晚测量的时间差检查偏差。板端实时运行可在 `clocks: null` 时使用接收时间，无法据此推算传输延迟。多个输入声明设备健康状态时，所有声明都要为真才视为健康。任一路手动接管都会生效。

**传感器分量**　`sensor` 是 BotLab 项目中的名称，`size` 和分量顺序由项目决定。可以用一个 `field` 读取整列，也可以把同一条消息中的多个数值按项目需要重新排列。例如，下面的配置把腕部力矩消息中的三个分量映射到 `robot.sensor_data("wrist", size=3)`。若改用数组，可将其中一个分量写成 `{field: values, index: 2}`。传感器原值按项目所需单位提供。

```yaml
io:
  inputs:
    wrist_feedback:
      sensor: wrist
      size: 3
      node: /arm/driver
      topic: /arm/wrench
      type: geometry_msgs/msg/WrenchStamped
      fields: {stamp: header.stamp}
      field: [wrench.force.z, wrench.force.x, wrench.torque.y]
```

同一个项目向量也可以由多条话题拼成。每项写相同的 `sensor` 和项目总维度 `size`，用 `indices` 指定写入项目向量的位置，从 0 开始。比如下面两路输入在项目里合成 `robot.sensor_data("foot_load", size=2)`，左脚在前，右脚在后。每个分量必须有且只有一个来源。这里的 `indices` 指项目侧位置，`field` 中的 `index` 指真机消息里的数组下标。

```yaml
io:
  inputs:
    right:
      sensor: foot_load
      size: 2
      indices: [1]
      node: /feet
      topic: /right/load
      type: geometry_msgs/msg/WrenchStamped
      fields: {stamp: header.stamp}
      field: wrench.force.z
    left:
      sensor: foot_load
      size: 2
      indices: [0]
      node: /feet
      topic: /left/load
      type: geometry_msgs/msg/WrenchStamped
      fields: {stamp: header.stamp}
      field: wrench.force.z
```

**反馈与发送**　单话题和多话题都可使用原生周期发送。启动时，C++ 绑定字段和关节顺序，后台接收线程按物理话题分别更新缓存与接收时刻。同一话题的多个字段共享一个计时器。输入短暂错位时沿用上一组仍有效的完整样本，保留其原始时间。关节标定或策略更新目标时一次准备整组指令。发送线程每周期更新消息头，检查有效期并依次重发缓存中的消息。不同话题可能在不同时刻到达，已发出的消息无法撤回。目标板上的耗时和抖动还取决于话题数量、驱动与调度。

#### 板端控制权交接

**HIL 的策略只控制网页，但板端启停命令和阻尼可能使真实设备运动。** 单纯部署、选择版本、只读采集和离线回放都不会触发这些步骤。

在 `config/sim2real.yaml` 中按执行顺序填写两个列表，无步骤时用 `[]`。下面用 `echo` 演示命令顺序。

```yaml
lifecycle:
  command_timeout_s: 5
  on_start:
    - command: [echo, "prepare"]
    - command: [echo, "begin"]
  on_stop:
    - command: [echo, "finish"]
```

**命令**　`command` 是非空的程序名和参数列表。[执行器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/authority.py)以板卡服务用户身份在 `/` 目录直接运行程序，使用固定的系统 `PATH` 和有限的环境变量，关闭标准输入，不做 shell 展开。命令需能非交互运行。OMO 不查询原厂程序的历史状态。只有退出码 0 表示成功，已处于目标状态的命令也应返回 0。`command_timeout_s` 限制每条命令，默认 25 秒。

**授权**　两个列表均为空时不需要启停授权。否则，首次使用或有效配置变更时，在 BotLab 核对可信项目、目标设备、构建版本、命令与阻尼参数，再勾选同意并保存。保存不会启动项目。真机运动在每次启动时还需要[单独确认](real-ros-port.md#标定和策略各需要哪些数据)。

[授权模块](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ownership_approval.py)在保存时核对当前配对连接、一次性请求、当前构建和配置摘要。板卡持久保存的是项目 ID 与有效 `lifecycle` 共同计算的摘要。含阻尼时还纳入清单和解析后的机型参数。仅换构建、摘要未变时可以沿用授权。安装器托管的 SSH 和直连会话共用项目授权，断开连接不会清除它。新会话仍需重新采集并确认真机动作。请只使用可信电脑、板卡和网页来源。同源脚本也能提交授权，本机进程可以伪造来源。

**执行顺序**

1. 管理服务核对授权。HIL 含阻尼时先检查设备 ID 和阻尼配置。真机标定与运行先完成[采集预检](real-ros-port.md#调试任务生命周期)，再由发送进程接管。
2. 在设备锁内依次执行 `on_start`。启动序列未完成就报错、超时或取消时，不再运行剩余步骤，也不执行 `on_stop` 或自动回滚。已执行的命令可能改变设备状态。
3. 启动序列完成后，HIL 启动仿真控制宿主，暂停、继续和原地重置都不重跑命令。真机发送进程检查现场 ROS 图、指令接收方、独占写入权和新反馈，检查通过后才能开始控制。
4. 按下表决定是否执行 `on_stop`。停止步骤首次失败即中止，重复停止不会重试。记录中的 `lifecycle.on_start`、`lifecycle.on_stop` 表示已完成的步骤数，`lifecycle.failed` 记录停止失败原因。断电或管理进程被强杀时无法保证执行完成，重启不会重放命令。

| `on_start` 成功后的情形 | 停止步骤 |
| --- | --- |
| HIL 只配置命令 | 宿主结束后执行停止列表，宿主启动失败或异常退出时也会尝试 |
| HIL 配置阻尼 | 自然结束或页面主动停止、仿真已确认停止、原页面仍配对且未强制终止时，独立进程才检查现场并发送阻尼。缺少确认或阻尼失败时不执行后续命令 |
| 真机接管检查失败，尚未进入可输出状态 | 仅配置命令时尝试执行停止列表。含阻尼时不发阻尼，也不执行后续命令 |
| 真机进入可输出状态后 | 正常结束时停止周期发送，按顺序执行 `on_stop`。执行外部命令前先移除指令发布者。首帧前撤销和异常中断见[正常结束与故障停机](real-ros-port.md#正常结束与故障停机) |

`action: damping` 仅可放在 `on_stop` 首项，须提供正数 `kd` 和 `duration_s`。每个关节都须映射 `position`、`velocity`、`effort`、`kp`、`kd`。HIL 阻尼使用关节传感器坐标，不需要 IMU 或完整零位标定，须显式填写 `io.qos.joint_state` 和 `io.qos.joint_command`。真机策略和标定可省略输入 QoS，详见[输入订阅设置](real-ros-port.md#只读监控)。发布阻尼成功不能证明设备已经停机。

**迁移旧配置**　真机停止仅执行 `lifecycle.on_stop` 指定的步骤。`io.services.stop` 不会触发自动服务调用，`protection.stop_receipt` 和 `io.joint_state.fields.stopped` 均可省略。旧项目若依赖停机服务，应把调用及必要的检查写入停止命令。`on_stop: []` 表示停发后无额外动作。

将旧清单移到 `config/sim2real.yaml`，核对型号、配置标识和版本后，将独立标定移到 `calibration`。移除旧的重复身份字段、`ownership` 和 `behaviors.stop.mode: hold_last_target`，改用上面的启停列表。没有实测标定时可写 `calibration: null`，不要用默认姿态或策略偏移推算单机零位。

### 2.2 只读发现、采样与回放

安装 OMO 后，在仓库根目录使用[机械臂项目](https://github.com/OpenLegged/onboard-magic-os/tree/main/examples/arm)离线验证。前两条命令只读取配置和录制文件。最后一条会执行项目代码，需要运行时依赖，请只对可信项目使用。

```sh
omo adapter list-io examples/arm
omo adapter replay examples/arm examples/arm/recording.json --device-id demo --json
omo adapter replay examples/arm examples/arm/recording.json --device-id demo --compute --json
```

在已经加载 [ROS 1 或 ROS 2 环境及原厂消息包](real-ros-port.md#板端依赖)的设备上，`PROJECT` 指向设备上的 BotLab 工程目录，`DEVICE_ID` 为实际设备标识。下面的命令查询现场图并将十对原始样本保存到本地。

```sh
omo adapter inspect "$PROJECT" --timeout 6 --json
omo adapter inspect "$PROJECT" --samples 10 --device-id "$DEVICE_ID" --raw --json > capture.json
```

| 操作 | 核验范围 |
| --- | --- |
| `omo adapter list-io PATH` | 离线列出节点、话题、服务、类型、方向与 QoS。输入端点方向为 `read`，指令端点为 `write`，服务为 `call`，均从 OMO 一侧描述 |
| `omo adapter inspect PATH` | 查询 ROS 图，比对节点全名和消息类型，ROS 2 还比对可靠性与持久性。报告缺失端点、多个输入发布者和现有指令写入者。服务仅核对名称、类型与提供方 |
| `inspect --samples N --device-id ID` | 按清单订阅所有输入，收齐各路最新消息后生成一个样本，记录原始数据及接收时间。项目内的标定完整时自动映射为状态。使用 `--raw` 或标定尚未完成时仅保留原始样本。采样等待使用 `--timeout` 指定的秒数。ROS 2 还会等待相同时间进行发现，ROS 1 直接查询 Master 和节点 |
| `omo adapter replay PATH RECORDING` | 按 `--device-id`、内嵌标定和录制信息核对设备、机型及版本。标定不完整或身份不符时拒绝映射。可用 `--compute` 执行当前可信项目，或用 `--project` 显式指定同一项目，按控制频率计算拟输出，核验观测、关节、控制模式与静态限位 |

使用 `--reference baseline.json --atol 0.000001` 可逐项比较回放报告中的状态和拟输出，默认绝对容差为零。退出码 `0` 表示本次只读操作没有发现差异，`2` 表示存在差异，`1` 表示操作失败。报告中的 `pending` 独立列出完整配置的待核实项。

[ROS 端点](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/graph.py)按机型清单描述。话题端点使用 `node`、`topic` 和 `type`，服务使用 `node`、`service` 和 `type`。名称均为绝对路径，类型格式为 `pkg/msg/Type` 或 `pkg/srv/Type`。`io.qos` 按话题角色声明 `reliability`、`durability` 和本地队列深度 `depth`。ROS 2 现场发现的深度可能未知，报告仅展示该值。ROS 1 使用相同的类型和配置格式，详见[类型和队列](real-ros-port.md#ros-1-的类型和队列)。ROS 图是发现时的快照，不能证明独占控制权。

ROS 1 的原生扩展从 `genpy` 消息类读取字段布局。将 `io.joint_command.fields.sequence` 映射到 `header.seq` 时，C++ 路径会保留 OMO 序号，`rospy` 路径会覆盖顶层消息中的这个字段。若两种路径都要保留 OMO 序号，选用消息中的独立字段。

采样摘要 `quality` 按每路回调统计接收频率，按配对样本检查关节数、IMU 完整性与时间戳。未配置 `fields.stamp` 时，摘要优先读取存在的 `header.meas_stamp`，该字段不存在时才读取 `header.stamp`。摘要列出 `stamp_field` 和 `invalid_stamps`，零值不会被发布时间填补。摘要不使用校准数据，无法验证时钟同步、设备身份或控制能力。

输入的 `fields` 使用点分路径。`joint_state` 支持并列数组，或由 `items` 指定关节列表，再按每项相对路径取值。`stamp` 在消息根部解析，支持秒数或 ROS 的 `sec`、`nanosec`。离线实测回放要求各路源时间戳采用共同的 ROS 时钟。重复、逆序、过期、未来或跨传感器偏差超过 `max_skew_s` 的样本会被拒绝。网页真机调试另支持[按板端接收时间检查](real-ros-port.md#真机输出的时钟与超时)。

[示例中的内嵌标定](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/sim2real.yaml)使用 `omo.calibration.v1`。关节角和角速度支持弧度或度，力矩单位为 N·m。角度转为弧度后按 `direction × (q − zero_rad)` 校正，速度和力矩只调整符号。IMU 姿态按 wxyz 读取，角速度与加速度先在传感器系扣除零偏，再按安装旋转转入机体系。当前仅支持关节空间的 `identity` 传动。

**输出边界**　上述操作均保持 `output_enabled: false`。配置输出字段后，`--compute` 会生成 `command_preview`。预览按各话题的关节顺序恢复零位、方向和单位，用录制接收时间模拟发送时刻。消息中的 `meas_stamp` 和 `frame_id` 取自原始状态。

#### 按字段定义发送内容

在 `io.joint_command` 或每个 `io.outputs` 条目中填写 `fields`。左边是项目输出，右边是 ROS 消息中的字段路径。每项至少选择一个数值字段，可另加 `name`、`stamp`、`sequence`、`meas_stamp` 和 `frame_id`。例如驱动自行设置增益，只读取关节名和绝对目标角，可这样配置。

```yaml
capabilities:
  sensors: [joint_state, imu]
io:
  outputs:
    arm:
      node: /bench/driver
      topic: /bench/targets
      type: sensor_msgs/msg/JointState
      fields: {stamp: header.stamp, name: name, position: position}
```

保留项目原有的反馈、标定、频率和 QoS 设置。`io.outputs` 默认按项目顺序发送全部关节，也可用 `joints` 选择并排序，或用 `joint` 向单关节话题发送标量。若要跟随最近一次整包反馈的关节顺序，将 `arm` 的内容直接放在 `io.joint_command` 下并删除 `io.outputs`。两种写法都可省略 `name`，此时须与驱动约定好顺序。

| 数值字段 | 控制器提供的值 | 默认单位 | 可选单位 |
| --- | --- | --- | --- |
| `position` | 目标角 `q_des` | `rad` | `deg` |
| `velocity` | 目标角速度 `dq_des` | `rad/s` | `deg/s` |
| `effort` | 直接力矩 `tau` 或前馈 `tau_ff`，规则见下文 | `Nm` | — |
| `kp` | 刚度 `kp` | `Nm/rad` | `Nm/deg` |
| `kd` | 阻尼 `kd` | `Nm/(rad/s)` | `Nm/(deg/s)` |

**单位**　各输出可省略整个 `units`，默认使用表中 SI 单位。若填写，须且只须列出该项的所有数值字段。例如 `fields: {name: id, position: q, velocity: dq}` 对应 `units: {position: deg, velocity: deg/s}`。

**力矩来源**　OMO 根据所有输出的数值字段确定所需的控制器目标。

- 整份配置只选择 `effort` 时，控制器须提供 `Effort.tau`，`effort_mode` 对它无效。
- 只要选择了其他数值字段，控制器就须提供 `PositionPd`。此时即使 `effort` 独占一个话题，它也取前馈 `tau_ff`。各输出可在 `fields` 同级单独设置 `effort_mode: feedforward`（默认）或 `effort_mode: zero`（固定发 0）。当前 BotLab 的 `PolicyController(target=...)` 将 `tau_ff` 设为 0。原生仿真仍在每个物理子步计算 PD 加前馈并限矩。

**跨话题拆分**　同一关节的不同字段可以分别发送。下例两条话题都覆盖全部关节，目标和增益使用相同的项目顺序。每个关节的同一数值字段只能指定一次。

```yaml
io:
  outputs:
    targets:
      node: /bench/driver
      topic: /bench/targets
      type: example_msgs/msg/Targets
      fields: {position: q, velocity: dq}
    gains:
      node: /bench/driver
      topic: /bench/gains
      type: example_msgs/msg/Gains
      fields: {kp: stiffness, kd: damping}
```

**增益和标定**　发送 `kp` 的关节须在 `limits.gains.kp` 下填写范围，`kd` 同理。都不发送时可省略 `limits.gains`。正弦标定要求每个关节都映射 `position`，并使用预设或 `behaviors.hold` 的增益估算力矩。[停止阻尼](#板端控制权交接)要求每个关节的五个数值字段齐全。

**接入和迁移**　ROS 消息类型决定实际结构，OMO 只赋值给映射的字段，其他字段仍可能以默认值发出。请核对驱动如何使用这些默认值、增益和力矩，确认其接收绝对目标，避免相对增量在周期重发时累加。旧项目须删除 `capabilities.command_modes`，否则清单校验会报告未知字段。检查各输出的 `fields` 和 `units`。直接力矩控制器只映射 `effort` 这一项数值字段。旧的 `pd_error` 值不受支持。

### 2.3 转速与力矩限制

在 `*.preset.yaml` 中按模型原生关节顺序填写 `jointNames`，保留已有的 `policyJointOrder`、`motorJointOrder`、增益、默认角及静态力矩上限。按名称填写 `jointPositionLimits` 和 `torqueSpeed`。以下为两关节预设片段，角度单位为 rad，力矩为 N·m，转速为 rad/s。

```yaml
jointNames: [joint0, joint1]
policyJointOrder: [0, 1]
motorJointOrder: [0, 1]
jointPositionLimits:
  joint0: [-2.0, 2.0]
  joint1: [-2.0, 2.0]
torqueSpeed:
  joint0: {max_effort: 3.0, rated_speed: 2.0, no_load_speed: 5.0}
  joint1: {max_effort: 4.0, rated_speed: 2.0, no_load_speed: 6.0}
```

曲线须覆盖全部受控关节，满足 `0 < rated_speed < no_load_speed`。驱动方向的力矩从额定转速开始线性下降，到空载转速为零。制动方向仍可使用峰值力矩。例如 `joint0` 以 +4 rad/s 运动时，允许区间为 [−3, +1] N·m。反方向以相同速率运动时为 [−1, +3] N·m。

**绑定预设的控制流程**　以 Q1 Boxing 的位置目标为例，仿真和实测回放共用以下控制图。

1. 每次复位后，控制器用首帧关节角作为过渡起点。仿真取模型初态，设备侧取标定后的实测角。示例中的 `transition_s: 0.4` 在 50 Hz 下对应 20 个策略帧。时长由项目指定，过渡只在控制器中执行一次。
2. 每个策略帧，Q1 控制器用当前关节角、角速度和增益，把转速与力矩曲线（T-N 曲线）给出的允许力矩区间换算为目标角区间，限制过渡后的目标。其他项目如需这一步，须在自己的控制图中实现。
3. 设备侧沿用指令帧中的 `q_des`。发送器即使收到更新的速度采样，重发时也保留原帧的 PD 目标、前馈和到期时间。直接力矩指令则按最新转速和预设曲线限矩。

**执行端限矩**　OMO 通过 `botlab-python` 的物理子步限幅钩子（`set_substep_limiter`）挂载[限矩实现](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/sim/limits.py)和[仿真适配器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/sim/mujoco_adapter.py)，在每次 `mj_step` 前根据当前关节速度和[同一条曲线](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/torque_speed.py)计算力矩范围，并保留模型与 PD 静态约束。`botlab-python` 自身的命令行运行不自动施加转速限矩曲线。配置曲线要求直接力矩驱动。网页 HIL 的物理子步由浏览器处理。即使策略帧的目标角一致，仍需单独核实硬件执行端在两个策略帧之间如何限制实际力矩。

**PD 目标角范围**　OMO 仿真与绑定预设的实测回放共用这一开关。预设的 `limitPdTargetToJointRange` 默认为 `true`，要求目标角落在模型关节范围内。允许参考角超出机械行程时，可设为 `false`。项目也可在 `config/runtime.yaml` 顶层覆盖预设值。

在 OMO 仿真、回放和真机策略运行中，OMO 默认在生成指令帧时逐关节裁剪本地控制图的 `q_des`。裁剪范围是当前生效的模型与设备位置范围的交集。例如下限为 `-0.97` 时，`float32` 舍入产生的 `-0.9700000286102295` 和策略给出的 `-1.2` 都会变为 `-0.97`。其他关节、控制图原始输出和实测角保持不变。仅发生裁剪时策略继续运行。若交集为空、目标为 `NaN` 或无穷大，或其他字段校验失败，OMO 仍会拒绝该帧。真机裁剪次数见[板端时序日志](real-ros-port.md)。

```yaml
limit_pd_target_to_joint_range: false
```

设为 `false` 时，模型关节范围和从预设继承的位置范围不再限制 PD 参考角。MuJoCo 的机械限位、力矩上限和转速限矩继续生效。设备清单中显式填写的 `limits.position` 始终有效，有预设范围时只能保持或收紧。真机关节标定允许零点尚未对齐，无论该开关如何设置，标定过程只使用显式填写的角度范围。外部指令不经过本地策略裁剪。设备侧仍对收到的超限目标[拒绝整帧](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/proposals.py)。自行裁剪目标的控制图也需读取这一开关，Q1 Boxing 已按该规则处理。

**重力偏差检查**　[OMO 的 `CompiledProject`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/botlab_project.py) 从 `config/runtime.yaml` 读取可选的 [`gravity_guard`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/gravity_guard.py)，在仿真与实测回放中按策略帧比较重力投影和参考方向。`reference` 是相对工程根目录的 CSV 路径，表头为 `frame_id,gx,gy,gz`，从第 0 帧连续编号，末尾保持最后一行。夹角连续 `count_threshold` 个策略帧超过 `threshold_deg` 时锁定故障。重发不推进参考帧。独立运行的 BotLab 网页和其他驱动不会自动执行该检查。

**未绑定预设的独立清单**　旧工程仍可显式配置 [`conditioning`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/conditioning.py)。其中 `torque_speed` 对直接力矩限幅，对 PD 目标按反馈反解允许范围，只有 `feedforward` 将前馈计入反解。`position_policy` 默认为 `reject`，选用 `clamp` 时将目标限制在设备位置和动态力矩允许范围的交集，交集为空则拒绝。已有按默认角淡入的控制器可通过 `transition` 指定 `from: measured`、`duration_s` 和逐关节的 `nominal_positions`，将过渡起点换为实测角。原有 `conditioning.gravity_guard` 仍仅用于设备侧。

**迁移旧项目**　仿真已停止从 `config/sim2real.yaml` 读取 `simulation` 和 `conditioning.torque_speed`。原先依赖它们的项目需要同步更新以下配置。

1. 把 `simulation.limit_pd_target_to_joint_range` 迁到预设的 `limitPdTargetToJointRange` 或运行参数的顶层 `limit_pd_target_to_joint_range`。将原来的关节曲线映射移到预设的 `torqueSpeed`，保留每条曲线的字段名和数值。
2. 控制器改为读取运行参数和预设，移除对真机清单的 `read_config` 调用。若要共享起始过渡、策略帧限矩和重力偏差检查，在控制图中实现过渡和目标角限制，把 `transition_s` 和 `gravity_guard` 放在 `config/runtime.yaml` 顶层。
3. 绑定 `robot.preset` 时按 [2.1 节](#21-机型配置清单)删除重复字段及整个 `conditioning` 和 `simulation` 段。保留设备接口、标定、状态校验、控制权、独立保护和停机配置。继续使用独立清单时，避免在控制图和设备侧重复执行同一过渡或检查。

### 2.4 本地策略与发送接口

[DevicePolicy](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/policy.py) 在接管前加载可信项目。[Supervisor](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/supervisor.py) 管理会话、输出权限和停止结果。下表中 `T = 1 / io.rates.control_hz`，单位为秒。

| 调用方式 | 计算调度和时限 |
| --- | --- |
| 直接调用 `DevicePolicy(project, live=False)` | 调用方负责授权、检查与接管，进入 `armed` 后绑定策略。每步要求所需输入的时间戳都推进。提前调用返回 `None`，错过整周期返回停止帧。发送截止按请求时刻加 `min(ttl_s, 2T)` 计算，还受原始观测时效限制 |
| BotLab 真机策略 | [PolicyLink](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/worker.py) 每次只发出一个在途请求，迟到时跳过错过的时刻，可复用仍有效的配对观测。计算完成时才开始首发计时，原观测不续期。目标换帧时限从首次确认发布算起 |

[Sender](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/sender.py) 的目标发送频率由 `io.rates.command_hz` 指定。启用 ROS 1 或 ROS 2 的[原生扩展](install-release.md#执行内核)时，网页关节标定和真机策略使用共用的 [C++ 周期发送器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/stream.py)。需要按新测量重算限矩时，标定逐次提交新目标，禁用原样重发。需要逐次重算限矩的异步策略仍由 Python 调度。若填写 `limits.slew`，须给每个关节正数上限。原样重发不重置变化率的计时起点。ROS 1 在后台核对注册信息，查询耗时不受 `protection.sender_watchdog.health_s` 限制，详见[真机输出的时钟与超时](real-ros-port.md#真机输出的时钟与超时)。

## 3. 统一状态与指令

[控制契约](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/contract.py)定义适配信息、状态、指令和回执。采用 ROS 1 或 ROS 2 的 HIL 和真机通过 [`RosEndpoints`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/endpoints.py) 创建订阅和发布者。真机按项目 `io` 映射设备接口，网页 HIL 使用内置的[七个仿真话题](hil.md#统一状态与指令)。同步步进、重置和[远端回执](hil.md#远端回执与会话)见 [HIL](hil.md)。

真机记录回放通过[测量校验](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/measurements.py)核对校准后的关节与 IMU，支持角速度、重力投影和 IMU 向量。仅用于展示的缺失观测（例如仿真基座高度）会连同相关指标一起移除，缺少控制器需要的观测仍会阻止计算。当前不支持需要接触历史快照、相机或高度扫描的控制图。

**关节后端要求**　双方按规范关节名、单位和正方向解释输入输出。每个执行器更新周期只执行一次相应的 PD 计算。实际执行 PD 的一层落实总力矩限制。必需反馈缺失时拒绝正常输出，禁止用零值或仿真真值补齐。

## 4. 运行、时序与保护

### 4.1 生命周期

[设备管理服务](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/manage.py)用 `project_id` 和 `build_id` 标识本次运行。选择部署版本不会启动控制。启动时服务校验清单和对象，在独立临时目录展开可信项目，退出后清理。运行记录保存项目、构建、内容摘要、运行环境和启停结果。默认启动 HIL。网页真机请求还要绑定当前采集会话、目标设备和本次动作确认。

[控制宿主](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/host.py)与[离线回放](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/replay.py)共用[项目运行时](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/botlab_project.py)。[单步控制器](https://github.com/OpenLegged/botlab-python/blob/main/src/botlab/_control.py)读取同一拍的观测、参数和命令。运行结束后可在记录中核对仿真停止回执和启停步骤的执行结果。命令执行成功、进程退出或连接断开都不能证明真机已停。

### 4.2 时钟与调度

[宿主时序统计](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/timings.py)使用本机单调时钟，报告步间隔、计算和等待回执的分布。仿真按模拟时间推进，连接超时另计。真机用板端单调时钟调度，测量按接收时间或配置的 ROS 时间戳检查。不同设备的时钟未经同步时不能直接相减。详见[网页计时](hil.md)与[板端逐帧耗时](real-ros-port.md#板端逐帧耗时)。

### 4.3 真机输出保护

- [真机策略运行](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/live.py)将策略计算与设备发送分到不同进程，标定由发送进程本地生成正弦目标。反馈只取自设备，网页仿真数据不进入真机控制。
- 正常输出按目标、代次、会话、序号、模式、授权关节、数值、限位与有效期检查。真机策略可单独关闭观测年龄上限或旧目标换帧时限，仍须满足首发时限和关节反馈健康要求。详见[超时选项](real-ros-port.md#真机输出的时钟与超时)。
- 设备健康与人工接管反馈可选，声明后必须有效。未声明底层看门狗表示其能力未知。发送进程或板卡失效时，OMO 无法保证停机。
