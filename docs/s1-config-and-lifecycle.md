# OMO 配置与运行契约

运行场景和组件职责见 [OMO 目标架构](omo-architecture.md)，交付范围与验收安排见 [OMO 实施计划](omo-implementation-plan.md)。本文用「当前实现」标明源码已有的能力和限制，用「目标要求」说明接入方与运行时需要遵守的约定。

## 1. 配置归属

项目管理机型配置，OMO 提供通用真机后端。每次运行只绑定一个设备后端。以 Q1 工程为例，仿真读取运行参数和机器人预设。真机适配和实测回放还会读取设备清单。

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
| [`config/runtime.yaml`](../examples/arm/config/runtime.yaml) | 项目名、策略频率、物理频率及可选的过渡时长、重力偏差检查和 PD 目标角范围开关 | 项目控制器、OMO 仿真与实测回放 |
| [`*.preset.yaml`](../examples/arm/arm.preset.yaml) | 原生关节名称、策略与电机顺序、默认姿态、动作缩放、增益、位置范围和转速限矩曲线 | 控制器和绑定预设的真机适配 |
| 项目中的 `config/sim2real.yaml` | 原厂接口、关节与传动映射、能力、硬件限位、控制权、保护与自检。其 `calibration` 段记录单机身份、标定版本、关节方向与零位、IMU 安装旋转与零偏 | 真机、录制回放以及 HIL 的控制权交接 |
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

在 `controller.py` 中通过 `read_config("config/runtime.yaml")` 读取运行参数，将 `name`、`control_hz`、`physics_hz` 传给 `project()`，通过 `Robot(..., preset="q1.preset.yaml")` 加载预设。纯网页仿真不读取真机清单。HIL 的管理服务只读取清单的 `ownership`。BotLab 工程树中的「已接入」表示文件被项目代码引用，无法据此判断真机连接或授权状态。

PC 上的 OMO 和板卡 HIL 使用同一通用仿真节点。节点从项目和网页获取观测需求、模型维度、时钟与初始状态，只有 BotLab 网页推进物理仿真。通用仿真节点无需机型清单、原厂消息包或实机校准，也不得创建原厂指令发布者。

**目标要求**　真机模式在机载板卡上完成采样、控制、输出与保护。运行时按实际设备 ID 核对项目内的标定。真机反馈只取自设备传感器或已声明的状态估计器。网页负责部署和调试，断线不能触发后端切换。

**当前实现**　[控制宿主](../src/omo/host.py)与[离线回放](../src/omo/replay.py)共用[项目运行时](../src/omo/botlab_project.py)。[单步控制器](../src/botlab/_control.py)读取同一拍的观测、参数与命令。网页 HIL 支持控制图、自定义 `Controller.step`、动作回调和运行时重置。离线关节后端另行核对静态输出、传感器和设备能力。

`omo serve` 在 PC 上使用本地总线，`omo ros serve` 使用 ROS 2。两者共用[网页仿真端点](../src/omo/web_sim.py)，由网页推进物理仿真。`omo sim`、`omo wire sim`、`omo ros sim` 使用原生 MuJoCo，供离线数值对照与通信测试。

## 2. 真机适配

### 2.1 机型配置清单

**当前实现**　将[空白模板](config/sim2real.yaml)复制到项目的 `config/sim2real.yaml`，在 `robot.model` 中填写型号。传入项目目录时，OMO 在这个固定路径查找真机清单。也可以直接指定该文件。项目根目录的真机清单和旧的按型号命名的文件均不再接受。

**复用项目参数**　在 `robot` 下添加 `preset: q1.preset.yaml`，使用与 `Robot(..., preset=...)` 一致的项目相对路径。加载时，OMO 从指定的预设和 `config/runtime.yaml` 补齐以下字段。未绑定预设的旧清单可保留独立配置，继续用于实测回放。

| 真机清单中可由项目提供的字段 | 来源 |
| --- | --- |
| `joints.canonical_order` | 预设中的 `jointNames`，按模型原生顺序排列，名称唯一，数量与 `actionDimension` 相同 |
| `io.rates.control_hz` | 运行参数中的 `control_hz`。设备发送频率 `io.rates.command_hz` 仍由真机清单声明 |
| `limits.position` | 预设中的 `jointPositionLimits`。设备侧可单独声明更窄的角度范围 |

绑定预设时，必须从清单中删除 `joints.canonical_order`、`io.rates.control_hz` 以及整个 `conditioning` 和 `simulation` 段，即使值为空也会被拒绝。省略 `limits.position` 时才会继承预设范围，显式写 `null` 表示仍待核实。[实测计算](../src/omo/replay.py)要求项目只含一台机器人，并核对控制器实际使用的预设、模型原生关节顺序、转速限矩曲线和 PD 目标角范围开关。

字段和类型以[清单校验器](../src/omo/adapter/manifest.py)为准。除可从项目补齐的字段外，保留所有必填字段，未核实的值填 `null`。已定义结构中的未知字段、缺失字段和重复键会被拒绝。

| 字段 | 子项与含义 |
| --- | --- |
| `adapter` | `id` 为项目内的真机配置标识，`version` 为配置版本，`interface_version` 当前为整数 `1` |
| `robot` | `model`、`hardware_revision` 标识型号和硬件修订。可选 `preset` 绑定项目预设。填写 `model_asset` 时，实测计算会核对 `path` 与工程机器人资源的相对路径，并校验该文件的 `sha256` |
| `conditioning`（仅未绑定预设的独立清单可选） | 逐关节转速与力矩曲线、目标角处理、实测初态过渡与重力偏差检查，详见 2.3 |
| `capabilities` | `command_modes` 取 `effort`、`position_pd` 的非空子集，`sensors` 列出可提供的传感器 |
| `joints` | `canonical_order` 定义规范顺序，`vendor_map` 从规范名映射到原厂名，`groups` 按规范名分组 |
| `joints` 的传动项 | `state_space`、`command_space` 说明反馈与指令所在空间，`transmission_plugin` 标识转换实现 |
| `limits` | `position`、`velocity`、`effort`、`gains`、`slew` 分别限制位置、速度、力矩、增益和指令变化率 |
| `behaviors` | `standby`、`stop`、`hold`、`stand` 分别描述待机、停止、保持和站立行为 |
| `io` | `joint_state`、`imu`、`joint_command` 描述输入输出，可选 `services` 列出服务，`rates`、`qos`、`clocks`、`freshness` 描述频率、服务质量、时钟和时效 |
| `ownership` | `command_timeout_s`、`poll_interval_s` 为命令超时与轮询间隔，`resources` 列出设备资源 |
| `ownership.acquire`、`ownership.release` | 获取时由 `probe` 返回其他写入者数量，`settle_timeout_s` 限制等待时间。释放时按 `timeout_s` 等待每个恢复的写入者 |
| `ownership.vendor_writers` | 列出会向同一指令入口写入的其他程序。每项含唯一 `id` 和 `active_if`、`stop`、`start` 三组命令参数。命令和探针均为非空字符串列表 |
| `protection` | `sender_watchdog`、`hal_or_hardware_watchdog`、`stop_receipt` 描述发送端超时处理、底层独立保护和停止确认 |
| `selfcheck` | 只读自检列表 |
| `calibration` | `schema` 为 `omo.calibration.v1`，`device_id` 标识实测设备，`version` 为标定版本字符串。型号和配置版本沿用同一文件的 `robot`、`adapter` |
| `calibration.joints` | 按规范关节名逐一列出 `direction`（+1 或 −1）和 `zero_rad`（弧度），关节集合须与 `joints.canonical_order` 完全一致 |
| `calibration.imu` | 传感器到机体系的单位四元数 `sensor_to_body_wxyz`，以及传感器系三轴零偏 `gyro_bias_rad_s`、`accel_bias_m_s2` |

#### 板端控制权交接

**启停原厂控制器可能改变机器人支撑或使能状态。** 运行 HIL 时，OMO 只把策略输出发给网页。板端启停原厂程序与真机共用同一套命令，请先确认允许交接和自动恢复。纯网页仿真、`omo sim`、部署和版本选择不触发交接。

- **暂停和重置**均保留本次控制权。板端 `omo serve` 在原进程中重置当前版本的策略和网页仿真，保持原来的播放或暂停状态。重置不会部署编辑内容。服务不支持原地重置时，网页会报告错误。
- **停止、策略完成和主动断开设备**都会结束本次运行。原厂控制器恢复期间，BotLab 禁用运行和重置。板端完成恢复尝试和状态复核后报告结果，主动断开会等成功确认后再关闭连接。失败时网页提示错误，主动断开会保留连接供检查。
- **控制进程异常退出**也会触发管理服务的恢复流程。连接意外中断时，网页可能收不到结果，重新连接后应查看板端的运行记录。

HIL 项目没有清单、没有 `ownership` 或 `vendor_writers` 为 `null` 或 `[]` 时，按普通仿真流程运行。有控制器条目时，必须完整填写 `ownership`，即使其他实机字段仍待标定。

首次使用或交接配置变更后，在 BotLab 点「运行」会弹出「核对控制器交接命令」。核对当前设备、项目、版本以及每条命令和参数，包括状态检查、启停、ROS 环境脚本和探针。只对可信项目勾选同意并点「保存授权」。取消会保持项目未启动。保存只记录授权，确认现场安全后再点一次「运行」才会交接。

OMO 从已验证的部署包读取实际命令。只有当前 SSH 配对的网页连接可以提交这次审核的确认。板卡核对一次性请求、当前项目版本及交接配置摘要后才保存。仅变更策略或模型时，同一项目 ID 和交接配置可沿用板端授权。授权不随项目导出，关闭 SSH 不会清除已保存的项目授权。

只在可信电脑、板卡和网页来源上使用。获得配对权限的同源脚本可以提交确认，本机进程也可伪造来源。一次性请求防止旧确认被重复使用，无法证明操作者亲自点击。同一账户运行的项目 Python 代码也必须可信。管理员可用 `omo adapter ownership PROJECT_ID --revoke` 撤销后续启动的授权，自定义项目目录需指定同一 `--root`。

[控制权模块](../src/omo/authority.py)用 `active_if` 判断写入者是否运行。退出码 0 表示运行，3 表示未运行，其他值表示状态未知，无法接管。接管时仅对正在运行的写入者执行 `stop`。释放控制权或接管失败时，仅对本次成功停止的写入者执行 `start`，并核对恢复结果。控制器按清单顺序停止，按相反顺序恢复。只读检查和回放均不执行这些命令。

`omo-probe` 是内置只读探针。所有命令都以参数数组声明，返回状态未知时不得按未运行处理。

| 参数顺序 | 检查内容 |
| --- | --- |
| `omo-probe systemd UNIT` | 核对已加载的服务、活动状态和主进程 ID |
| `omo-probe process STATE_FILE EXECUTABLE MANAGER_UNIT` | 核对管理服务、状态文件第 4 行的启动进程 ID 与实际程序的进程树 |
| `omo-probe ros-writers SETUP_BASH TOPIC SUBSCRIBER MESSAGE_TYPE WAIT_S` | 在指定 ROS 环境完整等待发现窗口，核对订阅节点、消息类型和最后一秒的稳定性，输出发布者数量 |

HIL 由服务在控制宿主退出后恢复，包括异常退出和强制停止。运行记录的 `ownership.stopped`、`restored` 和 `failed` 分别记录停掉、恢复和恢复失败的程序。若服务被强杀或断电，重启时不重放旧指令，请在板端核实实际状态。真机通过本地 `Supervisor.acquire_and_arm` 在授权和保护核验后接管，再读取现场状态。必须先有匹配的停止回执并确认设备已停，才调用恢复命令。

旧项目迁移时，保留根目录的预设文件，将原真机清单移到 `config/sim2real.yaml`。核对原独立标定中的型号、配置标识和版本与清单一致后，将格式标识移到 `calibration.schema`，把设备 ID、标定版本、关节与 IMU 数据放进同一个 `calibration` 对象，去掉旧的顶层格式字段和重复身份字段。没有实测结果时可写 `calibration: null`，也可逐项保留未知值。不要用默认姿态或策略偏移推算单机标定。

运行参数、预设和真机清单都随项目打包。更改标定会改变项目内容摘要。共享项目时请检查其中的设备标识与标定数据，换机运行时要核对目标设备并更新对应标定。

在仓库根目录使用装有 PyYAML 的项目 Python 环境执行只读检查。路径可指向项目根目录或其中的 `config/sim2real.yaml`。

```sh
PYTHONPATH=src python -m omo adapter check examples/arm --json
```

退出码 `0` 表示没有待核实项，`2` 表示仍有 `pending` 字段，`1` 表示清单读取或校验失败。[机械臂示例](../examples/arm/config/sim2real.yaml)包含虚构的标定数据，控制权和保护项尚未填写，预期返回 `2`。

**校验边界**　`ready: true` 仅表示结构检查通过且没有待核实项。机型配置拒绝用空映射代替未核实的接口、限位或保护条目，也拒绝多个规范关节映射到同一原厂名。检查命令不查询 ROS 图，不执行控制权命令，也不授权输出。

### 2.2 只读发现、采样与回放

**当前实现**　安装 OMO 后，在仓库根目录使用[机械臂项目](../examples/arm)离线验证。前两条命令只读取配置和录制文件。最后一条会执行项目代码，需要运行时依赖，请只对可信项目使用。

```sh
omo adapter list-io examples/arm
omo adapter replay examples/arm examples/arm/recording.json --device-id demo --json
omo adapter replay examples/arm examples/arm/recording.json --device-id demo --compute --json
```

在已经加载 ROS 2 环境及原厂消息包的设备上，`PROJECT` 指向设备上的 BotLab 工程目录，`DEVICE_ID` 为实际设备标识。下面的命令查询现场图并将十对原始样本保存到本地。

```sh
omo adapter inspect "$PROJECT" --timeout 6 --json
omo adapter inspect "$PROJECT" --samples 10 --device-id "$DEVICE_ID" --raw --json > capture.json
```

| 操作 | 核验范围 |
| --- | --- |
| `omo adapter list-io PATH` | 离线列出节点、话题、服务、类型、方向与 QoS。输入端点方向为 `read`，指令端点为 `write`，服务为 `call`，均从 OMO 一侧描述 |
| `omo adapter inspect PATH` | 查询 ROS 图，比对节点全名、消息类型、可靠性与持久性，报告缺失端点、多个输入发布者和现有指令写入者。服务仅核对名称、类型与提供方 |
| `inspect --samples N --device-id ID` | 只订阅两路输入，按最新关节状态和 IMU 配对，记录原始数据及接收时间。项目内的标定完整时自动映射为状态。使用 `--raw` 或标定尚未完成时仅保留原始样本。发现和采样分别使用 `--timeout` 指定的秒数 |
| `omo adapter replay PATH RECORDING` | 按 `--device-id`、内嵌标定和录制信息核对设备、机型及版本。标定不完整或身份不符时拒绝映射。可用 `--compute` 执行当前可信项目，或用 `--project` 显式指定同一项目，按控制频率计算拟输出，核验观测、关节、控制模式与静态限位 |

使用 `--reference baseline.json --atol 0.000001` 可逐项比较回放报告中的状态和拟输出，默认绝对容差为零。退出码 `0` 表示本次只读操作没有发现差异，`2` 表示存在差异，`1` 表示操作失败。报告中的 `pending` 独立列出完整配置的待核实项。

话题端点使用 `node`、`topic` 和 `type`，服务使用 `node`、`service` 和 `type`。名称均为绝对路径，类型格式为 `pkg/msg/Type` 或 `pkg/srv/Type`。`io.qos` 按话题角色声明 `reliability`、`durability` 和本地队列深度 `depth`。现场发现的深度可能未知，报告仅展示该值。ROS 图是发现时的快照，不能证明独占控制权。

采样摘要 `quality` 按每路回调统计接收频率，按配对样本检查关节数、IMU 完整性与时间戳。未配置 `fields.stamp` 时，摘要优先读取存在的 `header.meas_stamp`，该字段不存在时才读取 `header.stamp`。摘要列出 `stamp_field` 和 `invalid_stamps`，零值不会被发布时间填补。摘要不使用校准数据，无法验证时钟同步、设备身份或控制能力。

输入的 `fields` 使用点分路径。`joint_state` 支持并列数组，或由 `items` 指定关节列表，再按每项相对路径取值。`stamp` 在消息根部解析，支持秒数或 ROS 的 `sec`、`nanosec`。两路时间均须采用已核实的 ROS 时钟。重复、逆序、过期、未来或跨传感器偏差超过 `max_skew_s` 的样本会被拒绝。

[示例中的内嵌标定](../examples/arm/config/sim2real.yaml)使用 `omo.calibration.v1`。关节角和角速度支持弧度或度，力矩单位为 N·m。角度转为弧度后按 `direction × (q − zero_rad)` 校正，速度和力矩只调整符号。IMU 姿态按 wxyz 读取，角速度与加速度先在传感器系扣除零偏，再按安装旋转转入机体系。当前仅支持关节空间的 `identity` 传动。

**输出边界**　上述操作均保持 `output_enabled: false`。声明了 `io.joint_command.fields` 和 `units` 时，`--compute` 还会生成 `command_preview`。它按采样时的原厂关节名顺序恢复零位、方向和单位，用录制接收时间模拟发送时刻。消息中的 `meas_stamp` 和 `frame_id` 取自原始状态。

**位置 PD 的力矩字段**　在项目的 `config/sim2real.yaml` 中，`io.joint_command.effort_mode` 与 `fields`、`units` 同级。`omo adapter list-io` 显示生效值。两种模式均发送目标位置、目标速度和增益。

| `effort_mode` | `position_pd` 消息中的 `effort`（按关节方向换算前） |
| --- | --- |
| `zero` | 固定为 0 |
| `feedforward`（省略时默认） | 控制器给出的前馈力矩 `tau_ff` |

控制器负责生成 `PositionPd.tau_ff`。当前 BotLab 的 `PolicyController(target=...)` 将它设为 0，因此两种模式的力矩字段相同。`effort_mode` 不影响直接力矩模式 `effort`，也不参与仿真。原生仿真每个物理子步计算一次 PD 加前馈并限矩。

旧项目若配置了 `pd_error`，校验会报错。无需额外力矩时改用 `zero`。需要前馈时改用 `feedforward`，由控制器按所需频率更新前馈值。接入前须核实驱动器如何组合增益和力矩字段，避免重复施加 PD。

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

**绑定预设的控制流程**　以 Q1 Boxing 的 `position_pd` 为例，仿真和实测回放共用以下控制图。

1. 每次复位后，控制器用首帧关节角作为过渡起点。仿真取模型初态，设备侧取标定后的实测角。示例中的 `transition_s: 0.4` 在 50 Hz 下对应 20 个策略帧。时长由项目指定，过渡只在控制器中执行一次。
2. 每个策略帧，Q1 控制器用当前关节角、角速度和增益，把转速与力矩曲线（T-N 曲线）给出的允许力矩区间换算为目标角区间，限制过渡后的目标。其他项目如需这一步，须在自己的控制图中实现。
3. 设备侧沿用控制图输出的 `q_des`。发送器即使收到更新的速度采样，重发时也保留原帧的 PD 目标、前馈和到期时间。直接力矩模式 `effort` 则按最新转速和预设曲线限矩。

**执行端限矩**　原生 [BotLab](../src/botlab/_runtime/_physics.py) 和 [OMO](../src/omo/sim/mujoco_adapter.py) 在每次 `mj_step` 前根据当前关节速度和[同一条曲线](../src/omo/torque_speed.py)计算力矩范围，并保留模型与 PD 静态约束。配置曲线要求直接力矩驱动。网页 HIL 的物理子步由浏览器处理。即使策略帧的目标角一致，仍需单独核实硬件执行端在两个策略帧之间如何限制实际力矩。

**PD 目标角范围**　OMO 仿真与绑定预设的实测回放共用这一开关。预设的 `limitPdTargetToJointRange` 默认为 `true`，要求目标角落在模型关节范围内。允许参考角超出机械行程时，可设为 `false`。项目也可在 `config/runtime.yaml` 顶层覆盖预设值。

```yaml
limit_pd_target_to_joint_range: false
```

设为 `false` 时，模型关节范围和从预设继承的位置范围不再限制 PD 参考角。MuJoCo 的机械限位、力矩上限和转速限矩继续生效。设备清单中显式填写的 `limits.position` 始终有效，有预设范围时只能保持或收紧。设备侧对超限目标[拒绝整帧](../src/omo/real/proposals.py)，不会改写目标角。自行裁剪目标的控制图也需读取这一开关，Q1 Boxing 已按该规则处理。

**重力偏差检查**　[OMO 的 `CompiledProject`](../src/omo/botlab_project.py) 从 `config/runtime.yaml` 读取可选的 [`gravity_guard`](../src/omo/gravity_guard.py)，在仿真与实测回放中按策略帧比较重力投影和参考方向。`reference` 是相对工程根目录的 CSV 路径，表头为 `frame_id,gx,gy,gz`，从第 0 帧连续编号，末尾保持最后一行。夹角连续 `count_threshold` 个策略帧超过 `threshold_deg` 时锁定故障。重发不推进参考帧。独立运行的 BotLab 网页和其他驱动不会自动执行该检查。

**未绑定预设的独立清单**　旧工程仍可显式配置 [`conditioning`](../src/omo/real/conditioning.py)。其中 `torque_speed` 对直接力矩限幅，对 PD 目标按反馈反解允许范围，只有 `feedforward` 将前馈计入反解。`position_policy` 默认为 `reject`，选用 `clamp` 时将目标限制在设备位置和动态力矩允许范围的交集，交集为空则拒绝。已有按默认角淡入的控制器可通过 `transition` 指定 `from: measured`、`duration_s` 和逐关节的 `nominal_positions`，将过渡起点换为实测角。原有 `conditioning.gravity_guard` 仍仅用于设备侧。

**迁移旧项目**　仿真已停止从 `config/sim2real.yaml` 读取 `simulation` 和 `conditioning.torque_speed`。原先依赖它们的项目需要同步更新以下配置。

1. 把 `simulation.limit_pd_target_to_joint_range` 迁到预设的 `limitPdTargetToJointRange` 或运行参数的顶层 `limit_pd_target_to_joint_range`。将原来的关节曲线映射移到预设的 `torqueSpeed`，保留每条曲线的字段名和数值。
2. 控制器改为读取运行参数和预设，移除对真机清单的 `read_config` 调用。若要共享起始过渡、策略帧限矩和重力偏差检查，在控制图中实现过渡和目标角限制，把 `transition_s` 和 `gravity_guard` 放在 `config/runtime.yaml` 顶层。
3. 绑定 `robot.preset` 时按 [2.1 节](#21-机型配置清单)删除重复字段及整个 `conditioning` 和 `simulation` 段。保留设备接口、标定、状态校验、控制权、独立保护和停机配置。继续使用独立清单时，避免在控制图和设备侧重复执行同一过渡或检查。

### 2.4 本地策略与发送接口

[DevicePolicy](../src/omo/real/policy.py) 在接管前加载可信项目。调用侧须独立核实授权、设备标定、控制权、保护和现场只读检查，并让 [Supervisor](../src/omo/real/supervisor.py) 进入 `armed`。策略绑定同一配置后，按 `io.rates.control_hz` 接受新一对关节与 IMU 采样。推理耗时计入有效期，丢失控制周期或保护触发会返回停止帧。

[Sender](../src/omo/real/sender.py) 由设备侧独立时钟按 `io.rates.command_hz` 调度，即使策略阻塞也应持续执行。每次复核最新采样和控制权，重发保留原到期时间。调用侧提供有超时的发送回调和独立停机回调，分别核对写入、设备已停和控制权恢复。上述 Python 接口仅用内存端口验证。CLI 和网页仍未开放真机关节指令发送。已获板端批准的 HIL 会在启停时执行交接指令。

## 3. 统一状态与指令

**当前实现**　[控制契约](../src/omo/contract.py)定义数据类型。网页 HIL 使用协议 v3，网页与 OMO 需要配套升级。离线关节后端使用协议 v2。[ROS 总线](../src/omo/ros/bus.py)默认在 `/omo` 下用 `std_msgs/String` 承载 [JSON 消息](../src/omo/transport.py)。这些内部话题与原厂话题分开。

| 话题 | 方向 | 内容 |
| --- | --- | --- |
| `info` | 后端 → 宿主 | `AdapterInfo` 给出目标、协议、时钟、模式。网页用 `dimensions` 描述模型维度。只有关节后端提供关节顺序、索引和限位 |
| `state` | 后端 → 宿主 | `RobotState` 包含目标、代次、会话、步号、时间和状态。网页提供 `qpos`、`qvel` 以及按需订阅的 `sim_data`、`sensors`、`controls` 和 `parameters`。关节后端提供采样、输入有效性和可选 IMU |
| `command` | 宿主 → 后端 | `CommandFrame` 绑定目标、代次、会话、控制器、任务、序号和有效期。网页接收项目的 `output` 和 `telemetry`，关节后端接收相应模式的 `targets` |
| `receipt` | 后端 → 宿主 | `Receipt` 回传目标、代次、会话、帧类型和序号，报告是否接受、原因与后端时间 |
| `reset` | 宿主 → 后端 | 请求重置当前仿真代次。网页 HIL 同时传递项目的输入绑定和所需观测字段，宿主等待下一代的空闲初始状态 |

[观测绑定](../src/omo/observations.py)直接读取网页提供的快照。`sim_data` 中的 `ctrl`、`sensordata`、`xquat` 等数组按 MuJoCo 原生顺序展开。项目所需字段缺失、长度不符或含非有限值时，宿主拒绝计算。宿主不调用 `mj_forward` 重建状态。

真机记录回放通过[测量校验](../src/omo/real/measurements.py)核对校准后的关节与 IMU，支持角速度、重力投影和 IMU 向量。仅用于展示的缺失观测（例如仿真基座高度）会连同相关指标一起移除，缺少控制器需要的观测仍会阻止计算。当前不支持需要接触历史快照、相机或高度扫描的控制图。

### 网页 HIL 与离线仿真

**网页 HIL**　[网页仿真端点](../src/omo/web_sim.py)只使用 `botlab` 控制模式。启动时核对 `nq`、`nv`、`nu`、控制周期和物理步长。只要项目能提供所需观测和有效的控制输出，就不要求具名关节、单自由度关节或关节与执行器一一对应。网页沿用普通仿真的物理步进，在完成约定的子步后回传下一帧快照。板卡不另算力矩。

每次启动时，[订阅逻辑](../src/omo/hil_subscription.py)从编译后的观测节点取得名称、类型、配置和输出维度，随重置请求发给网页。网页恢复初始姿态，注册项目的按键绑定，随状态快照回传按键、手柄、触屏输入和声明的参数值。项目切换或动作重置时重新订阅，使用新代次的首帧计算，旧状态与旧指令随即失效。

网页的观测读取器能访问当前合成场景。需要指定物体、传感器或接触信息的观测直接返回节点的输出。网页保留场景物体的自由关节，回传的机器人坐标按项目模型的 `nq`、`nv` 取值。板上按节点和输出槽接收结果，只进行一次缩放或切片。历史、策略推理和控制决策仍由板端执行。独立的场景效果模块在网页上随物理周期运行。

相机、帧龄、扫描和具名观测输出采用小端 float32，按槽做 Base64 编码。网页到通用仿真节点使用有序连接，同一代中未变的槽或参数表可引用上一帧。仿真节点先还原完整样本再发布，各 ROS 订阅方可以独立读取任意一帧。跨代引用、缺项、非有限值和维度不符都会报错。OMO 与网关统一限制每帧最多 48 MiB，含 4 字节长度前缀和 JSON 封装。通过 WireBus 转发的完整样本在还原引用后也须满足这一上限。

网页的 `start` 请求省略 `seconds`。控制器持续运行到用户停止、项目完成、通信超时或故障。命令行可用 `--seconds` 做定长对照。

- 网页重置后发送第 0 帧状态。板端收到第 n 帧状态后计算第 n+1 条指令。网页核对代次、会话、序号和模拟时间上的有效期，接受指令后立即回执。回执仅确认接收。
- 网页用这条指令推进一个控制周期，采集并发出第 n+1 帧状态。板端收到匹配回执和该状态后才能继续，最后一条控制也需完成步进才停止。重复心跳不会推进仿真或触发下一次计算。
- 例如控制 50 Hz、物理 200 Hz 的项目，每条有效控制指令对应四个 5 ms 物理子步。网页对提前完成的周期限速到约 1 倍，闭环慢时不额外等待、不跳步、不沿用上一条指令。通信超时仍由本机单调时钟判定。

控制帧附带的 `telemetry` 提供项目指标、控制输入回读、决策状态及板端耗时。网页按完成的控制周期和物理子步统计实际频率，实时倍率为仿真时间增量除以实际经过时间。主动限速计入实际频率和实时倍率，闭环耗时排除这段等待。初始帧没有上一步完成时刻，回执、闭环和通信估算从下一帧开始提供。网页定期刷新指标，板端不保存逐步耗时历史。

网页仿真与 OMO 共用一套监控变量和指标面板。可用 `project(panels=...)` 指定要显示的通道，也可在「自定义指标」里选择。回执与通信估算只在有远程控制器时提供，面板声明不改变控制图。

| 变量 | 含义 |
| --- | --- |
| `runtime:inferenceCalls` | 本次运行累计成功的模型推理次数 |
| `runtime:inferenceMs` | 最近一次成功的模型推理耗时（毫秒） |
| `runtime:computeMs` | 当前控制器处理观测、运行控制图与组装指令的总耗时，含所有推理（毫秒） |
| `runtime:receiptMs` | 板端从发送上一帧到处理对应回执的耗时（毫秒），首帧无此值 |
| `runtime:targetControlHz` | 项目目标控制频率（Hz） |
| `runtime:controlFrequency` | 最近统计窗口中实际完成的控制周期数除以经过的秒数（Hz） |
| `runtime:physicsFrequency` | 实际完成的物理子步数除以经过的秒数（Hz） |
| `runtime:realtimeFactor` | 仿真时间增量除以实际经过时间 |
| `runtime:loopMs` | 从状态就绪到本步物理和传感器采样完成的耗时，含控制计算和必要的传输，排除主动限速（毫秒） |
| `runtime:overheadMs` | 网页从上一步状态准备发送到接受本条指令的耗时减去本次板端计算耗时，含编解码、传输和调度（毫秒，估算值） |
| `runtime:controlP95` | 最近统计窗口内控制计算耗时的第 95 百分位（毫秒） |
| `runtime:deadlineMiss` | 本次运行中控制计算耗时大于目标周期的测量帧占比（%） |
| `runtime:loopDeadlineMiss` | 本次运行中闭环耗时大于目标周期的有效样本占比（%），排除主动限速等待 |

| 项目输出 | `output` 字段 | 网页如何执行 |
| --- | --- | --- |
| `control=` | `ctrl` | 一次写入执行器的原生控制值，含义由模型定义 |
| `target=` | `substepPd` | 传递位置目标、当拍增益、输出上下限和索引，网页每个物理子步计算一次 PD |
| 混合控制器组 | 两者 | 先应用 `ctrl`，每个物理子步只更新 `substepPd` 对应的执行器 |

**离线仿真**　`omo sim` 的[关节指令映射](../src/omo/output.py)要求每个执行器直接关联一个具名的单自由度关节（`hinge` 或 `slide`），每个受控关节只对应一个执行器。[本机 MuJoCo 适配器](../src/omo/sim/mujoco_adapter.py)保留机型接口验证路径。所有执行器均为单位增益、单位传动比、无偏置和内部动态的直接驱动时，`control=` 使用 `effort`，`target=` 使用 `position_pd`。后者由适配器每个物理子步计算一次，再用 `tau_min` 和 `tau_max` 限制总力矩。

```text
tau = kp × (q_des − q) + kd × (dq_des − dq) + tau_ff
```

离线模型中只要有一个执行器不满足上述条件，例如含位置伺服、速度伺服或非单位传动比，整个模型就只接受 `control=`，通过 `mujoco_ctrl` 交给本机 MuJoCo 处理。这项限制仅适用于离线适配器。真机机型清单仍只接受第 2 节中的模式，当前没有真机输出入口。

### 远端回执与会话

[远端适配器](../src/omo/remote.py)拒绝目标、代次、会话不匹配的状态和逆序帧。重复样本不会刷新有效期。停止帧可复用最后一个控制序号，只有帧类型为 `stop` 且其余标识全部匹配的成功回执才能确认停止。运行结果的 `stop_confirmed` 和 `released` 分别表示仿真停止确认与会话解绑，原厂程序恢复结果单独记录在 `ownership`。远端仿真在收到停止帧后保留会话，重置后才解除绑定。

**关节后端要求**　双方按规范关节名、单位和正方向解释输入输出。每个执行器更新周期只执行一次相应的 PD 计算。实际执行 PD 的一层落实总力矩限制。必需反馈缺失时拒绝正常输出，禁止用零值或仿真真值补齐。

## 4. 运行、时序与保护

### 4.1 生命周期

**目标要求**　加载前检查项目资源、模型输入输出、运行环境和后端能力，记录实际版本与配置。安装、重启和加载均保持无输出。启动时绑定目标、后端实例、代次、会话与授权关节。真机还须确认控制权及唯一写入者。

暂停或重置仿真时，网页和宿主同步步号、代次与控制器历史。切换任务时先检查入口条件，准备历史、参考窗口和上一动作，再在同一控制周期边界切换任务身份与代次。拒绝上一代的迟到状态、指令和计算结果。

停止时分别确认停止执行与控制权释放。确认失败时报告故障，禁止切换目标或自动恢复。网页重连只查询实际状态，不重放运动请求。

**当前实现**　[远端适配器](../src/omo/remote.py)按目标、代次、会话、帧类型和序号核对回执。没有新步号与时间戳的心跳不延长测量有效期。仿真服务收到停止请求后封锁当前代次的后续控制帧，拒绝未确认停止时的宿主重置请求。宿主等待停止确认时保留通信，收到确认后才报告待机。远端仿真用下一次重置释放会话。

[设备管理服务](../src/omo/manage.py)在 OMO 管道上复用 HIL 的 `projects.stage`、`blob.put`、`projects.commit` 和 `projects.cancel`。上传仅补齐缺失的对象。命中已部署版本和完成新上传后都显式调用 `projects.load`，以设备返回的 `current_build_id` 为准。选择不启动。启动请求指定 `project_id` 和 `build_id`。服务验证清单和对象，在本次运行的临时目录中展开可信项目，退出后清理。运行记录含项目 ID、构建 ID 和 `project_digest`，另保存 OMO、SDK、Python、主要计算依赖、命名空间与模型握手信息。使用离线安装器的环境另记程序和依赖包集合摘要。网页重连先查询上次记录。进程异常、强制终止和服务重启时缺失的回执均不能当作停止确认。网页服务只接受仿真启动请求，尚无真机输出入口。

### 4.2 时钟与调度

**目标要求**

| 调度方式 | 时钟和触发 | 需要记录 |
| --- | --- | --- |
| 离线仿真与网页 HIL 同步步进 | 每个步号对应一次计算，仿真器应用命令并完成约定子步后返回下一帧。算法使用模拟时间，连接超时使用本地单调时钟 | 步号、代次、重置与数值一致性 |
| 按周期调度的原生仿真或真机 | 依据本地时钟和约定周期调度，只消费符合时效与传感器对齐要求的状态，按约定丢弃积压样本 | 实际周期、延迟、抖动、丢帧和连续超期次数 |

分别记录策略步长、采样周期、发送周期和底层执行周期。采样年龄、接收后等待时间和跨传感器时间偏差分别检查。跨机时间戳须经验证的时钟映射才能比较。锁步完成步数不能证明实时性能。

**当前实现**　[宿主时序统计](../src/omo/timings.py)使用本机单调时钟，报告步间隔、计算和等待回执的分布。它无法单独测得从传感器采样到设备执行的端到端延迟。

### 4.3 真机输出保护

**目标要求**

- 项目计算与保护、发送路径分进程。保护检查使用未经策略偏置的状态，计算阻塞时仍能执行停止。
- 每个执行器只有一个最终写入口。正常帧和停止帧均校验目标、代次和会话。正常帧还须检查序号、有限有效期、模式、授权关节覆盖、数值、限位和变化率。坏帧整帧拒绝。
- 发送端按自己的时钟判断到期，重复帧不续期。必需状态失效或指令超时后，发送端独立执行机型验证过的停止行为，不等待宿主再发一帧。
- 发送端自身失效时，硬件抽象层或设备须有经过实测的独立保护。保护和停止行为未经验证时，禁止启用真机策略输出。
