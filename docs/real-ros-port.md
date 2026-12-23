# BotLab 真机调试与 ROS 1、ROS 2

BotLab 用一个设备会话串联只读采集和真机输出。板端采集进程按[项目映射](sim2real.md#按项目名称绑定-ros-话题)订阅关节、具名传感器及可用的 IMU，开始标定或运行项目时切换为发送进程。两种输出共用设备读取、控制权交接、限位、编码和停止流程。网页可用固定基座仿真对照已发指令，仿真结果不进入真机控制环。

ROS 1 和 ROS 2 均通过 [`RosEndpoints`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/endpoints.py) 管理订阅、发布和回调。[HIL](hil.md) 通过[仿真话题](hil.md#统一状态与指令)与网页同步步进。真机按 [`sim2real.yaml`](sim2real.md) 直接映射原厂节点、话题和消息类型，按板端时钟运行。切换 ROS 版本不改变控制器接口、采集流程、控制权交接或停止流程。整体分工见 [OMO 架构](architecture.md)。

[新版板卡服务](omo-assistant.md)通过 SSH 隧道或局域网 / USB 直连提供相同的真机功能。两者共用设备锁，切换前须停止任务、核对结果并断开当前连接。新连接需重新采集和确认动作。

## 调试任务生命周期

顶栏从编辑或演示切换至「真机调试」时，网页暂停常规仿真，采用固定基座、保留重力的关节动力学，不自动读写 ROS。连接硬件后，通过工具箱或运行按钮发起任务。

| 入口 | 如何运行 | 项目启停步骤 |
| --- | --- | --- |
| 工具箱 → 数据采集 → 开始采集 | 复用当前项目的编译和部署产物。板端只运行内置的只读采集任务，在监控和指标中显示关节和可用的 IMU 数据 | 不获取控制权，不发布指令，不启停原厂程序 |
| 工具箱 → 关节标定 → 仿真预览 | 本机 MuJoCo 计算正弦目标和反馈，可离线使用 | 无 |
| 工具箱 → 关节标定 → 真机标定 | 开始采集后，选择关节并核对幅值、频率和时长。板端用首帧实测位置作中心，其他关节保持初始目标 | 经授权后按项目的 `lifecycle` 执行 |
| 顶栏 → 真机运行（部分版本显示「运行」） | 使用当前采集版本，或先编译、部署并读取设备状态。现场确认后在板上执行当前项目，网页用已发送的指令独立计算对照结果 | 经授权后按项目的 `lifecycle` 执行 |

**手动开始的采集会保留到动作结束之后。** 关闭数据采集窗口不影响采集。关节标定或真机运行正常结束、板端确认释放控制权后，BotLab 在同一设备和构建上用新采集流恢复只读订阅。切换进程时可能短暂缺帧。下一次动作仍需新反馈和确认。直接点「真机运行」而没有先手动开始采集时，临时采集随本次运行结束。

点「停止采集」结束只读任务。切换项目、退出模式或连接中断会终止该订阅。不能测到的数据留空，仿真不补值。采集期间，原厂控制器可能仍在运动，现场须保持安全距离。

画布根据实测关节角和可用的 IMU 姿态显示机器人。浮动基座保留场景中的水平位置，网页调整显示高度，让机器人外观的最低点贴合最高的水平静态平面。没有这样的平面时以 `z=0` 为地面。此高度只影响画布，实测数据、标定对照仿真和真机指令不变。

板端[管理服务](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/manage.py)收到 `robot.observe` 后校验当前部署版本和文件，启动[只读采集](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/monitor.py)，不运行项目控制器。网页用 `robot.alive` 为当前采集或真机输出续期。板端按单调时钟计算，保活间隔达到 1.5 秒或收到管道关闭信号时，[会话](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/live.py)取消。`robot.close` 关闭匹配的采集流，若已切换为输出则请求结束该次运行。

**开始输出**　`start` 请求须指定 `mode=real`、`confirm_motion: true`，并匹配同一连接、采集流、设备、项目和当前构建。服务要求最近一次合格的采集样本距今不超过 1 秒，按板端采集进程读出样本的时刻计算。这个检查与传感器年龄、网页保活相互独立。

**从采集切换到控制**　服务先检查所选操作的配置、采集样本、标定动作参数及启停授权。预检失败时保留采集。通过后关闭采集进程。发送进程为项目运行准备策略子进程，关节标定则直接生成正弦目标。发送进程准备输入订阅和消息类型，在设备锁内执行 `on_start`，随后检查现场 ROS 图、指令接收方、独占写入权和新反馈。切换后失败不会自动恢复采集。具体顺序和失败处理见[板端控制权交接](sim2real.md#板端控制权交接)。

**显示回传**　控制结果和监控数据分通道传递。发送进程的显示队列最多容纳两帧，满时丢弃新显示帧，停止阶段的状态通知可以挤出一帧。网页图表可能缺帧，板端发送记录见[逐帧耗时](#板端逐帧耗时)。

### 真机运行时用键盘控制 Pi Plus

BotLab 和 OMO 都更新后，在「真机运行」中使用项目已有的 `robot.commands()` 键盘绑定。Pi Plus 五阶段项目用 ↑/↓ 或 W/S 前进、后退，←/→ 或 A/D 左右横移，Q/E 左右转向。只读采集和关节标定不接收按键。

网页复用已配对的 WebSocket，在按键变化时发送 `robot.input`，按住时每 50 ms 刷新一次。每条消息包含当前 `stream`、`run_id`、序号 `seq`、完整按键列表 `pressed`、清零标记 `reset` 和最近一次收到的板端时间 `tick`。它不续期 `robot.alive`。板端用独立管道向策略进程提供最新状态。Pi Plus 的策略仍以 50 Hz 计算，ROS 仍以 200 Hz 发送关节目标。

1. 松键后按项目的 `ramp_rate` 逐步回零。
2. 窗口失焦或页面隐藏时，网页立即清空本地按键，优先发送重置请求。若上一条按键请求还在等待回复，网页会在它收到回复或超时后发送重置。板端收到后在下一次计算时清空按键和速度渐变状态。
3. 按住时，若最近一次有效按键携带的板端时间已过去 250 ms，策略清空按键和渐变状态。网络排队时间计入，网页无需与板端对时。
4. 断线重连、板端拒收按键或发送失败后，网页不再重发旧按键，需松开再按。带有 Ctrl、Alt 或 Command 修饰键的快捷键不会触发遥控。
5. 五阶段项目首次完成 `startup_phase = 5` 的计算后才开放按键。前四阶段按住的键不会自动生效。没有这个阶段指标的项目在首次计算后按项目绑定开放。
6. 对支持遥控的真机策略，独立发送进程等待单次策略响应超过 250 ms 时走原有故障停止流程。低频策略的等待上限取 250 ms 和两个控制周期中的较大值。原有观测与发送时限仍按项目配置执行。

回零指向策略输入零速度，控制器继续运行。停止真机任务仍使用「停止」。板端通过 `sample.telemetry.drive_keys` 和 `drive_tick` 通知网页当前可用键位及板端单调时钟时间。旧版 OMO 不提供这些字段，网页不会发送按键。

### 标定和策略各需要哪些数据

采集开始时，OMO 分别判断关节标定和策略运行是否具备所需配置。修改动作参数可直接重试。更改项目配置后需要重新部署并采集。

只读采集、启停授权审核和关节标定都会校验部署包的 SHA-256 和归档结构，只提取 `config/sim2real.yaml`。若其中指定了 `robot.preset`，还会提取对应的 preset 和 `config/runtime.yaml`。标定使用板端内置的正弦发生器，跳过控制图校验、ONNX 模型和 NPU 缓存扫描。项目部署时的校验和后台预热、HIL 和真机策略启动时的完整检查保持不变。

| 操作 | 必需的测量 | 标定与坐标 |
| --- | --- | --- |
| 关节标定 | 当前设备的关节位置、速度和力矩，无需 IMU | 每个关节按已填写的方向和零位换算。反馈、正弦目标、保持目标和限位使用同一套坐标 |
| 真机策略运行 | 关节及所有已配置的传感器均有效。使用 `io.inputs` 且项目无需 IMU 时可省略 IMU | 设备 ID 必须匹配，所用关节的方向和零位、所需 IMU 的安装方向和零偏须完整 |

只有 `calibration.device_id` 与当前设备匹配时，OMO 才会应用标定。未绑定设备时，只读采集和关节标定使用传感器坐标。若指定了其他设备的 ID，只读采集仍可显示传感器值，关节标定和策略输出都不可用。

只读采集和关节标定时，可在 `calibration.joints` 中省略未标定的关节，也可以只填方向或零位。换算时，省略或填 `null` 的方向按 +1、零位按 0 rad 处理，不写回项目。例如只填 `direction: -1` 时，传感器读数 0.3 rad 对应 −0.3 rad，其他关节的换算不受影响。若要从原始传感器坐标开始标定，可用 `calibration: null`。详见[机型配置清单](sim2real.md#21-机型配置清单)。

每次启动真机输出都要在 BotLab 确认本次动作。项目[启停步骤](sim2real.md#板端控制权交接)另行授权，两个列表均为空时无需启停授权。已批准的有效配置可复用，授权本身不会启动项目。

## 正常结束与故障停机

真机标定和项目运行共用 `lifecycle.on_start` 与 `lifecycle.on_stop`。点击「停止」、标定到时或策略正常完成时，OMO 停止周期发送，按项目声明的顺序执行 `on_stop`。

- **仅有命令或空列表**　OMO 移除指令发布者，再依次执行命令。某条命令超时或退出码非零时，停止执行后续命令。`on_stop: []` 表示不执行额外动作。
- **首项为阻尼**　只允许把 `action: damping` 放在 `on_stop` 第一项，每个关节都须映射 `position`、`velocity`、`effort`、`kp` 和 `kd`。发送器在原厂关节坐标下使用最新实测角度、零刚度、零目标速度、零前馈和配置的正数 `kd`，向全部关节发布阻尼指令。正常完成后移除发布者，再执行后续命令。已进入可输出状态但在首帧发布前正常撤销时，跳过阻尼并记录 `cancelled_before_control: true`。

[阻尼检查](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/damping.py)要求 `duration_s` 至少覆盖两个发送周期且不超过 `command_timeout_s`。各关节的 `kp` 和力矩范围须包含零。若填写 `limits.gains.safe_damping`，阻尼 `kd` 必须等于该值，否则按各关节 `limits.gains.kd` 检查。每次发送还会检查 `|kd × 实测速度|` 是否在正反两个方向允许的力矩范围内。独立阻尼增益不改变策略的增益限制。

**异常中断**　页面断连、超时或策略报错时，发送进程保留故障原因。即使停止步骤成功，本次运行仍按故障记录。

- **仅有命令**　控制权仍有效且指令发布者成功撤销时，按顺序执行 `on_stop`。出现设备故障、人工接管、控制权丢失或撤销发布者失败时，不执行恢复命令。
- **首项为阻尼**　如果本次会话已经发过真机控制指令，板端发送器仍正常、关节状态新鲜且仍有独占写入权，OMO 可尝试发送已授权的被动阻尼。即使发布成功，也不会继续执行恢复原厂控制器等命令。首帧前失败或首次发布结果未确认时，不发送故障阻尼，也不执行后续命令。

关节状态失效、检测到人工接管或失去独占写入权时，不继续写入。发送进程失效、板卡断电或到驱动的链路中断时，不能保证阻尼送达或设备停止。此时的行为取决于驱动和硬件自身的保护。

查看运行记录时，`lifecycle.on_stop` 是已完成的步骤数，`lifecycle.failed` 是失败原因。仅有命令的停止列表执行成功时，`on_stop_completed` 和 `released` 为 `true`，`stop_confirmed` 仍为 `false`。`damping_sent: true` 只说明板端完成了阻尼发布。以上结果均不能证明机器人已经停止运动。

**HIL 的阻尼会操作真机。** 普通 HIL 无需物理接口。若声明阻尼，启动前先核对配置、关节映射和已声明的设备 ID。须显式填写 `io.qos.joint_state` 和 `io.qos.joint_command`，无需 IMU 或完整标定。自然结束或页面主动停止、仿真已确认停止、原页面仍配对且未强制终止时，独立 ROS 进程才核对清单、现场接口和测量并发送阻尼。`command_timeout_s` 限制整个 HIL 阻尼子进程，包含 ROS 发现与发送。

阻尼使用板端单调时钟检查关节消息到达和发送延迟。取 `max_age_s` 和 `health_s` 中较短的正数。HIL 使用清单中显式填写的值，没有正数时采用 50 ms。真机输出使用补齐[运行默认值](#真机输出的时钟与超时)后的配置。`max_age_s: 0` 不关闭发送健康检查。

## 板端依赖

OMO 使用 Python 3.8+。请确认运行 OMO 的解释器可以导入所选 ROS 后端、设备消息包和用到的服务类型。安装 OMO 不会安装 ROS 或生成原厂消息包。

- **ROS 1** 使用 `rospy`、`roslib.message` 和 `genpy`。运行前确认 `ROS_MASTER_URI` 指向可访问且已启动的 ROS Master。默认地址为 `http://localhost:11311`。OMO 不会启动 Master。配对 HIL 要求 `ROS_MASTER_URI` 指向板卡本机回环地址。原生扩展 `omo._ros1_native` 通过 `roscpp` 收发话题。OMO 在创建端点时从 `genpy` 生成的消息类读取类型、MD5 和字段布局，无需为每种原厂消息重编扩展。服务调用仍用 `rospy`。
- **ROS 2** 使用 `rclpy` 和 `rosidl_runtime_py`。确认服务环境中的 ROS 域和 DDS 配置。原生扩展 `omo._ros_native` 要求话题类型提供 `rosidl_typesupport_cpp` 和 `rosidl_typesupport_introspection_cpp` 库。服务发现与调用仍用 `rclpy`。

配对 HIL 和真机调试优先加载所选版本的 [C++ 收发扩展](install-release.md#执行内核)。扩展须与 OMO 使用同一 CPython ABI。缺少扩展时自动使用对应的 Python 后端，已安装的扩展加载失败时报告错误。

真机会话子进程用 OMO 的 Python 运行 `-m omo.real.live`。HIL 的阻尼步骤使用 `-m omo.real.damping`。两者均保留 ROS 的 Python 和动态库搜索路径。Linux 上会在环境末尾加入已有的 `/usr/lib/python3/dist-packages`。配对 HIL 的仿真通信限定在本机，真机调试和阻尼进程保留设备原有的 ROS 网络配置，包括 ROS 1 的 `ROS_IP` 和 `ROS_HOSTNAME`。

### 选择 ROS 版本

服务先读取 `OMO_ROS_VERSION`，未指定时读取 `ROS_VERSION`，取值为 `1` 或 `2`。两者均未指定时，先尝试导入 `rclpy`，找不到该模块时再尝试 `rospy`。指定版本后只使用该版本。已安装的模块加载失败时会报错。

配对服务 `omo serve --device ID` 找不到所需模块时，按以下顺序查找环境脚本。真机和阻尼子进程也按此顺序加载环境。请确保环境脚本与选定的版本一致。

1. 板端 `OMO_ROS_SETUP` 指定的绝对路径。原厂消息在工作区时，使用已包含 ROS 基础环境的可信 `install/setup.bash`。
2. 服务设置了 `ROS_DISTRO` 时使用 `/opt/ros/<发行版>/setup.bash`。
3. 若只有一个 `/opt/ros/*/setup.bash`，自动选用它。若有多个安装且未指定环境，配对服务会提示指定 `OMO_ROS_SETUP`。加载失败会报告错误。

由[板卡安装器](omo-assistant.md#1-把-omo-安装到板卡)管理的服务把第 1 条要加载的脚本记在 `~/.omo/runtime/ros.env`，并写进服务单元。它由安装时的 `--ros-setup` 给出，应是机器人实际使用的 ROS 环境脚本的绝对路径；安装器不自动查找，不改动用户会话已有的 `OMO_ROS_SETUP`，也不会安装原厂消息包。

不经安装器、需要自定义环境时，可在板端运行 OMO 的用户目录中创建 `~/.config/environment.d/90-omo-ros.conf`。下例选择 ROS 1，路径和 Master 端口按实际环境填写。用户级 systemd 重新加载环境后，新启动的服务读取这些变量。请保持安装器管理的服务单元及 `board.env` 原样，安装器会拒绝服务覆盖文件。

```ini
OMO_ROS_VERSION=1
OMO_ROS_SETUP=/opt/vendor_ws/install/setup.bash
ROS_MASTER_URI=http://127.0.0.1:11311
```

只允许板端管理员选择可信安装目录。项目 YAML 不提供环境脚本。项目启停命令需单独授权。

### ROS 1 的类型和队列

两个后端在 YAML 中都使用 `package/msg/Type` 和 `package/srv/Type`。例如 `sensor_msgs/msg/Imu` 在 ROS 1 中解析为 `sensor_msgs/Imu`，`std_srvs/srv/Trigger` 解析为 `std_srvs/Trigger`。

ROS 1 原生扩展面向控制消息。为限制异常数组长度引起的内存分配，每条消息在编解码时最多分配 1,048,576 个字段和数组元素，嵌套字段也计入。大图像等消息可能超过这个限制。

- **时间与序号**　时间字段仍可写 `header.stamp`，OMO 将 ROS 1 的 `secs`、`nsecs` 与通用记录的 `sec`、`nanosec` 相互转换。将 `fields.sequence` 映射到 `header.seq` 时，OMO 的 C++ 扩展会保留该序号，[rospy 发送时会改写顶层消息的 `header.seq`](https://github.com/ros/ros_comm/blob/noetic-devel/clients/rospy/src/rospy/msg.py#L134-L140)。两种路径都要保留 OMO 帧号时，请映射到独立字段。
- **队列与保留**　`io.qos` 中的 `depth` 指定本地队列深度。OMO 发布时将 `transient_local` 映射为 `latch=True`，向后来连接的订阅者提供最近一条消息。关节指令必须为 `volatile`，不保留历史指令。
- **现场检查**　TCPROS 不提供 DDS 的可靠性和持久性元数据，ROS 1 图报告中这两项及对端队列深度均为 `null`。填写 `best_effort` 不会切换到 UDP。显式配置输入持久性时，OMO 在收包时核对 TCPROS 连接头的 `latching` 标记。
- **会话隔离**　`rospy` 节点的生命周期与进程一致。OMO 为每次真机输出和 HIL 结束后的独立阻尼任务分别启动子进程。同一进程中注销指令发布者后立即在同名话题重建，订阅者可能漏收新一轮指令。配对 HIL 的常驻网关为每次运行分配独立话题命名空间。

## 只读监控

机型配置随项目保存在 `config/sim2real.yaml`。下面各段都是虚构双关节设备的配置片段，不能直接用于实机。其余必需字段和项目结构参见 [Sim2Real 清单](sim2real.md) 与 [示例工程](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/sim2real.yaml)。

```yaml
robot:
  preset: arm.preset.yaml
joints:
  state_space: joint
  command_space: joint
  transmission_plugin: identity
  vendor_map: {joint0: A, joint1: B}
io:
  joint_state:
    node: /bench/driver
    topic: /bench/joints
    type: example_msgs/msg/MeasuredJoints
    fields:
      stamp: header.stamp
      name: name
      position: position
      velocity: velocity
      effort: effort
      device_ok: status.healthy  # 可选
      manual_takeover: status.manual  # 可选
    units: {position: rad, velocity: rad/s, effort: Nm}
  imu:
    node: /bench/driver
    topic: /bench/imu
    type: sensor_msgs/msg/Imu
    fields: {stamp: header.stamp, orientation: orientation, angular_velocity: angular_velocity, linear_acceleration: linear_acceleration}
    units: {angular_velocity: rad/s, linear_acceleration: m/s^2}
  qos:
    joint_state: null
    imu: null
    joint_command: {reliability: reliable, durability: volatile, depth: 1}
  clocks: null
  freshness: null
```

- 用预设的 `jointNames` 确定顺序，按 `vendor_map` 匹配名称。关节消息可以是并行数组，也可以用 `fields.items: joints` 表示逐关节结构体数组，此时 `name/position/velocity/effort` 相对于数组元素。时间戳和硬件状态仍相对于消息根。重复、缺失或多余关节会报错。
- ROS 节点和话题使用全名。每个输入需要唯一且类型匹配的发布者。网页采集与真机输出省略输入 QoS 或设为 `null` 时，两种后端都使用深度 1。ROS 2 还会采用发布者的可靠性和持久性，显式填写时这两项须匹配。输出须明确填写 `io.qos.joint_command`。上例的 `joint_state: null` 不适用于 HIL 阻尼。
- 只读进程每次回传后等待约 1/30 秒。未填写 `io.freshness` 时，读取使用端口的默认超时 5 秒作为年龄上限。真机输出使用[控制周期对应的默认值](#真机输出的时钟与超时)。
- 支持角度 `rad` 或 `deg`、角速度 `rad/s` 或 `deg/s`。向网页统一返回弧度、弧度每秒、牛米和米每二次方秒。姿态按 `w,x,y,z` 排列。IMU 缺测或估计无效时不填零，保留有效的关节数据。
- 只读采集按设备匹配结果和已填的标定项换算关节与 IMU，不创建关节指令发布者，也不接管控制权。
- 样本中的 `calibrated` 表示当前设备的整体标定是否完整。`joint_coordinates` 为 `calibrated` 时，关节方向和零位齐全。为 `partial` 时，只应用了部分关节标定。为 `sensor` 时，只换算单位。若关节标定齐全但所需的 IMU 标定仍缺项，样本可同时包含 `joint_coordinates="calibrated"` 和 `calibrated=false`。

## 真机输出和停止

```yaml
io:
  joint_command:
    node: /bench/driver
    topic: /bench/targets
    type: example_msgs/msg/JointCommand
    fields: {stamp: header.stamp, sequence: sequence, name: name, position: position, velocity: velocity, effort: effort, kp: stiffness, kd: damping}
    units: {position: rad, velocity: rad/s, effort: Nm, kp: Nm/rad, kd: Nm/(rad/s)}
    effort_mode: zero
  rates: {command_hz: 500}
lifecycle:
  on_start: []
  on_stop:
    - command: [/path/to/bench-driver, disable]
protection:
  sender_watchdog: null
  hal_or_hardware_watchdog: null
```

将示例中的命令替换为设备实际支持的[停止步骤](sim2real.md#板端控制权交接)。OMO 不会自动调用 `io.services.stop`，也不要求 `protection.stop_receipt` 或 `io.joint_state.fields.stopped`。旧项目若依赖服务使驱动失能，请将调用和必要的结果检查放进 `on_stop` 命令，并在 BotLab 重新核对启停授权。

- `joint_command.node` 是接收方。整包指令按最近实测的原厂关节顺序编码，也支持 `fields.items`。按驱动需要[选择发送字段](sim2real.md#按字段定义发送内容)。上例每帧发送目标角、速度和两项增益，前馈力矩固定为零。仅接收目标角的接口可用 `fields: {position: q}`，省略 `units` 时角度为弧度。驱动自身的限矩和过期保护必须实测。指令话题要求 `volatile`，不向后来加入的订阅者重放历史指令。
- `device_ok` 和 `manual_takeover` 为可选映射。未提供的反馈保持未知，OMO 无法通过该信号识别故障或人工接管。已配置的反馈必须是布尔值，若消息缺失该字段、格式有误或报告故障或接管，则停止写入。
- `protection.hal_or_hardware_watchdog` 可省略或设为 `null`，表示底层独立保护情况未知。若声明这项保护，需要有实测依据并设置 `verified: true`。板端发送器只能在自身仍运行时处理超时。
- `on_start` 完成后才检查指令接收方、创建发布者并核对新反馈。指令话题只允许一个发布者，YAML 指定的接收端必须存在且唯一。允许录包等其他订阅者。ROS 图无法判断额外订阅者如何使用指令。

[`CommandEncoder`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/commands.py) 为当前设备缓存字段、单位、关节方向与零偏。原有的 `io.joint_state` 整包路径在接管时绑定关节顺序，反馈顺序在运行中改变会终止原生周期发送。使用 `io.inputs` 时，具名数组按 `fields.name` 重排到项目顺序，无名数组按配置顺序读取。使用 `io.outputs` 时，每组按各自的 `joint` 或 `joints` 选择关节，省略选择时按项目顺序发送。每个关节至少发送一个数值字段，可跨话题拆分，同一关节的同一数值字段不能重复映射。

在下文所述的原生周期模式中，使用 `io.inputs` 或 `io.outputs` 的单话题和多话题沿用同一个原生反馈缓存和周期发送线程。启动时绑定物理话题、字段、项目顺序和单位换算。接收线程将多路反馈对齐，并保留最早样本的时间。暂时错位时可读取上一组仍有效的完整反馈，超时、设备异常或手动接管仍会中止发送。新目标只需编码一次，整组准备好后才替换旧目标。重发时由 C++ 更新消息头、检查有效期并依次发布，无需 Python 逐周期参与。多话题共享同一轮发送的序号和时间戳，实际到达时间可能不同，部分消息发出后无法撤回。

### 真机输出的时钟与超时

HIL 收到控制结果后才推进一个仿真控制周期。真机由板端调度，按项目控制频率请求计算，按设备发送频率发布。每次请求用一份可用观测计算控制图，模型调用次数由控制图决定。控制频率 50 Hz、发送频率 500 Hz 时，计划每 20 ms 请求一次计算，每 2 ms 发送一次，两个结果之间可重发仍有效的目标。控制进程同时只处理一份请求，不积压历史观测。

真机由发送器统一调度。首步从取最新观测并请求计算时起算，模型加载和接管不计入。调度以控制周期为基准，迟到整周期时跳过错过的时刻，不补算积压动作。板内进程按会话约定的关节顺序交换定长二进制数据。收到结果时唤醒发送器，在可用的发送时刻发布。独立通道按步号回传决策和指标，监控阻塞时可丢弃显示帧。

配置的频率是调度目标，系统负载、消息编解码和网络延迟都会影响实际频率。ROS 1 和 ROS 2 都不保证实时性。ROS 1 原生扩展的性能验证仅覆盖[本机虚拟回环](install-release.md#ros-1-本机回环测试)，请用[板端逐帧耗时](#板端逐帧耗时)核对目标设备上的表现。

**ROS 1 的控制权检查**　接管时同步核对端点、类型、连接和 Master 注册信息，检查通过后才允许输出。运行中，[后台线程](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/ros1_graph.py)定期复查。发现输入来源不符、本机订阅丢失、指令话题出现其他发布者、指定接收者丢失或相关节点 URI 改变时，OMO 停止输出。原生和 Python 路径使用同一规则。

控制采样和指令发送不等待 Master。注册信息不会按控制周期或 `health_s` 过期。运行中若 Master 通信中断，后台会记录警告并重试。此时无法通过 Master 发现新的指令发布者，两次成功查询之间的短暂变化也可能漏检。驱动断连或关节反馈超时仍会触发停发。现场检查和只读监控仍可同步查询 Master。

**原生接收与周期发送**　ROS 1 和 ROS 2 共用 C++ 反馈缓存。网页采集只打开接收端，不创建指令发布者或发送线程。关节标定和策略运行共用周期调度、首发确认和停止流程。

- 两个原生后端都按就绪话题轮询。后台接收每轮从每个就绪订阅最多取一条，再处理下一轮。单次前台轮询交付一条后，从下一个订阅开始。各订阅仍按各自的队列深度保留消息。
- 原生接收端在成功取出并解码消息时记录板端单调时间与 ROS 时间。ROS 1 的 TCPROS 到包与回调排队发生在取包之前，排队时间不计入取包后的数据年龄。排查积压时，用 `omo._ros1_native.transport_receipt(handle, index)` 读取接收序号和 roscpp 到包时间（纳秒）。若序号与 `latest()` 第四项一致，用 `latest()` 第二项减去到包时间，即可估算排队和解码用时。没有匹配的到包记录时返回 `None`。
- 接收线程校验新反馈、关节顺序和已声明的硬件状态。ROS 2 在首次绑定端点后按图变化事件复查。按接收时间计时时，重复的正值关节或 IMU 时间戳沿用原数据和原到达时间。零值或倒退仍报错。
- 每个必需的物理话题都有自己的接收计时器，使用相同的 `health_s` 上限。同一话题的多个映射字段只计一次。收到新有效包只更新该话题，重复时间戳不会续期。无时间戳的消息使用板端接收时间。接收线程维护下一个到期的话题，发送线程每次发布前检查，无需重新遍历所有订阅。
- 观测对齐单独检查。输入时间差超过 `max_skew_s` 时，可以暂用上一组仍有效的完整观测。各话题继续独立计时，原观测的年龄不变。即使每路都在更新，长期无法对齐也会使原观测过期。
- 例如 20 路关节各占一个话题，只有 `/q7` 停更且先达到健康时限时，日志显示 `sender health stale on /q7` 和实际耗时、阈值、超出量。其他话题持续更新也不能替它续期。若各路都在更新但沿用的观测过期，日志显示 `stale aligned ROS feedback` 或 `stale aligned ROS measurement`。
- 每次策略请求只读一份完整观测。控制器与显示复用同一份数据，回包和心跳只取反馈状态。控制器按会话准备观测索引、模型与设备约束，按调用批量填入实测关节和 IMU。每个进程在自己的边界校验指令。若要按最新状态重新限矩，还需校验变换后的目标。
- 通过校验的目标放入一个待发槽。支持的扁平关节消息直接写入 ROS 缓冲区。提交后可以开始下一次计算，若第二份结果已就绪而上次首发还未确认，先领取上次回执。不会排队累积历史目标。
- C++ 按 `command_hz` 发布，每次读取最新的反馈状态和截止时间，更新映射的序号和时间戳。重发时不进入 Python、不遍历关节。首发回执只确认本机 ROS 发布调用成功，无法证明设备已执行。只有实际发布成功才更新曲线和发布计数。结束时先等待发送线程退出、处理最后的回执，再移除发布者或执行阻尼。

[C++ 周期发送器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/stream.py)按目标能否安全重发决定是否缓存重发。标定时，Python 根据实测起点生成正弦目标。C++ 负责反馈时效、发送时刻和回执，标定时长从首次确认发布起算。若按转速动态限矩，标定每次都提交重新计算的目标。需要逐次重算限矩的异步策略及缺少原生 ROS 扩展的环境仍由 [Python 调度](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/sender.py)。

网页启动的真机策略没有从请求时刻起算的固定两周期计算限时。直接调用 [`DevicePolicy(project, live=False)`](sim2real.md#24-本地策略与发送接口)时另有时限。启用观测年龄检查时，原始输入仍须在首发时有效，接收新测量不会给旧计算结果续期。输入年龄从所有必需输入中最早的一路算起。计算完成后才开始计算这次结果的发送时限。每个新目标首次确认发布后，才开始计算该目标的换帧时限。重复发送不会重置换帧时限。日志中的 `elapsed`、`limit`、`overdue` 分别表示实际用时、可用时间和超出时间，单位为毫秒。

`command_hz` 指定指令发送频率。引用预设时，控制频率来自 `config/runtime.yaml` 的 `control_hz`。以下默认值按控制周期 `T = 1 / control_hz` 计算，只用于真机策略和关节标定，不写回项目。

| 省略或整项设为 `null` | 使用的默认值 | 含义 |
| --- | --- | --- |
| `io.clocks` | 板端单调时钟 | 原生后端从成功取包时起计时。接管时检查关节源是否推进，运行时同戳包不刷新时效 |
| `io.freshness` | `max_age_s = 2T`，`max_skew_s = T` | 最旧测量的最大年龄，以及各路测量之间允许的最大时间差 |
| `protection.sender_watchdog` | `ttl_s = 2T`，`health_s = 2T`，`target_timeout_s = ttl_s` | 计算完成后的发送时限、每路必需反馈的健康时限和真机策略的换帧时限 |

例如 50 Hz 控制、500 Hz 发送时，默认测量年龄、发送时限、关节反馈健康时限和换帧时限都是 40 ms，双路偏差上限为 20 ms。以下是项目 `config/sim2real.yaml` 中两个可独立关闭的选项，单位为秒。

```yaml
io:
  freshness: {max_age_s: 0, max_skew_s: 0.02}
protection:
  sender_watchdog: {target_timeout_s: 0}
```

- `max_age_s: 0` 关闭关节与 IMU 的观测年龄上限。较晚返回的结果可能使用较早的观测。仍检查时间戳、输入更新和双路偏差。`max_skew_s: 0` 要求两路时间相同。
- `target_timeout_s: 0` 只关闭真机策略的换帧超时。若计算进程卡住且其他条件仍满足，发送器可能持续重发最后一个有效目标。此设置不改变关节标定的计时。
- 只填 `target_timeout_s` 时，`ttl_s` 和 `health_s` 仍取默认值。显式设置这两项时应一起提供正数。关节反馈中断仍可能触发 `health_s`，策略进程退出或连接丢失仍停止。

如果设备的测量时间始终为零，但有单独的发布时间，可在 `io.joint_state.fields` 增加 `publish_stamp: header.stamp`。接收时间模式下，发送器仅用这个字段判断消息是否在更新。`stamp` 仍指向真实的测量时间，指令中的 `meas_stamp` 原样回传，离线检查仍会报告无效的测量时间。

接收时间只能衡量取包后的等待，无法确认从传感器采样到取包的延迟，也不能证明多路传感器已同步。若测量已经使用共同的 ROS 时钟，可配置 `clocks: {joint_state: ros, imu: ros}` 按源时间戳检查。只做关节标定时只检查关节输入。

### 板端启动耗时

在 BotLab 启动真机策略或标定后，等本轮结束，在板端的 `~/botlab/runs/<运行编号>.log` 查找 `omo-startup:`。例如查看第 80 次运行可用 `grep '^omo-startup:' ~/botlab/runs/80.log`。这行 JSON 用板端同一单调时钟计时，单位为毫秒。控制期间只在内存保留时间，关闭控制端口后输出。HIL 和只读预览不生成这行记录。

| 字段 | 计时范围 |
| --- | --- |
| `to_first_request_ms` | OMO 开始处理本次启动请求到首个策略请求，或标定的首个目标计算。板端独立任务从每次启动或恢复该段任务时算起 |
| `first_request_to_publish_ms` | 首个请求到首次确认发布完成，对应逐帧 CSV 首步的 `first_output_ms`。原生周期写入取发送线程回执的实际完成时刻 |
| `to_first_publish_ms` | 从处理启动请求到首次确认发布，等于上面两段的和，末位可能因舍入略有差异 |
| `launch_to_first_publish_ms` | 从准备启动控制子进程到首次确认发布。这个起点早于运行记录的 `started_at`，网页收到运行状态还会有网络延迟 |
| `armed_to_first_request_ms` | 完成接管到首个请求，包含启用发送端口与首次采样 |

要定位启动慢的环节，先看 `phases_ms`。其中 `prepare` 包含板端验证项目和关闭观察进程，`host` 包含准备启动命令、加载 ROS 环境和启动 Python，`manifest` 是读取并检查设备配置。随后依次是 `policy`（计算进程启动至策略就绪，标定时省略）、`ros`（初始化 ROS 端口及发现输入）、`gc`（主动垃圾回收）和 `handoff`（接管控制权）。

`handoff` **已包含**顶层 `on_start_ms` 数组和 `phases_ms.inspect` 的耗时，失败时还可能包含回滚。数组按项目中 `lifecycle.on_start` 的顺序记录实际执行过的每条命令耗时，只记时长。用它分辨具体哪条命令耗时较长。`inspect` 包含接管后检查 ROS 通信、等待接收端和新鲜反馈。

启动阶段抛出异常时，`failed_phase` 标出失败环节。接管后至首次发布前的异常记为 `first_publish`。未到达的请求或未确认的首发没有相应耗时字段，提前取消时结合 `omo-result` 和运行记录判断。进程未能启动、被强制结束或设备断电时可能没有启动日志。

以上统计不含浏览器点击到板端收到请求、驱动执行与电机响应。逐帧 CSV 仍从首次计算请求计时，反馈到首次发布的耗时取同一行的 `age_ms + first_output_ms`。

### 板端逐帧耗时

真机运行或标定结束后，在板上查看 `~/botlab/runs/<运行编号>.timing.csv`。项目每次请求计算记一行，重复发布同一目标只增加 `writes`。标定每次生成正弦目标记一行。BotLab 日志中的 `omo-timing` 给出文件名、最后请求的步号 `last_step`、最后确认发布的步号 `last_sent` 和发布序号 `last_write`。

本地策略在组装 PD 指令帧时发生目标角裁剪，`omo-timing` 会增加 `q_des_clips`，按关节名汇总本次运行中发生裁剪的帧数。统计以发送器收到的有效策略回复为准。同一帧重复发布只计一次，未发生裁剪时省略此项。

先看相邻两行。以第 28 步的请求为时间零点，假设其首次确认发布在 11.514 ms，换帧时限为 40 ms，则第 28 步的目标到 51.514 ms 才过期。若第 29 步在 21.302 ms 请求，`previous_left_ms` 为 30.212 ms。关闭换帧超时时，`previous_left_ms` 和 `output_deadline_ms` 均留空。

| 字段 | 读法 |
| --- | --- |
| `request_ms`、`interval_ms`、`late_ms` | 相对首次请求的时间、相邻请求间隔、比计划晚了多久 |
| `age_ms`、`budget_ms`、`previous_left_ms` | 本步观测年龄、从请求到首发截止的总时长、请求时上一条已发布目标的剩余时间。尚未返回结果时只记录已知的观测预算 |
| `output_deadline_ms` | 目标换帧截止时刻，相对本次运行首次请求 |
| `to_worker_ms`、`compute_ms`、`from_worker_ms` | 从请求到策略开始、策略计算、从计算结束到发送器读完结果。首尾两段包含进程调度、编解码和等待 |
| `cpu_ms` | 策略计算线程实际占用的 CPU 时间，不包括其他推理线程。与 `compute_ms` 的差值包含等待及调度时间 |
| `inference_ms`、`calls` | 控制图上报的推理耗时与调用次数。推理耗时已计入计算，不要重复相加 |
| `q_des_clips` | 本步组装指令帧时裁剪了多少个关节的 PD 目标角。不包含项目控制器内部自行裁剪的次数 |
| `worker_done_ms`、`reply_ms`、`first_output_ms` | 从请求分别到计算完成、发送器取得结果、首次确认发布。可分别与 `previous_left_ms` 比较 |
| `wait_send_ms`、`send_ms`、`margin_ms` | 取得结果到调用发送端口、首次发送调用、确认发布时距首发截止还剩多久。发送调用含检查、组装及 ROS 发布，不代表驱动已执行 |
| `max_loop_gap_ms`、`max_sample_ms`、`max_map_ms` | 完整采样间隔、读取状态和映射观测的最大值。原生周期模式仅在请求时完整采样 |
| `slot_wait_ms` | 原生目标提交前至首发调用开始，包含交接、等待发送时刻、线程唤醒和更新消息头。与 `max_prepare_ms` 相加等于该路径的 `wait_send_ms` |
| `max_write_gap_ms` | 原生发送线程两次成功发布之间的最大间隔，含切换目标时的间隔。该路径的 `send_ms` 只计 ROS 发布调用，`wait_send_ms` 包含组装及等待发送时刻 |
| `gap_late_ms`、`gap_prepare_ms`、`gap_publish_ms` | 对应同一次最长发布间隔，依次为超出计划等待的时间、发送线程准备与取锁、ROS 发布调用。三项相加后与最大间隔的差为计划内等待。唤醒迟到可包含调度和锁竞争，不能据此单独计算操作系统排队时间 |
| `max_prepare_ms`、`max_send_ms`、`last_write` | 原生路径记录取得结果至交给 C++ 前的耗时、最长 ROS 发布调用和最后发布序号。最长调用可能发生在其他发送间隔 |
| `max_pack_ms`、`max_json_ms`、`max_pipe_ms`、`display_drops` | 此目标的显示数据组装、后台编码、写入板内管道的最大耗时，以及显示队列满时丢弃的帧数。后台工作与控制并行，管道耗时不等于网络往返时间 |

`state` 为 `sent` 表示已确认发布，`received` 表示已取得结果，`submitted` 表示已交给发送线程、等待首发回执。`cancelled` 和 `failed` 表示停止或故障时没有取得该目标的首发回执。`waiting` 表示没有取得完整结果。`unconsumed` 表示停止流程结束后才从进程通道读到结果。此时只记录计算信息，无法判断结果何时到达，不补发指令。`completed`、`stopped`、`error` 表示策略结束、请求停止或返回错误。空白值表示未测得或不适用。

控制期间仅在内存保留最近 8192 步，不记录关节值、目标或模型输入。正常结束或异常退出并关闭端口后再写盘，随最近 20 次运行记录一起轮换。断电或进程被强制终止时可能没有文件。只读采集与 HIL 不生成此文件。

## 关节标定

第一条正弦指令在板端 ROS 发布成功时，标定曲线从 0 秒开始。准备会话、读取初始姿态和准备首帧的时间不计入正弦相位和标定时长。每条待发指令仍从生成时检查有效期，每份反馈仍从采样或接收时检查时效。首次发布后，标定发送器按最近一次新指令成功发布的时间检查发送间隔。重复发送同一帧不会延长时限。ROS 发布成功只能说明板端完成了发布调用。

只订阅一路关节状态且订阅深度为 1 时，发送循环直接读取最新反馈。状态和指令在一轮内各转换一次。多路传感器反馈仍由 ROS 接收线程处理。标定和阻尼共用相同的 ROS 消息构造方式。

零点尚未对齐时，传感器角度可能超出模型范围。真机关节标定忽略预设的 `jointPositionLimits`，不按模型范围拒绝实测角度或裁剪目标。这个规则同时适用于所选关节和其他保持姿态的关节。真机策略运行、HIL 和仿真预览仍按各自的配置执行。

只有在 `sim2real.yaml` 显式填写 `limits.position` 时，标定才检查角度上下限。点击开始后，OMO 先用最新的只读观测检查所选关节的完整正弦行程和其他关节的保持位置。越界时，BotLab 显示关节名、角度或行程和允许范围。采集继续，OMO 不执行 `on_start`，也不发送控制指令。接管后会用新的实测值再次检查，并以这次测量为准。

显式范围以弧度为单位，按各关节当前使用的坐标填写。OMO 按 `direction × (传感器角度 − zero_rad)` 计算关节角度，发送前按同一组参数反向换算目标。要修正零点，将 `calibration.joints.<关节名>.zero_rad` 设为该关节处于模型零位时的传感器角度，再重新部署项目。

曲线从第一条确认发布的控制帧开始。若接管后首帧失败，日志会保留原始错误和停止结果。`control_output` 为 `not_attempted` 表示本次 OMO 尚未尝试发布控制帧，`unconfirmed` 表示已尝试但未确认。两种情况都不能证明设备已停止。

使用 `robot.preset` 时，默认按预设的 `jointNames` 原生顺序读取 `kp` 和 `kd`。每个参数可以是全体关节共用的数值，也可以是与关节数量相同的数组。需要覆盖时，像下例一样显式填写完整的 `behaviors.hold`。覆盖项不完整或超限会直接报错。待机、站立、预设停止姿态和项目自检清单都不参与正弦测试。

```yaml
behaviors:
  hold:
    mode: position_pd
    kp: {joint0: 10, joint1: 20}
    kd: {joint0: 0.5, joint1: 0.8}
limits:
  position: {joint0: [-2, 2], joint1: [-2, 2]}
  velocity: {joint0: [-5, 5], joint1: [-5, 5]}
  effort: {joint0: [-8, 8], joint1: [-8, 8]}
  gains:
    kp: {joint0: [0, 25], joint1: [0, 25]}
    kd: {joint0: [0, 1], joint1: [0, 1]}
  slew: {joint0: 1, joint1: 1}
```

正弦标定要求每个关节都映射 `position`。保持增益应满足 `kp > 0` 和 `kd ≥ 0`。`limits.gains` 只限定范围，不提供增益值。所选关节以接管后的首次实测位置为中心，目标为 `q₀ + A sin(2πft)`。其他关节保持各自的首次实测角度，全部关节速度目标和前馈均为零。幅值用弧度、频率用 Hz、时长用秒，均须有限且大于零。频率需低于发送频率的一半。

峰值速度 `2πfA` 必须满足双向速度范围。可选的 `limits.slew` 为每个关节设置额外的正数变化率上限，填写时峰值速度也必须满足这项限制。运行中检查数据有效性、显式角度限位、速度、力矩和按当前测量估算的 PD 力矩。到时进入与真机项目相同的正常结束流程。曲线比较的是原始目标角度、仿真反馈与实测反馈，试验不会自动改写方向、零位或增益。
