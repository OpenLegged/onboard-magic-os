# BotLab 真机调试与 ROS 1、ROS 2

BotLab 用一个设备会话串联只读采集和真机输出。板端采集进程按[项目映射](sim2real.md#按项目名称绑定-ros-话题)订阅关节、具名传感器及可用的 IMU，开始标定或运行项目时切换为发送进程。两种输出共用设备读取、控制权交接、限位、编码和停止流程。网页可用固定基座仿真对照已发指令，仿真结果不进入真机控制环。

ROS 1 和 ROS 2 均通过 [`RosEndpoints`](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/endpoints.py) 管理订阅、发布和回调。[网页 HIL](hil.md#时钟与调度) 按仿真时钟同步步进。真机按 [`sim2real.yaml`](sim2real.md) 直接映射原厂节点、话题和消息类型，按板端时钟运行。切换 ROS 版本不改变控制器接口、采集流程、控制权交接或停止流程。整体分工见 [OMO 架构](architecture.md)。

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

**读取真机画布模型**　如果 `robot.observe` 回执含 `robot_model: 1`，已配对客户端可在只读采集期间请求当前项目的原始模型。旧客户端可忽略该字段。旧板端没有这个字段，客户端应跳过下载。此功能无需在部署时转换模型，已有完整项目可直接使用。

- `robot.model` 传入当前 `project_id`、`build_id` 和 `stream`。板端从已校验的项目归档和按文件独立存储的资源（`splitBlobs`）中解析项目声明的机器人入口，返回 `entry`、`chunk`（分块字节数，当前为 256 KiB）和 `files`。每项有相对路径 `path`、字节数 `size` 和小写十六进制 `sha256`。只读取 MJCF 或本地 URDF 和依赖文件，最多 1024 个文件、96 MiB，其中文本模型合计最多 16 MiB。
- `robot.model.read` 携带上述三个标识及从零起算的文件序号 `index` 和字节偏移 `offset`，回执为相同的 `index`、`offset` 和标准 Base64 编码的 `data`。每次读到一个分块或文件末尾。客户端不能指定文件路径。按清单校验大小和摘要后，可按设备、项目、构建缓存。
- 读取模型不续租，也不会启动控制器。下载期间继续发 `robot.alive`，准备清单期间可发 `robot.close` 取消。客户端应在启动前结束下载。观测关闭、切换到输出或连接断开后，原观测流不能再下载文件。

**开始输出**　`start` 请求须指定 `mode=real`、`confirm_motion: true`，并匹配同一连接、采集流、设备、项目和当前构建。服务要求最近一次合格的采集样本距今不超过 1 秒，按板端采集进程读出样本的时刻计算。这项启动检查和网页续租独立生效。运行中记录的观测年龄不设门限。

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
6. 对支持遥控的真机策略，独立发送进程等待单次策略响应超过 250 ms 时走原有故障停止流程。低频策略的等待上限取 250 ms 和两个控制周期中的较大值。这项遥控检查独立于可选的发送超时。

回零指向策略输入零速度，控制器继续运行。停止真机任务仍使用「停止」。板端通过 `sample.telemetry.drive_keys` 和 `drive_tick` 通知网页当前可用键位及板端单调时钟时间。旧版 OMO 不提供这些字段，网页不会发送按键。

### 标定和策略各需要哪些数据

采集开始时，OMO 分别判断关节标定和策略运行是否具备所需配置。修改动作参数可直接重试。更改项目配置后需要重新部署并采集。

只读采集、启停授权审核和关节标定会校验部署包，并静态读取项目的[机器人绑定和运行参数](sim2real.md#1-配置归属)。项目在 `controller.py` 中用唯一的 `Robot` 绑定模型和预设，`config/runtime.yaml` 保留 `control_hz`。板端解析这些资源时不执行项目代码。标定由发送进程内置的正弦发生器完成，无需加载策略模型。

| 操作 | 必需的测量 | 标定与坐标 |
| --- | --- | --- |
| 关节标定 | 当前设备的关节位置、速度和力矩，无需 IMU | 每个关节按已填写的方向和零位换算。反馈、正弦目标、保持目标和限位使用同一套坐标 |
| 真机策略运行 | 关节及所有已配置的传感器均有效。项目不需要 IMU 时可省略该输入和对应标定 | 设备 ID 必须匹配，所用关节的方向和零位、所需 IMU 的安装方向和零偏须完整 |

只有 `calibration.device_id` 与当前设备匹配时，OMO 才会应用标定。未绑定设备时，只读采集和关节标定使用传感器坐标。若指定了其他设备的 ID，只读采集仍可显示传感器值，关节标定和策略输出都不可用。

只读采集和关节标定时，可省略整个 `calibration`，也可绑定 `device_id` 后在 `calibration.joints` 中逐项填写实测方向和零位。缺方向按 +1、缺零位按 0 rad 换算，不写回项目。例如只填 `direction: -1` 时，传感器读数 0.3 rad 对应 −0.3 rad。标定版本按内容自动计算。详见[单机标定](sim2real.md#单机标定)。

每次启动真机输出都要在 BotLab 确认本次动作。项目[启停步骤](sim2real.md#板端控制权交接)另行授权，两个列表均为空时无需启停授权。已批准的有效配置可复用，授权本身不会启动项目。

## 正常结束与故障停机

真机标定和项目运行共用 `lifecycle.on_start` 与 `lifecycle.on_stop`。点击「停止」、标定到时或策略正常完成时，OMO 停止周期发送，按项目声明的顺序执行 `on_stop`。

- **仅有命令或空列表**　OMO 移除指令发布者，再依次执行命令。某条命令超时或退出码非零时，停止执行后续命令。`on_stop: []` 表示不执行额外动作。
- **首项为阻尼**　只允许把 `action: damping` 放在 `on_stop` 第一项，每个关节都须映射 `position`、`velocity`、`effort`、`kp` 和 `kd`。发送器在原厂关节坐标下使用最新实测角度、零刚度、零目标速度、零前馈和配置的正数 `kd`，向全部关节发布阻尼指令。正常完成后移除发布者，再执行后续命令。已进入可输出状态但在首帧发布前正常撤销时，跳过阻尼并记录 `cancelled_before_control: true`。

[阻尼检查](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/damping.py)要求 `duration_s` 至少覆盖两个发送周期且不超过 `command_timeout_s`。各关节的力矩范围和已配置的 `limits.gains.kp` 范围都须包含零。每次发送还会检查 `|kd × 实测速度|` 是否在正反两个方向允许的力矩范围内。

在 `lifecycle.on_stop[0].kd` 填写停止阻尼增益，随设备、接口和启停步骤单独授权。策略的 `limits.gains.kd` 只约束工作增益。旧[机器人预设](sim2real.md#23-预设中的控制限制)中的 `limits.gains.safe_damping` 仍须与停止阻尼增益相等。该旧字段会触发迁移提示。确认生命周期中的停止增益后即可移除旧字段。升级后，未声明该旧字段的阻尼配置需要重新授权。修改停止增益、持续时间或设备配置也需要重新授权。

**异常中断**　页面断连、超时或策略报错时，发送进程保留故障原因。即使停止步骤成功，本次运行仍按故障记录。

- **仅有命令**　控制权仍有效且指令发布者成功撤销时，按顺序执行 `on_stop`。出现设备故障、人工接管、控制权丢失或撤销发布者失败时，不执行恢复命令。
- **首项为阻尼**　如果本次会话已经发过真机控制指令，板端发送器仍正常、关节状态新鲜且仍有独占写入权，OMO 可尝试发送已授权的被动阻尼。即使发布成功，也不会继续执行恢复原厂控制器等命令。首帧前失败或首次发布结果未确认时，不发送故障阻尼，也不执行后续命令。

关节状态失效、检测到人工接管或失去独占写入权时，不继续写入。发送进程失效、板卡断电或到驱动的链路中断时，不能保证阻尼送达或设备停止。此时的行为取决于驱动和硬件自身的保护。

查看运行记录时，`lifecycle.on_stop` 是已完成的步骤数，`lifecycle.failed` 是失败原因。仅有命令的停止列表执行成功时，`on_stop_completed` 和 `released` 为 `true`，`stop_confirmed` 仍为 `false`。`damping_sent: true` 只说明板端完成了阻尼发布。以上结果均不能证明机器人已经停止运动。

**HIL 的阻尼会操作真机。** 普通 HIL 无需物理接口。声明阻尼后，启动前要核对关节映射、预设限位和已声明的设备 ID，无需 IMU 或完整零位标定。每个话题可选填 `qos`。只有自然结束或页面主动停止、仿真已确认停止、原页面仍配对且未强制终止时，独立 ROS 进程才核对现场接口和测量并发送阻尼。`command_timeout_s` 限制整个 HIL 阻尼子进程，包含 ROS 发现与发送。

停止阻尼单独检查关节反馈和发送延迟。该步骤使用已设置的 `health_s`，未设置时按 50 ms 检查。这项检查只在发送停止阻尼时生效，不会给[正常控制的发送超时](#真机输出的时钟与超时)补默认值。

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
- **队列与保留**　每个话题的 `qos.depth` 指定本地队列深度，默认 1。输出只允许 `volatile`，不向新订阅者重放历史指令。
- **现场检查**　TCPROS 不提供 DDS 的可靠性和持久性元数据，ROS 1 图报告中这两项及对端队列深度均为 `null`。填写 `best_effort` 不会切换到 UDP。显式配置输入持久性时，OMO 在收包时核对 TCPROS 连接头的 `latching` 标记。
- **会话隔离**　`rospy` 节点的生命周期与进程一致。OMO 为每次真机输出和 HIL 结束后的独立阻尼任务分别启动子进程。同一进程中注销指令发布者后立即在同名话题重建，订阅者可能漏收新一轮指令。配对 HIL 的常驻网关为每次运行分配独立话题命名空间。

## 只读监控

把[精简模板](config/sim2real.yaml)复制到项目的 `config/sim2real.yaml`，先核对输入。下面的虚构示例使用自定义关节消息和标准 IMU。关节在项目中叫 `joint0`、`joint1`，在原厂消息中叫 `A`、`B`。

```yaml
io:
  vendor_map: {joint0: A, joint1: B}
  inputs:
    feedback:
      node: /bench/driver
      topic: /bench/joints
      type: example_msgs/msg/MeasuredJoints
      fields:
        stamp: header.stamp
        name: name
        position: position
        velocity: velocity
        effort: effort
        device_ok: status.healthy
        manual_takeover: status.manual
      qos: {depth: 1}
    imu:
      node: /bench/driver
      topic: /bench/imu
      type: sensor_msgs/msg/Imu
```

1. 核对发布节点、话题全名和消息类型，确认每路输入只有一个匹配的发布者。`sensor_msgs/msg/JointState` 和 `sensor_msgs/msg/Imu` 的标准输入自动映射。自定义消息按 `fields` 读取，结构体列表可用 `fields.items`。`units` 省略时采用 SI 单位。
2. 核对关节顺序和名称。`io.vendor_map` 可用普通字符串指定原厂名，或在每个方向只有一个关节数组时用 `joints[0]`、`joints[id=12]`、`joints[name=hip]` 指定收发共用的映射。多个数组或收发顺序不同时，请分别填写带别名的输入和输出路径。无名数组未指定路径时按 `joints` 的顺序读取，省略时按预设顺序。单关节绑定用 `joint`。完整规则见[话题映射](sim2real.md#按项目名称绑定-ros-话题)。
3. 检查[每个话题的 QoS](sim2real.md#qos服务与时钟)。允许省略或部分覆盖。上例只指定了本地队列深度，ROS 2 仍需发现可靠性和持久性。自动发现不唯一时会报错，不能自行选取其中一个端点。
4. 观察方向、零位和单位。网页统一使用 rad、rad/s、N·m 和 m/s²。姿态按 `w,x,y,z` 排列。IMU 缺测或估计无效时不填零，保留有效的关节数据。只读采集不会创建指令发布者或接管控制权。

`joint_coordinates` 为 `sensor` 时仅换算单位，`partial` 表示使用了部分关节标定，`calibrated` 表示关节方向和零位齐全。样本中的 `calibrated` 单独标记整体标定是否完整。关节标定齐全但所需的 IMU 标定仍缺项时，这个值仍为 `false`。

## 真机输出和停止

将下面的 `outputs` 和 `command_hz` 合并到原有的 `io` 中。示例向虚构的 PD 驱动发送绝对目标角、目标速度、零前馈和两项工作增益。`lifecycle` 放在顶层。示例命令须替换成设备实际支持且已核实的停止步骤。

```yaml
io:
  outputs:
    targets:
      node: /bench/driver
      topic: /bench/targets
      type: example_msgs/msg/JointCommand
      fields:
        stamp: header.stamp
        sequence: sequence
        joints:
          name: name
          position: position
          velocity: velocity
          effort: {constant: 0}
          kp: stiffness
          kd: damping
      qos: {durability: volatile}
  command_hz: 500
lifecycle:
  on_start: []
  on_stop:
    - command: [/path/to/bench-driver, disable]
```

- `node` 指定接收方。数组的发送顺序由 `io.vendor_map` 输出路径或 `joints` 指定。两者都省略时，普通输出按预设 `jointNames` 排列，带 `encoder` 的数组会拒绝加载。`joint` 发送单关节标量。驱动只接收目标角时可用 `fields: {position: q}`。每个关节至少发送一个数值字段，同一字段只能映射一次。详见[输出字段](sim2real.md#按字段定义发送内容)。
- 驱动要求常量、数组补位或校验码时，请核对[固定字段、补位与报文编码](sim2real.md#固定字段补位与报文编码)。离线检查的 JSON 报告在输出端点的 `bindings` 中列出解析后的编码器和固定值。
- 输出的持久性只能是 `volatile`。完成 `on_start` 后还要核对指令接收方、独占写入权和接管后的新反馈。多话题消息即使共用同一轮序号和时间戳，也可能在不同时刻到达，已发出的消息无法撤回。
- 上例输入中的 `device_ok` 和 `manual_takeover` 可选。声明后缺少字段、格式不为布尔值、设备报告故障或人工接管时，OMO 停止写入。省略时无法靠这些信号识别异常。
- 声明 `io.services` 不会自动调用服务。如需失能或检查停止结果，请在授权的 `on_stop` 命令中处理。空列表表示停发后无额外动作。请在部署时查验驱动的限矩、独立看门狗和断链处理能力。板端发送器失效时，软件无法保证设备停机。

### 真机输出的时钟与超时

真机按 `config/runtime.yaml` 的 `control_hz` 请求计算，按 `io.command_hz` 发送指令。50 Hz 控制、500 Hz 发送时，计划每 20 ms 请求一次计算，每 2 ms 发布一次。控制进程同时只处理一个请求，错过整周期时跳过已错过的时刻。两次计算结果之间可以重发同一目标。请用[板端逐帧耗时](#板端逐帧耗时)核对实际调度。

**如何看反馈时间**　默认使用板端接收时间，原生后端在成功取包和解码时记录时间。它不含传感器采样、传输和取包前排队的耗时。若各路有同步的 ROS 源时间戳，可按上例的输入别名填写 `io.clocks`，例如 `clocks: {feedback: ros, imu: ros}`。若测量时间始终为零但另有发布时间，可在相应输入的完整 `fields` 映射中加 `publish_stamp: header.stamp`，在接收时间模式下用它判断更新。`stamp` 仍指向真实测量时间。

- `age_ms` 表示当前观测中最早一路数据的年龄。`skew_ms` 表示各路最晚和最早时间之差。采集和输出可在 `sample.freshness` 查看当前值、均值、最大值和近期 P95。`inputs` 按物理话题列出年龄、接收后经过的时间和频率。
- 两项都只作指标。系统读取各路最新可用数据，不因年龄或时间差拒收、暂停或回退到上一组。接管时要求新反馈，数据完整性、时间戳有效性、设备状态和控制权仍单独检查。

**如何设置发送超时**　下例只检查反馈静默。三个时限彼此独立，均为可选的有限正数，以秒为单位。没有默认值。要停用某项，省略该键。省略整段时三项都不启用。

```yaml
sender_watchdog:
  health_s: 0.06
```

| 可选字段 | 从何时开始计时 | 现场应核对的风险 |
| --- | --- | --- |
| `ttl_s` | 策略计算完成或标定目标生成，限首次发布 | 不限制计算本身。未启用时，迟到的结果仍可能发出 |
| `health_s` | 每路必需物理话题的上次有效更新，按板端单调时钟计时 | 同一话题的多个字段共用计时，其他话题不能为它续期。未启用时，单路静默可能不触发停发 |
| `target_timeout_s` | 新目标首次确认发布，限下一目标替换它的时间 | 原样重发不续期。未启用且计算卡住时，只要其他条件仍满足，发送器可能一直重发旧目标 |

上例中，任一路必需反馈静默达到 60 ms 都会触发超时。即使反馈一直更新，也不能保证控制器不断产生新目标。网页 `robot.alive` 续租、支持键盘遥控的策略响应检查、主动停止和进程异常处理各自独立。超时日志中的 `elapsed`、`limit`、`overdue` 分别是实际耗时、时限和超出量，单位为毫秒。

**ROS 1 的控制权检查**　接管时同步核对端点、类型、连接和 Master 注册信息。运行中由[后台线程](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/ros1_graph.py)复查。发现输入来源不符、订阅丢失、其他指令发布者、指定接收者丢失或相关节点 URI 改变时，OMO 停止输出。控制采样和指令发送不等待 Master。通信中断时会记录警告并重试，期间可能漏检注册变化。`health_s` 只限制必需反馈的静默时间，不限制 Master 查询耗时。

### 板端启动耗时

在 BotLab 启动真机策略或标定后，等本轮结束，在板端的 `~/botlab/runs/<运行编号>.log` 查找 `omo-startup:`。例如查看第 80 次运行可用 `grep '^omo-startup:' ~/botlab/runs/80.log`。这行 JSON 用板端同一单调时钟计时，单位为毫秒。控制期间只在内存保留时间，关闭控制端口后输出。HIL 和只读预览不生成这行记录。

| 字段 | 计时范围 |
| --- | --- |
| `to_first_request_ms` | OMO 开始处理本次启动请求到首个策略请求，或标定的首个目标计算。板端独立任务从每次启动或恢复该段任务时算起 |
| `first_request_to_publish_ms` | 首个请求到首次确认发布完成，对应逐帧 CSV 首步的 `first_output_ms`。原生周期写入取发送线程回执的实际完成时刻 |
| `to_first_publish_ms` | 从处理启动请求到首次确认发布，等于上面两段的和，末位可能因舍入略有差异 |
| `launch_to_first_publish_ms` | 从准备启动控制子进程到首次确认发布。这个起点早于运行记录的 `started_at`，网页收到运行状态还会有网络延迟 |
| `armed_to_first_request_ms` | 完成接管到首个请求，包含启用发送端口与首次采样 |

要定位启动慢的环节，先看 `phases_ms`。其中 `prepare` 包含板端验证项目和关闭观察进程，`host` 包含准备启动命令、加载 ROS 环境和启动 Python，`manifest` 是读取并检查设备配置。服务环境能加载所选 ROS 时，运行进程直接启动 Python。`policy`（计算进程启动至策略就绪，标定时省略）和 `ros`（初始化 ROS 端口及发现输入）并行计时，耗时有重叠。两者就绪后才进行 `gc`（主动垃圾回收）和 `handoff`（接管控制权）。

`handoff` **已包含**顶层 `on_start_ms` 数组和 `phases_ms.inspect` 的耗时，失败时还可能包含回滚。数组按项目中 `lifecycle.on_start` 的顺序记录实际执行过的每条命令耗时，只记时长。用它分辨具体哪条命令耗时较长。`inspect` 包含接管后检查 ROS 通信、等待接收端和新鲜反馈。

启动阶段抛出异常时，`failed_phase` 标出失败环节。接管后至首次发布前的异常记为 `first_publish`。未到达的请求或未确认的首发没有相应耗时字段，提前取消时结合 `omo-result` 和运行记录判断。进程未能启动、被强制结束或设备断电时可能没有启动日志。

以上统计不含浏览器点击到板端收到请求、驱动执行与电机响应。逐帧 CSV 仍从首次计算请求计时，反馈到首次发布的耗时取同一行的 `age_ms + first_output_ms`。

### 板端逐帧耗时

真机运行或标定结束后，在板上查看 `~/botlab/runs/<运行编号>.timing.csv`。项目每次请求计算记一行，重复发布同一目标只增加 `writes`。标定每次生成正弦目标记一行。BotLab 日志中的 `omo-timing` 给出文件名、最后请求的步号 `last_step`、最后确认发布的步号 `last_sent` 和发布序号 `last_write`。

多轮冷启动时，固定模型、线程数与回放输入，每组单独执行 `python scripts/first_frame.py --period-ms 20 1.timing.csv 2.timing.csv`，将 20 替换为实际控制周期。脚本分别统计各次首帧与所有后续已发布帧的最近秩分位数，按 `age_ms + first_output_ms` 统计首帧超周期比例。首帧缺失或未发布时拒绝计入。启动总耗时与策略准备耗时另看 `to_first_publish_ms`、`phases_ms.policy`。

`measurement_setup_ms` 只计首帧按反馈选择可用测量项的时间。它和 `inference_ms` 都包含在 `compute_ms` 内，扣除两项后的 `remaining_policy_ms` 仍包含观测填充与调度开销。旧记录只能扣除推理耗时。工具不运行模型或发送指令。

本地策略在组装 PD 指令帧时发生目标角裁剪，`omo-timing` 会增加 `q_des_clips`，按关节名汇总本次运行中发生裁剪的帧数。统计以发送器收到的有效策略回复为准。同一帧重复发布只计一次，未发生裁剪时省略此项。

先看相邻两行。以第 28 步的请求为时间零点，假设其首次确认发布在 11.514 ms，换帧时限为 40 ms，则第 28 步的目标到 51.514 ms 才过期。若第 29 步在 21.302 ms 请求，`previous_left_ms` 为 30.212 ms。未配置 `target_timeout_s` 时，`previous_left_ms` 和 `output_deadline_ms` 均留空。

| 字段 | 读法 |
| --- | --- |
| `request_ms`、`interval_ms`、`late_ms` | 相对首次请求的时间、相邻请求间隔、比计划晚了多久 |
| `age_ms`、`skew_ms` | 本步观测中最早一路的年龄、各路时间差，仅用于诊断 |
| `budget_ms`、`previous_left_ms` | 从请求到首发截止的总时长、请求时上一目标距换帧截止的剩余时间。未启用相应时限或尚无截止时间时留空 |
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

1. **检查预设和输出。** 每个关节都须映射 `position`。正弦标定从[机器人预设](sim2real.md#23-预设中的控制限制)顶层读取工作增益 `kp`、`kd`，可用统一数值或按 `jointNames` 排列的数组。保持增益须满足 `kp > 0` 和 `kd ≥ 0`。预设的 `limits.gains` 可选，填写后即使驱动不接收增益字段也会检查。
2. **确认坐标。** 只读采集时核对标定状态。关节角按 `direction × (传感器角度 − zero_rad)` 计算，发送前反向换算。零点尚未对齐时，原始读数可能超出模型的角度范围。正弦标定不将预设的角度范围直接套到传感器坐标上。请先确认所选关节的完整行程和其余关节的保持位置。设置 `calibration.joints.<关节名>.zero_rad` 时填入关节在模型零位的传感器读数，单位为 rad。修改后重新部署、采集。
3. **确认标定速度边界。** 在 `config/sim2real.yaml` 中为当前 `calibration.device_id` 配置 `calibration.sine_max_velocity`，单位为 rad/s。可填统一正数或覆盖全部关节名的正数映射，保持不动的关节也会检查反馈。标定专用上限只适用于匹配的设备。若预设已有 `limits.velocity`，可以只用该范围。两者都填时取交集，都缺失时仅拒绝正弦标定。启动请求不能覆盖速度边界。
4. **核对动作。** 所选关节目标为 `q₀ + A sin(2πft)`，以接管后的首帧实测位置为中心，其余关节保持各自的首帧位置。全部关节的目标速度和前馈均为零。幅值（rad）、频率（Hz）和时长（秒）均须有限且大于零，频率低于 `io.command_hz` 的一半。峰值速度 `±2πfA` 必须满足标定速度边界和已填写的 `limits.slew`，静止在中心时的峰值力矩 `±kp × A` 必须落在允许的力矩范围内。运行中持续检查各关节的实测速度、力矩和估算的 PD 力矩。
5. **查看结果。** 第一条正弦指令确认发布后，标定曲线从 0 秒开始。到时进入[正常结束流程](#正常结束与故障停机)。曲线比较原始目标、仿真反馈和实测反馈，试验不会自动改写方向、零位或增益。

若接管后首帧失败，请同时查看原始错误和停止结果。`control_output` 为 `not_attempted` 表示尚未尝试发布控制帧，`unconfirmed` 表示已尝试但未确认。ROS 发布成功也只说明板端完成了发布调用，不能据此判断机器人是否停稳。
