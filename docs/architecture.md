# OMO 当前架构

OMO 是运行在电脑或机载板卡上的 BotLab 项目运行时。**同一个项目运行时可以连接网页仿真或真机，单次运行只选一个控制目标。** 项目描述控制逻辑和机型映射，OMO 管理部署、计算和设备通信，BotLab 网页负责交互与显示。

本文描述仓库当前的实现。安装见[两步连接](omo-assistant.md)，配置字段见 [Sim2Real 契约](sim2real.md)，分版本的性能数据和早期设计见[归档](archive/README.md)。

## 先看控制回路在哪里

| 场景 | 谁执行控制器 | 反馈从哪里来 | 谁推进物理或执行动作 |
| --- | --- | --- | --- |
| 普通网页仿真 | 浏览器 | 网页场景 | 浏览器中的 MuJoCo，无需 OMO |
| [网页 HIL](hil.md) | 电脑或板卡上的 OMO 控制子进程 | 网页在同一仿真时刻采集的观测和输入 | 网页等到本拍控制指令才推进 MuJoCo |
| 本机原生仿真 | 本地 Python 运行时 | 本机模型 | 本机 MuJoCo。`botlab run --native` 和 `--headless` 运行项目，`omo sim` 另经关节适配器 |
| [真机调试](real-ros-port.md) | 采集只读。标定由发送进程生成目标，策略由独立进程计算 | 机载 ROS 1 或 ROS 2 接口 | 原厂执行端。网页可做固定基座对照，仿真数据不回填设备反馈 |

电脑和板卡上的 OMO 使用相同的网页 HIL 协议。普通 HIL 不要求原厂消息包或实体机器人。**项目配置的板端启停步骤是独立的动作，HIL 也可能通过这些步骤影响真机。**

## 进程与消息路径

下图展示安装器配置的配对服务。HIL 和真机输出是两条互斥的运行路径。只读采集和标定各有自己的启动方式，见下文。

```mermaid
flowchart TB
    subgraph Browser["BotLab 网页"]
        Page["部署、监控与会话"]
        Physics["网页 MuJoCo"]
        Physics <-->|HIL 状态、指令和回执| Page
    end
    subgraph Board["电脑或板卡上的 OMO"]
        subgraph Service["常驻服务 omo-hil-controller.service"]
            Gateway["控制器网关"]
            Manager["Keeper · 版本、运行、授权、日志"]
            WebSim["通用仿真节点"]
            Gateway <--> Manager
            Gateway <--> WebSim
        end
        Host["HIL 控制子进程 · 项目运行时"]
        Monitor["只读采集子进程"]
        Sender["真机发送子进程 · ROS、标定、停止"]
        Worker["真机策略子进程 · 项目运行时"]
        Manager -.->|启动与监督| Host
        Manager <-->|只读采集| Monitor
        Manager <-->|启动、续租、停止、监控| Sender
        WebSim <-->|通用 ROS 话题或本地通道| Host
        Sender <-->|观测与目标| Worker
    end
    Page <-->|SSH 转发或局域网 / USB 加密直连| Gateway
    Device["真机原厂 ROS 节点"]
    Device -->|反馈| Monitor
    Device <-->|按项目 YAML 映射| Sender
    Manager -.->|HIL 结束时可选的独立阻尼进程| Device
```

### 配对与部署

1. [安装器](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/board_services.py)配置一个用户服务 `omo-hil-controller.service`。SSH 脚本的 `connect` 和板卡上的 `omo start` 都按需启动同一个进程。AI 安装流程使用 `omo start --autostart`，在服务就绪后启用 `omo-hil.target` 和账号的 linger，使服务退出登录后继续运行、开机时自动启动。`omo status` 只读服务状态、自启设置、设备 ID 和地址。`omo token` 显示已有的直连令牌。网关在 `127.0.0.1:50060` 接受 SSH 转发，自动跟踪局域网和 USB 网卡，在私网 IPv4 地址上使用同一端口。SSH 按网页来源临时授权，私网通过独立令牌建立[应用层加密连接](board-channel.md)。
2. [控制器网关](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/serve.py)为两个入口共用一个设备 ID、独占锁和 `~/botlab` 目录。认证后，两种连接可使用相同的部署、仿真和真机功能。网页完成 HIL v2 的 `hello` 和 `pipe.open`（`omo`）后，部署管理与网页 HIL v3 消息复用该连接。
3. [管理器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/manage.py)按 `project_id` 和 `build_id` 管理部署，每个项目只有一个当前版本。部署只保存并选择构建。运行时展开指定版本到临时目录，创建本次子进程，保存实际构建、日志和结果。详见[版本选择](hil.md#选择构建版本)。
4. 项目 Python 在板端服务账号下运行。子进程和环境过滤用于管理运行状态，项目仍拥有该账号的系统权限。请只运行可信项目。网页连接授权、项目启停授权和本次真机动作确认各自独立。

### 网页 HIL

[通用仿真节点](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/web_sim.py)负责连接网页与[控制宿主](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/host.py)。它核对模型维度和时钟，按项目需要接收输入和传感器数据，还原网页发送的增量。它不推进物理，也无需模仿某款机器人的原厂 ROS 节点。

1. 网页在第 n 拍采样。控制进程通过[远端适配器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/remote.py)取得这一拍的观测、参数和用户输入。
2. 控制器返回 `ctrl`、`substepPd` 或两者的组合，连同监控、指标、决策和场景事件交给网页。OMO 不用本地物理引擎重建这一拍，也不额外转换项目输出的力矩。
3. 网页接受指令后先发接收回执，再用普通仿真的步进函数执行该周期的全部物理子步，完成后发回下一拍状态。等待控制输出期间，仿真时间保持不变。暂停和原地重置保留本次进程，重置后使用新代次的首帧。重新运行才创建新进程。

同步步进规定了采样和步进顺序。网络、板端计算、调度和网页物理耗时都会影响实际控制频率。比较数值时还需固定输入、模型和初始状态。部分[交互输入渐变](https://github.com/OpenLegged/botlab-python/blob/main/src/botlab/_runtime/_command_input.py)由 botlab-python 按状态时钟（`now_seconds`）计算，重置输入状态时清空手柄渐变。各项计时的范围见[监控与指标](hil.md#监控与指标)。

### 真机采集、标定与策略运行

- **采集**　进入真机调试模式不会自动订阅。工具发起 `robot.observe` 后，管理器为选定的设备和构建启动[只读采集](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/monitor.py)，通过 `robot.sample` 返回测量。此时不执行项目启停列表，也不发布关节目标。
- **接管**　输出请求绑定当前采集会话、设备和构建。前置检查失败时可以保留采集。进入启动流程后，管理器关闭采集，启动[发送进程](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/live.py)。发送进程执行已授权的启动步骤，核对实际端点和接管后的新反馈。此时失败可能已经改变原厂程序状态，不能假定采集或原厂控制器自动恢复。
- **标定**　发送进程直接生成选中关节的正弦位置目标，其他关节保持接管时的角度。此路径无需启动策略计算子进程。
- **策略**　[ROS 端口](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/ros_port.py)缓存实测反馈，映射后的观测和新目标通过[定长二进制帧](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/step_wire.py)在发送进程与[策略子进程](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/worker.py)之间传递。策略按控制周期计算，发送器按配置的指令频率发布。推理、首发和重复发布的计时范围见[真机输出的时钟与超时](real-ros-port.md#真机输出的时钟与超时)。
- **显示与会话**　策略的决策详情和指标走独立通道。发送进程另用线程处理网页显示，有界队列满时可丢弃普通显示帧。网页不参与逐拍控制，仍需通过 `robot.alive` 维持会话。配对断开或续租超时后进入停止流程。网页在线调试始终要求续租。[独立机载任务](control-plan.md#板端独立任务)由板端进程单独启动和管理。

### 启停与停止结果

项目在 [`lifecycle`](sim2real.md#板端控制权交接) 中声明有序步骤。OMO 按授权的列表执行，不推断原厂控制器之前的运行状态。暂停、原地重置和只读采集不会重新交接控制权。仿真断连不会切换为真机运行。

HIL 由管理器监督启停。若项目要求在 HIL 结束时向真机发阻尼，还需通过真机配置检查。仅在自然结束或网页主动停止、仿真停止已确认、原配对仍有效且宿主未被强制终止时，管理器才启动[独立阻尼进程](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/damping.py)。命令型停止列表和阻尼的执行条件见[项目启停与授权](hil.md#项目启停与授权)。

真机发送进程停止周期发送后按项目的 `lifecycle.on_stop` 交接。阻尼已发布、启停步骤成功和仿真停止回执都不能证明真机已经停稳。具体含义见[正常结束与故障停机](real-ros-port.md#正常结束与故障停机)。

## ROS 1、ROS 2 和本地通道

[服务入口](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/runtime.py)按[板端环境](real-ros-port.md#选择-ros-版本)选择通信后端。使用 ROS 时，HIL 与真机共用 [RosEndpoints](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/endpoints.py) 管理订阅和发布。

真机运行时，控制器和 RL 策略只处理统一的观测和目标。发送进程通过 [RosPort](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/ros_port.py) 执行两条路径共用的标定、控制权检查和指令发布。下图的两个后端按环境二选一。

```mermaid
flowchart TB
    Page["BotLab 网页"] <-->|部署、启停、监控| Runtime["OMO Runtime"]
    Runtime --> Policy["控制器 / RL 策略"]
    Policy <-->|观测与目标| Port["统一硬件接口 RosPort"]
    Port <-->|ROS 2| ROS2["原生 rcl 或 rclpy"]
    Port <-->|ROS 1| ROS1["roscpp 或 rospy"]
    ROS2 <--> Driver2["ROS 2 设备驱动"]
    ROS1 <--> Driver1["ROS 1 设备驱动"]
```

| 条件 | 实际路径 |
| --- | --- |
| `omo serve --device ID` 且有可用 ROS 1 或 ROS 2 | [RosSimulation](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/managed.py) 为每次 HIL 运行分配 `/omo/sim/run_<随机值>`（默认前缀）。服务内的 `omo_web_sim` 节点与独立宿主的 `omo_host` 节点通过[七个通用话题](hil.md#统一状态与指令)在本机通信 |
| 配对环境没有 ROS | [LocalSimulation](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/local.py) 为本次 HIL 创建私有套接字对，以二进制传递完整样本和指令。网页协议保持相同，真机仍需 ROS |
| 独立 `omo serve` 不带设备 ID | 提供本地管道。`omo ros serve` 显式要求 ROS 1 或 ROS 2。自管入口见[进阶使用环境](install-release.md#进阶使用环境) |
| 配对 HIL 和真机使用 ROS 1 | 优先加载 `omo._ros1_native`，通过 `roscpp` 收发 TCPROS 话题。缺少扩展时使用 `rospy`。服务调用始终使用 `rospy`。需要已有的 ROS Master，配对 HIL 使用本机回环地址 |
| 配对 HIL 和真机使用 ROS 2 | 优先加载 `omo._ros_native`，通过 `rcl` 收发话题。缺少扩展时使用 `rclpy`。服务发现与调用始终使用 `rclpy` |
| 独立运行 `omo ros sim`、`omo ros host` 或 `omo ros relay` | ROS 1 使用 `rospy`，ROS 2 使用 `rclpy` |
| 已配置的 ROS 或已安装的原生扩展加载失败 | 报告环境错误，保留原始故障信息 |

仿真话题使用 OMO 定义的通用消息内容，ROS 本机通信限制仅作用于仿真。真机和停止阻尼沿用设备 ROS 环境，通过机型清单匹配节点、类型、字段、单位和关节顺序。[队列与 QoS](real-ros-port.md#ros-1-的类型和队列)按所选后端处理。支持的接口可直接用 YAML 适配，无需新增机型专用节点。新的传动语义或控制模式需要先扩展通用后端。

## 通用执行内核

[CompiledProject](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/botlab_project.py) 加载项目模型并解析布局。OMO 与 BotLab 原生运行时复用 [`compute_control`](https://github.com/OpenLegged/botlab-python/blob/main/src/botlab/_runtime/_host_runtime.py)。网页 HIL 支持控制图和只依赖观测快照的 `Controller.step`。真机和 `omo sim` 需要能静态解析的关节输出。网页可执行的项目仍需核对[关节后端要求](hil.md#网页-hil-与离线仿真)。

Python 负责项目加载、依赖排序、会话与资源管理。所有 OMO 安装都需要 [C++17 计算内核](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/module.cpp) `omo._native`，包括无 ROS 的本机仿真。内核缺失或加载失败时，运行时会报错。[ROS 1 收发扩展](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/ros1.cpp)和 [ROS 2 收发扩展](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/ros.cpp) `omo._ros_native` 仍为可选组件。两者都在使用它们的进程内加载，运行时无需编译。核对方法见[执行内核](install-release.md#执行内核)。

- **真机消息映射**　ROS 1 从 `genpy` 生成的消息类[动态读取字段布局](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/ros1_fields.py)，ROS 2 通过[类型内省](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/ros_fields.hpp)取得字段描述。两者使用同一套 YAML 映射规则。[关节反馈](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/joint_state.cpp)按项目顺序还原单位、方向和零偏。[指令组装](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/joints.cpp)按设备顺序写入逐关节记录或并列数组。
- **真机周期发送**　两个原生扩展共用 C++ [反馈缓存](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/ros_feedback.hpp)、[周期调度](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/ros_stream.hpp)和[首发确认](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/real/stream.py)。只读采集、关节标定和策略运行共用接收端，按物理话题独立计时。采集不创建指令发布者。标定和策略把校验过的目标交给发送线程，按板端单调时钟调度并更新映射的序号和时间戳。需要逐次重算限矩的异步策略仍由 Python 调度。ROS 1 在后台核对 Master 的注册信息，检测有时间窗口，详见[真机输出的时钟与超时](real-ros-port.md#真机输出的时钟与超时)。
- **控制图**　[算子描述](https://github.com/OpenLegged/botlab-python/blob/main/src/botlab/_runtime/_plan_description.py)标识内置处理器、参数和运行前提。[C++ 执行计划](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/graph.cpp)在图编译时一次性解析指令、连线和输入输出槽位。每个控制周期调用一次计划，直接执行可识别的静态算子。模型节点沿用原处理器、ONNX Runtime 会话、控制分频和推理统计。
- **观测**　项目准备阶段解析[观测绑定](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/_prepared.py)和静态变换。常用浮动基座观测、关节量和上一拍动作由 [C++ 批量填充](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/observations.cpp)，整组完成后才交换输出。每个观测有两个备用数组，有外部引用的快照不会被覆盖。遇到独立传感器样本、动态回调、配置改变或没有空闲数组时，沿用逐项读取逻辑。网页传来的传感器样本始终优先。
- **数值算子**　[原生算子](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/math.cpp)直接读写连续数组，处理仿射变换、向量算术、拼接和项目已有的位置 PD 节点。计算图可直接执行标量仿射与连续列的最近帧采样。遇到特殊数值、别名、非常规布局或追踪请求，保留原处理器的语义和诊断。网页仍负责按子步执行项目输出。
- **网页通信**　[传输处理](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/wire.cpp)直接读取单个完整的网页状态或回执帧。分片、粘包、额外字段和特殊转义交给通用解码器。[数值列处理](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/native/columns.cpp)一次校验位置 PD 的五列数值和三列索引，无法确认有效时使用原校验器给出具体原因。两条路径都经过同一套会话、序号、时钟和输出校验。

网页显示的通信与调度耗时是估算值，包含网络、编解码、板内传输和调度。单独测量编解码无法反映整个环节的耗时。

### 执行计划的边界

- 观测输出是按帧提供的数组。读取方可以保留快照，若需要原地改变数组尺寸，应先复制。执行器持有备用数组的引用，弱引用的存活时间也可能比单帧更长。
- 编译结果保留处理器和参数的引用，每次执行取实际槽位和当前数组视图。历史、动作与 PD 目标仍属于各自的处理器，重置、动态回调和后续步骤共享同一份状态。计划参与 Python 循环引用回收。
- 替换处理器方法、改变受检查的配置、遇到未覆盖的算子或不支持的数组布局时，仅该节点调用当前的 `compute`，随后从下一条指令继续。已完成的历史更新、推理和回调不会重放。要求逐节点追踪时，整帧调用原处理器并记录输入输出。这些逐项处理和追踪功能仍需安装计算内核。
- 自定义行为应使用项目回调或替换方法对象。原地改写内置函数的 `__code__` 会保留对象身份，执行计划无法识别这种热补丁。
- 开发时可在成功步进后查看 `executor._plan.stats`。其中 `steps` 是编译节点数，`native` 是本拍由 C++ 处理的节点数，含已由观测层填好的输入槽位。`model` 统计交给现有模型处理器的节点次数，真实推理调用数另由项目记录。`fallback` 统计其余调用原处理器的节点。三个计数相加等于 `steps`，只保留最近成功的一拍。

### 板端调度

在异构 Linux 板卡上，`omo serve` 读取当前允许使用的 CPU 和内核公布的 `cpu_capacity`。若至少两个核心的容量达到可用峰值的 75%，且另有更慢的核心，启动线程和它创建的本地 HIL 线程、子进程优先使用这组核心。启动线程退出服务时恢复原集合。无法读取拓扑或设置亲和性时沿用系统调度。其他进程、调频策略和调度优先级均保持原值。

## 项目配置和发行边界

| 文件 | 负责的内容 |
| --- | --- |
| [`config/runtime.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/runtime.yaml) | 项目、控制频率和物理频率。项目可读取起始过渡等选项，OMO 的 `CompiledProject` 还可执行 `gravity_guard` |
| [`*.preset.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/arm.preset.yaml) | 关节名称、顺序、默认姿态、增益、动作缩放、位置范围和转速限矩曲线 |
| [`config/sim2real.yaml`](https://github.com/OpenLegged/onboard-magic-os/blob/main/examples/arm/config/sim2real.yaml) | 项目启停步骤、原厂 ROS 接口、映射、设备限制与单机标定。通过 `robot.preset` 显式复用预设 |

配置的校验顺序和兼容范围以 [Sim2Real](sim2real.md) 为准。设备连接地址和内部凭据由部署环境管理。

`onboard-magic-os` 只提供 `src/omo`。`botlab` 包（SDK、原生运行时、HIL Agent 与 Gateway）由 [botlab-python](https://github.com/OpenLegged/botlab-python) 提供，OMO 在 `pyproject.toml` 和 `src/omo/_pin.py` 中固定其 Git 提交，并由 `omo._pin.verify()` 核对安装版本与打包源码摘要。升级步骤见[安装与发行](install-release.md#升级-botlab-python-版本)，开发约定见 [SDK 开发说明](sdk-cli.md#development)。旧版 [model-service](archive/model-service.md) 只把模型推理放到设备，验收完整控制器时请使用[网页 HIL](hil.md)。
控制计划的 SDK 版本与运行时依赖分别记录，详见[控制计划](control-plan.md)。
