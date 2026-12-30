# BotLab 网页 HIL

网页 HIL 把完整控制器交给 OMO。**板卡运行项目 Python、控制图与模型推理，BotLab 网页负责场景、物理步进和显示。** 网页等到本周期的控制输出才推进仿真。网络或板卡变慢时，完成同一个动作需要更长的实际时间。

首次使用请看[两步安装指南](omo-assistant.md)或 [English guide](omo-assistant.en.md)。开发者可直接查看[连接与授权](#browser-access-over-ssh)、[部署协议](#项目身份与部署协议)和[同步步进](#时钟与调度)。

## 选择运行方式

| 要验证的内容 | 控制器 | 物理与反馈 |
| --- | --- | --- |
| 普通网页仿真 | BotLab 网页，无需安装 OMO | 网页 MuJoCo |
| 在电脑上验证 OMO 网页 HIL | 同一台电脑上的 OMO 配对服务 | 网页 MuJoCo |
| 在板卡上运行网页 HIL | 开发板上的 OMO 配对服务 | 网页 MuJoCo |
| [离线仿真](#网页-hil-与离线仿真) | 本机 `omo sim` | 本机 MuJoCo 关节适配器 |
| [真机调试](real-ros-port.md) | 机载 OMO | 按项目 YAML 读取设备反馈，授权输出时驱动真机 |

普通 HIL 无需实体机器人、原厂 ROS 消息包或机型清单。电脑上验证配对流程时，也需要为浏览器来源建立有效授权。单独运行 `omo serve` 只提供本地管道。各入口依赖和安装方式见[安装与运行环境](install-release.md)。

**HIL 可能使真机运动。** 仿真策略的控制指令只发给网页。项目如果在 `config/sim2real.yaml` 中另行声明了启停命令或停止阻尼，板端还会操作实际设备。运行前请检查[项目启停与授权](#项目启停与授权)。

## 连接、部署和运行

1. 在 BotLab 的编辑或演示模式打开「硬件 → 添加设备 → 安装引导」。使用支持 HIL v2 握手、`omo` 管道和网页 HIL v3 的前端。展开默认收起的「手动安装」，首次安装或升级时在电脑终端运行第 1 条命令。电脑准备安装包和依赖，板卡通过 SSH 离线安装。首次安装后服务保持停止。
2. 默认使用[局域网或 USB 直连](#局域网和-usb-直连)。若使用仍支持 SSH 隧道的旧版客户端，可按[兼容说明](omo-assistant.md#备用方式ssh-隧道)手动转发。回到「添加设备」，核对设备 ID 和 WS 地址，保存后按需点「连接」。两种连接都可能触发浏览器权限提示。直连时请允许 BotLab 访问本地网络，使用隧道时请允许访问本机回环地址（`127.0.0.1`）。连接后可查看已部署的项目和最近一次运行记录。
3. 打开可信项目并点「运行」或「实时仿真」。网页编译、部署并确认实际构建，场景就绪后启动板端控制器。控制器按项目的控制周期持续运行，直到用户停止、项目完成、通信超时或故障。首个物理步完成后按钮变为「暂停」。
4. 在「监控」和「指标」中查看项目数据、决策状态和[耗时](#监控与指标)。需要结束运行时点「停止」，等设备返回结果再切换版本或断开设备。用 Ctrl+C 结束 SSH 转发会撤销本次网页授权，不会主动停止常驻服务。

### 局域网和 USB 直连

安装器配置的 OMO 服务同时支持 SSH 和直连。两种连接共用 `~/botlab`、项目授权、设备锁和控制权限。**同一时刻只能有一个控制连接。** 切换前先停止任务，等设备确认后断开原连接。重连后重新采集并确认本次真机动作。

在板卡终端执行以下命令，启动或复用服务并查看设备 ID 和候选地址。首次配置成功后，退出 SSH 或重启板卡都无需再手动启动 OMO。已有连接信息且服务正在运行时，可直接连接。

```bash
omo start --autostart
```

`--autostart` 启用该账号的 linger 和 OMO 自启。确认输出中有 `Boot autostart: yes`。若权限不足，见[常见问题](omo-assistant.md#4-常见问题)。只想启动服务并保留现有设置时，运行 `omo start`。用 `omo status` 只读查看状态、自启设置、设备 ID 和地址。启动和查询状态都不显示令牌。终端找不到 `omo` 时，请改用 `~/.local/bin/omo`。

- 运行 `omo token` 查看设备 ID 和当前的直连令牌，不启动服务。首次安装不带 `--token` 时令牌是默认值 `botworld`；要用自己的令牌，安装时加 `--token`，见[安装与发行](install-release.md)。`botworld` 是公开的默认值，板卡所在网络里有其他人时应设自己的令牌。
- 在新版 BotLab「添加设备」填入设备 ID、电脑能访问的板卡地址（如 `ws://192.168.1.20:50060`）和直连令牌。新设备已预填 `botworld`，若板卡使用其他令牌请替换。无需 Linux 密码或 SSH 隧道。网页只在内存中保留令牌，刷新后需重填自定义令牌。
- 服务自动跟踪活动网卡的私有和链路本地 IPv4 地址（`10.0.0.0/8`、`172.16.0.0/12`、`192.168.0.0/16` 和 `169.254.0.0/16`）。接入 USB 网络后无需重启。候选地址只代表网卡现有地址，实际连接还取决于端口、路由、防火墙和浏览器的本地网络权限。
- 新版[直连协议](board-channel.md)用 `ws://` 承载应用层认证和加密的消息，不使用 WSS，不在网络上传输令牌。能使用令牌的客户端可部署并执行代码。仅在可信网络和新版 BotLab 中使用。不要将令牌填入旧版客户端、聊天或日志。

### 选择构建版本

| 操作 | 板卡执行的动作 |
| --- | --- |
| 已部署项目 → 部署当前项目 | 部署本次编译的工作区构建并选为当前版本，等待启动 |
| 已部署项目 → 选择历史版本 | 更换该项目的当前构建，网页场景保持原样 |
| 运行 | 工作区有变化或构建尚未部署时，使用本次工作区构建。工作区未改且该构建已部署时，沿用所选的当前版本 |
| 删除版本 | 确认后删除板端指定构建。删除当前版本会选中剩余的最新版本，删除最后一个版本会清理该项目的部署记录。本地工作区保留 |

运行历史控制器前，核对当前网页场景、模型、控制周期和所选构建是否匹配。编译失败时，网页不会部署或启动。运行记录中的 `build_id` 标识实际启动的版本。

### 项目启停与授权

SSH 临时授权或直连令牌让网页连接设备。带启停动作的项目还需要在 BotLab 中确认设备、构建、命令和参数。首次使用或授权范围变更时，核对后点「保存授权」，再手动启动。保存授权不会启动项目，授权保留在板卡上。只运行可信项目，控制器子进程沿用服务账号的系统权限。详见[板端控制权交接](sim2real.md#板端控制权交接)。

- 未配置启停动作时，常规 HIL 直接运行仿真。只配置命令时，管理服务在控制器启动前依次执行 `on_start`，全部成功后才启动宿主。启动中途失败时不自动回滚。启动列表完成后，即使宿主启动失败或异常退出，也会执行命令型停止列表。
- 若 `on_stop` 首项为 `action: damping`，启动前还要检查真机接口和权限。只有自然结束或网页主动停止、仿真已确认停止且配对连接仍有效时，板端才会向真机发送阻尼。停止步骤失败后不继续执行后续命令。发布成功不能证明设备已经停机。
- 进入「真机调试」后，数据采集只订阅反馈。真机标定和项目输出另有设备、会话及本次动作确认。具体规则见[机型配置](sim2real.md)和[调试任务生命周期](real-ros-port.md#调试任务生命周期)。

### 暂停、重置与停止

- **暂停**保留控制进程和仿真状态。网页可保留一条待执行指令，持续发送匹配的暂停心跳。「继续」只执行这条指令一次。暂停期间修改工作区后重新点「运行」，网页会结束旧会话再编译和部署。
- **原地重置**保留进程、项目构建和本次 ROS 命名空间。宿主重置控制器历史，与网页重新同步场景代次和起始状态。暂停和原地重置均不重复项目的启停步骤。
- **停止**等待仿真停止回执和项目停止步骤。在网页中主动断开设备时，也会先请求停止。断网、进程被强行终止或设备掉电可能打断确认流程。重新连接后先查看运行记录，不会自动重放启动请求。

### 故障排查

| 现象 | 检查位置 |
| --- | --- |
| SSH 提示授权结束 | 核对隧道终端是否仍在运行，以及网页来源和设备 ID。服务重启或来源改变后，从当前网页重新执行 SSH 命令 |
| 浏览器阻止连接 | 打开 BotLab 的网站设置，检查本地网络或本机访问权限，然后重试。浏览器可能分别管理私网地址和回环地址的权限，切换隧道不会自动授予权限 |
| 直连失败 | 运行 `omo status` 核对服务状态、设备 ID 和地址，用 `omo token` 核对令牌。若电脑无法访问板卡的私网端口 `50060`，但 SSH 允许端口转发，可选「使用 SSH 隧道连接」 |
| 提示设备忙 | 一个设备同一时刻只接受一个控制连接。核对其他标签页或客户端是否通过 SSH 或直连占用设备 |
| 运行中连接断开，重连后运行记录为 crashed/killed | 控制器进程带着网页连接异常退出（被强杀、段错误），无法安全续读记录计数，服务关闭了链路。查看该次运行的 `<编号>.log`；正常停止不会断链 |
| 设备面板提示要升级 OMO，不能运行 | 板端 OMO 仍在网关里中转每一拍。在设备面板经同一条连接上传升级包，重启服务后重连 |
| 连上后只有模型推理入口 | 核对网页和板端版本，确认 HIL v2 握手后的设备声明包含 `pipes: ["omo"]`。当前发行包只提供完整控制器 |
| 部署成功但无法开始 | 核对所选构建、网页场景、协议版本、时钟和必需的观测通道。若弹出启停授权窗口，先核对步骤再确认 |
| 停止未确认或启停步骤失败 | 保留控制台中的运行编号，查看[回执与会话](#远端回执与会话)。涉及真机时，先确认现场状态和已完成的步骤，避免直接重试 |

板端默认在 `~/botlab/runs/` 下保留最近 20 次运行的 `<编号>.json`、`<编号>.log` 和对应的[逐帧耗时文件](#hil-板端日志)。运行记录包含项目、构建、版本、依赖信息、命名空间、退出原因和停止结果。设备详情中的「读取真机检查记录」仅在服务配置了 `--inspection` 时读取预先生成的摘要。实时数据需在真机调试工具箱中启动采集。

### 项目助手的只读接口检查

已配对的网页可在 `status.capabilities.robot_probe` 为 `1` 时，通过当前 OMO 管道发送 `robot.probe`。管理帧只接受 `id`、`op` 和 `query`。例如 `{"id":7,"op":"robot.probe","query":{"action":"graph","filter":"joint"}}`。成功时 `probe` 包含操作名、板端时间 `captured_at`（Unix 秒）、`output_enabled: false` 和相应结果。旧版服务没有该能力时，网页不得把历史记录当作现场图。

查询限于设备空闲时，控制器运行、采集、升级或另一项准备工作进行中会拒绝。每次请求都在独立进程中执行，使用设备的 ROS 环境，超时 12 秒。请求和结果分别限制为 256 KiB 和 48 KiB。查询不接收命令行、工作目录、任意文件或连接参数，不执行项目代码或启停步骤。操作与各项限制见 [Sim2Real 只读发现](sim2real.md#22-只读发现采样与回放)。

## 板端模型推理

连接后，BotLab 在「硬件」列表的设备地址下方显示「ROS 1」「ROS 2」或「未识别到 ROS」。管理请求 `status` 的 `ros_version` 返回当前服务加载的 ROS 主版本（`1` 或 `2`），使用本地进程通道时返回 `null`。`ros` 仍表示发行版名称，例如 `noetic` 或 `humble`。标签只反映 OMO 当前使用的环境。

无 ROS 时，OMO 通过本地进程通道接收网页观测。有 ROS 1 或 ROS 2 时，OMO 通过 ROS 话题交换同样的观测与动作。两种情况下，项目、控制图、模型推理和动作计算都在控制器中执行。网页只需启动一次 HIL。

OMO 优先识别 Rockchip NPU、RDK BPU 和辉羲 R1 RPU，未匹配时再检测 NVIDIA Jetson 或独显。准备阶段[逐个模型对照 CPU 输出并比较推理耗时](acceleration.md)。NVIDIA 设备会分别测试可用的 CUDA 和 TensorRT。没有通过验证且快于 CPU 的后端时，模型使用 ONNX Runtime CPU。

服务默认绑在小核上，控制器默认优先大核，运行日志以一行 `omo-affinity` 写明实际放置，见[板端控制器选核](sim2real.md#板端控制器选核)。要为单个项目的控制器固定选核，可在 `config/sim2real.yaml` 中设置 [`inference.cpu_affinity`](sim2real.md#板端控制器选核)。可在启动服务前设置以下环境变量。

| 变量 | 含义 |
| --- | --- |
| `OMO_ORT_PROVIDER` | 默认 `auto`，使用已验证的加速选择。也可指定本机 ONNX Runtime 已安装的提供程序名（如 `CPUExecutionProvider`）关闭自动选择。显式指定的提供程序不可用或初始化失败时会报错。 |
| `OMO_ORT_THREADS` | 单算子并行线程数，整数 1 到 64。板端 HIL 和真机策略优先采用此值，其次读取项目的 [`inference.ort_threads`](sim2real.md#板端推理线程数)，两者均未设置时使用 1。 |

OMO 每次启动控制器时重新确定线程数，切换项目不会沿用上一个项目的设置。查看 `~/botlab/runs/<编号>.json` 中的 `runtime.inference.intra_op_threads` 可核对本次配置。模型加载时，同编号日志中的 `omo-inference` 记录会话实际注册的提供程序及线程设置。提供程序列表不能说明每个算子都在同一硬件上执行。模型调用次数和推理耗时沿用控制器遥测。

## 监控与指标

控制帧附带的 `telemetry` 提供项目指标、控制输入回读、决策状态及板端耗时。网页按完成的控制周期和物理子步统计实际频率，实时倍率为仿真时间增量除以实际经过时间。主动限速计入实际频率和实时倍率，闭环耗时排除这段等待。首帧没有上一条指令的回执，闭环和通信估算也要等下一帧才能提供。网页定期刷新指标。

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

`overheadMs` 包含浏览器、连接传输和板内调度等耗时。要定位瓶颈，可先对照同一项目的 `computeMs` 与 `loopMs`，再用电脑本机与板端运行作对照。网页 HIL 的通信估算无法单独量出真机 ROS 延迟。[历史验证记录](archive/validation-history.md)列出了不同版本、项目和测试环境下的结果。

### HIL 板端日志

本地进程和 ROS 通道都会自动记录网页 HIL。用 BotLab 显示的运行编号替换下面的 `42`，在板上查看。若服务配置了其他存储目录，请改用该目录下的 `runs/`。

```sh
cd ~/botlab/runs
tail -f 42.log                 # 运行中查看 omo-hil，按 Ctrl+C 退出查看
grep '^omo-timing: ' 42.log    # 结束后查看汇总
head 42.timing.csv             # 查看逐帧记录
```

运行时约每 5 秒输出一条 `omo-hil`，统计最近 256 拍中已结束的记录。`steps` 是自启动以来转发的控制指令总数。若进度停止，先看 `waiting_command_ms`（从收到状态到现在仍未发出下一条指令的时间）。已有指令在途时，`pending` 给出已等待的毫秒数、是否暂停，以及是否收到本拍回执（`receipt`）和下一状态（`state`）。

控制器退出并完成交还后，板端将最近 8192 拍写到 `<编号>.timing.csv`，在日志的 `omo-timing` 和运行记录的 `hil_timing` 中给出相同汇总。`saved` 和 `dropped` 分别表示保存及被覆盖的行数。未转发过控制指令时不生成 CSV。写入失败时查看 `save_error`。服务进程意外终止时，尚在内存中的逐帧记录会丢失。

经配对服务以[页面直连](page-link.md)运行时，转发控制指令的是控制器进程里的仿真端点，记录随之在控制器进程内产生：服务进程约每 5 秒向它取一次快照写 `omo-hil`，运行结束后记录随页面链路一起交回服务进程，再由服务进程写文件。控制器进程在交回前异常退出时，这次运行的逐帧记录随之丢失。

网页实时模式下一行对应一条算出的控制指令：每 5 ms 重发的同一目标不另记一行，`receipt_ms` 只取这条指令首次发出那一帧的回执，`state_wait_ms` 算到它发出之后到达的第一份状态。控制器只按约 10 Hz 给网页附 `telemetry`；直连时控制器与端点同在一个进程，板端记录的 `compute_ms`、`inference_ms`、`calls` 仍每拍都有，经 JSON/ROS 通道时这三列只在附了 `telemetry` 的拍上有值。

| CSV 字段 | 含义 |
| --- | --- |
| `step`、`generation`、`sequence` | 运行内连续编号、场景代次和该代指令序号。复位后 `step` 继续累加，停止指令和心跳不另记一行 |
| `sim_s`、`dispatch_ms`、`target_ms` | 输入状态的仿真时间（秒）、距首条控制指令的板端发送时间、目标周期 |
| `state_to_command_ms`、`compute_ms` | 从板端收到输入状态到向网页转发指令的时间，以及其中控制器计算指令的耗时。计算包含全部推理，复位时可能跨场景代次 |
| `calls`、`inference_ms` | 本拍模型调用次数和最后一次推理耗时。汇总推理分布仅统计有调用的拍 |
| `receipt_ms`、`state_wait_ms` | 从板端转发本拍指令到收到匹配回执、收到下一状态的耗时。两者可能重叠，不能相加 |
| `period_ms` | 板端相邻有效状态的间隔，含网页步进、主动限速及通信。与网页排除主动限速的 `loopMs` 口径不同 |
| `status`、`paused` | 回执通过且状态推进才记为 `completed`。暂停、复位、拒绝、停止和故障可据此定位。无法测得的耗时留空 |

耗时汇总提供中位数、P99 和最大值，排除暂停及未完成的拍。`compute_overruns` 统计计算超过目标周期的拍数。`actual_hz` 和 `realtime_factor` 用可测的 `period_ms` 总和计算，分别反映板端观测到的控制频率与实时倍率。若 `compute_ms` 很小而 `state_wait_ms` 较长，可结合网页 `loopMs` 和限速设置继续排查。

## 开发协议

### Browser access over SSH

[板卡连接脚本](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/board_services.py)和[配对网关](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/hil/gateway.py)使用两条各有用途的连接。

1. 兼容旧版客户端的 SSH 命令将本机 `127.0.0.1:50060` 转发到板卡回环端口，并在板上运行 `board_services.py connect --autostart --origin <网页来源>`：启动服务，按 `omo start --autostart` 的做法启用常驻和开机自启，核实通过后才授权网页；自启配不好时命令以非零退出，不授权。不带 `--autostart` 时只启动服务并授权，不改自启设置。脚本用板端内部凭据连接 `/session/<device>`，发送一个精确的网页来源，收到 `ready` 后保持该连接。来源由协议、主机和非默认端口组成，只接受 HTTPS 或回环 HTTP，不能含路径、查询或片段。
2. 网页连接 `/device/<device>`，网关按设备和浏览器的 `Origin` 检查当前授权。首帧为二进制 HIL `hello`。网页发现 `omo` 后发送 `{"op":"pipe.open","name":"omo"}`。成功后，部署管理和仿真复用这条连接。浏览器无需板端凭据。此次授权仅适用于指定设备和来源。浏览器对本机回环地址的访问权限由用户在网站设置中单独管理。

同一来源刷新后可重连。某设备和来源的最后一个授权会话结束时，网关撤销该授权并关闭依赖它的连接。仅有 SSH 端口转发无法授权网页。授权覆盖同源网页，同机原生进程可以伪造 `Origin`，请使用可信的电脑、板卡和网站。

### Browser access over LAN or USB

托管服务的私网端口只开放 `/device/<device>`。新版网页与板卡交换随机数，使用令牌、设备 ID 和网页来源派生会话密钥。HIL v2 `hello`、`pipe.open` 和后续消息均受应用层加密和认证保护。仅在验证首帧后才尝试获取与 SSH 共用的设备锁。详见[直连协议](board-channel.md)。

私网端口拒绝 SSH 的 `/session`、明文 `gateway-auth` 文本帧和 `Authorization: Bearer` 请求。两种入口认证完成后，网关仅声明 `execution_kind=controller`、`backend=omo` 和 `pipes=["omo"]` 这条运行路径，拒绝独立的模型上传、会话启动和推理请求。

### 项目身份与部署协议

- [版本库](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/hil/store.py)（基于 botlab-python 的 `botlab.hil.artifacts`）按 `project_id` 归组。保留项目的 `botlab.identity.json`。配套网页优先采用 `botlab.yaml` 中显式声明的 ID，内置示例可另有稳定的 `deploymentId`。部署 ID 由 1 至 80 个英文字母、数字、下划线或连字符组成。
- 清单声明 `execution_kind=controller`、`backend=omo`。`build_id` 是对去除自身字段后的规范化清单计算的 SHA-256，覆盖 `project_digest` 和资源摘要。控制器构建带一个项目归档，归档 SHA-256 用于对象校验和去重。归档和独立资源合计最多 4096 个文件，根目录须有 `main.py` 和 `controller.py`。
- [管理服务](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/manage.py)处理 `projects.stage`。缺少的对象通过 `blob.put` 分块上传，再用 `projects.commit` 提交，取消使用 `projects.cancel`。`status` 的 `capabilities.gzipUpload` 为 1 时，分块可带 `encoding: "gzip"`：`data` 是一个原始分块单独压成的一个 gzip member 的 base64，`sha256`、`size`、`chunk` 和上传进度仍指原始字节；板端只接受完整且唯一的 member，解出的分块须非空且不超过分块上限，尾随数据、损坏数据或其他 `encoding` 一律拒绝。不带 `encoding` 时与原先相同。`system.put`（OMO 升级包）不压缩。升级包的格式与体积见[升级与回退](install-release.md#由板卡安装器管理的服务)：`status` 的 `capabilities.upgrade` 除 `machine`、`python`、`libc` 外，在板卡能带上推理库时如实声明 `accelerator`（目前只有 Rockchip NPU 的 `rknn`），网页据此给打包命令加 `--accelerator`；只认格式 1 的旧版 OMO 对带推理库的格式 2 明确报错。无论已部署还是新上传，网页都通过 `projects.load` 确认所选版本，以设备返回的 `current_build_id` 为准。每个项目只有一个当前版本。
- 网页 HIL 以 `project_id` 和 `build_id` 发出 `start`，省略 `seconds`。服务核验清单和归档，按下述规则准备控制器，结束后清理本轮的私有目录。命令行可用 `--seconds` 做定长对照。真实设备输出另走绑定设备与采集会话的启动请求。

### 启动与复用

配对服务收到 `projects.load` 后，可以在后台为选中的静态 `control-plan.json` 准备一个独立计算进程。它加载依赖、控制图、MuJoCo 模型和推理会话。预热不执行项目 Python、生命周期命令或策略步进，也不接收页面连接和设备通道。仅含 Python 源码的工程仍按次启动。首次编译控制循环和首次转换新模型仍可能耗时。

- 启动时会重新核对构建清单、归档 SHA-256 和目标能力。服务在内存中保留最近四个构建的文件位置及已通过的目标校验。HIL 和真机分别校验。命中预热时，服务按归档索引提取本轮配置。配置含 `io` 时，还会提取机器人声明、运行设置、关联预设、模型及其引用的文件，供本轮重新校验。预热进程继续持有策略和动作数据。
- 日志中的 `omo-standby: ready compute process` 后面是计算进程号。同一进程可以执行多轮，运行 ID、会话、键盘输入、控制历史和计时记录均独立。正常结束后，进程保留编译好的模型，复制模型并重新建立物理状态、控制图和推理会话，准备下一轮。空闲时会多占用一份计算进程及模型的内存。
- 切换构建、移除项目、计算进程出错、工作目录或加速产物变化时，旧进程不能用于下一轮。准备失败可在交接前回到普通启动流程。已交接的运行失败时不自动重试。没有描述符传递能力的平台继续使用原有路径。
- 真机每次都新建发送进程，重新检查运行授权、设备状态、反馈时效和控制权。预热只复用策略计算进程。标定和只读采集保持独立。真机启动不会为了尚未完成的模型转换而等待。

### 统一状态与指令

板卡安装器配置的 `omo-hil-controller.service` 运行 `omo serve --device ID --direct-token-file 文件路径`。[服务进程](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/serve.py)包含网关和部署管理。每次 HIL 项目启动时，服务把网页连接的 socket 交给独立的控制器进程。运行期间网页的每一帧都由控制器进程直接读写，服务只中转设备管理帧（[页面链路与控制器进程](page-link.md)）。网页与 OMO 间使用网页 HIL 协议 v3，离线关节后端使用 v2。网关初始握手使用 HIL v2，打开管道后由仿真端点核对 v3。

- 配对服务按[板端环境](real-ros-port.md#选择-ros-版本)选择 ROS 1 或 ROS 2 加载，但网页 HIL 不经过 ROS：控制子进程与网页直接收发，服务与控制器之间是私有套接字对。`RosSimulation` 与 `omo ros host --managed` 仍是 ROS 话题上的通用仿真节点实现，供独立 `omo ros serve` 之外的链路使用。
- 仿真与真机共用 [RosEndpoints](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/endpoints.py)，话题收发优先加载对应的 [C++ 扩展](install-release.md#执行内核)。ROS 1 使用 `omo._ros1_native`，缺少时使用 `rospy`。ROS 2 使用 `omo._ros_native`，缺少时使用 `rclpy`。已有扩展加载失败时报告错误。独立运行 `omo ros sim`、`omo ros host` 或 `omo ros relay` 时仍使用各自的 Python 后端。
- [未配置 ROS 的环境](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/runtime.py)使用[本地进程通道](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/local.py)，通过私有套接字对传输数据。已配置的 ROS 环境无法加载或存在多个无法区分的安装时，服务报错。显式运行 `omo ros serve` 必须有 ROS 1 或 ROS 2。

两种配对 ROS 路径的[七个仿真话题](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/ros/bus.py)均使用 `std_msgs/String` 和深度 1。真机话题和字段另从项目 YAML 读取。`info` 和 `state` 保留最新值，其他话题首次发布前等待接收方。ROS 1 使用 TCPROS 和 `latch`，ROS 2 使用可靠传输和对应的持久性设置。前五个话题承载 [JSON 消息](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/transport.py)，最后两个只在板内用于原地重置。

| 话题 | 方向 | 用途 |
| --- | --- | --- |
| `info` | 仿真节点 → 宿主 | 模型维度、时钟、目标和协议 |
| `state` | 仿真节点 → 宿主 | 代次、会话、步号、模拟时间、`qpos`、`qvel` 和项目订阅的观测与输入 |
| `command` | 宿主 → 仿真节点 | 绑定目标、代次、会话和序号的控制帧或停止帧。控制帧带 `output` 和 `telemetry` |
| `receipt` | 仿真节点 → 宿主 | 网页是否接受、原因、帧类型、匹配标识和时间戳 |
| `reset` | 宿主 → 仿真节点 | 发给网页的重置请求，包含输入绑定和观测订阅 |
| `restart` | 仿真节点 → 宿主 | 原地重置请求标识，宿主在控制回执后的步进边界处理 |
| `restarted` | 宿主 → 仿真节点 | 完成重置后返回相同标识 |

### 网页 HIL 与离线仿真

**网页 HIL**　[网页仿真端点](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/web_sim.py)只使用 `botlab` 控制模式。启动时核对 `nq`、`nv`、`nu`、控制周期和物理步长。只要项目能提供所需观测和有效的控制输出，就不要求具名关节、单自由度关节或关节与执行器一一对应。网页沿用普通仿真的物理步进，在完成约定的子步后回传下一帧快照。板卡不另算力矩。

每次启动时，[订阅逻辑](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/hil_subscription.py)从编译后的观测节点取得名称、类型、配置和输出维度，随重置请求发给网页。网页恢复初始姿态，注册项目的按键绑定，随状态快照回传按键、手柄、触屏输入和声明的参数值。项目切换或动作重置时重新订阅，使用新代次的首帧计算，旧状态与旧指令随即失效。

网页的观测读取器能访问当前合成场景。需要指定物体、传感器或接触信息的观测直接返回节点的输出。网页保留场景物体的自由关节，回传的机器人坐标按项目模型的 `nq`、`nv` 取值。板上按节点和输出槽接收结果，只进行一次缩放或切片。历史、策略推理和控制决策仍由板端执行。独立的场景效果模块在网页上随物理周期运行。

**网页线协议**　BotLab 页面讲 [OMOB v1](https://github.com/OpenLegged/BotLab/blob/main/dev-docs/omo-binary-wire-spec.md)：状态、指令、回执和传感器是 32 字节小端头加二进制载荷，描述、重置、管理和遥测是单层 JSON，帧上限与网关一致，为 48 MiB。板端用固定 tag 的 botlab-python 的 `botlab.hil.omob` 解码，[网页链路](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/wire/omob.py)只做帧与契约对象之间的映射。传感器各成一帧，板端按（传感器、槽或通道）保留本代次的最新样本，随状态一起交给控制器：相机的 RGB 以 JPEG 传送，板端解码为归一化 float32（需要 `Pillow`，有 PyTurboJPEG 或 OpenCV 时优先使用）；深度以 16 位无符号或 float32 传送，归一化后使用；帧龄和云台角随图像条目传送。状态与坐标在线上是 float32。时钟由页面与项目协商（见「时钟与调度」）；每份状态先发传感器、再发状态本身。OMOB v1 的编解码在 OMO 支持的 Python 3.8 至 3.13 上都能导入；导入不了的板子接不上网页，链接会带着原因断开。OMO 自己的节点（`omo wire sim`、`omo ros relay`）仍讲 JSON 信封，[WireBus](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/wire/bus.py) 按对端开头四字节区分两种线协议；不是帧的字节会断开链接。

OMO 节点之间（ROS 2、`omo wire`）沿用 JSON 封装：4 字节长度前缀加 `topic`/`text`/`keep`。相机、帧龄、扫描和具名观测输出采用小端 float32，按槽做 Base64 编码。仿真节点先还原完整样本再发布，各 ROS 订阅方可独立解码收到的帧。跨代引用、缺项、非有限值和维度不符都会报错。通过 WireBus 转发的完整样本在还原引用后也须满足 48 MiB 上限。

| 项目输出 | `output` 字段 | 网页如何执行 |
| --- | --- | --- |
| `control=` | `ctrl` | 一次写入执行器的原生控制值，含义由模型定义 |
| `target=` | `substepPd` | 传递位置目标、当拍增益、输出上下限和索引，网页每个物理子步计算一次 PD |
| 混合控制器组 | 两者 | 先应用 `ctrl`，每个物理子步只更新 `substepPd` 对应的执行器 |

**离线仿真**　`omo sim` 的[关节指令映射](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/output.py)要求每个执行器直接关联一个具名的单自由度关节（`hinge` 或 `slide`），每个受控关节只对应一个执行器。[本机 MuJoCo 适配器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/sim/mujoco_adapter.py)保留机型接口验证路径。所有执行器均为单位增益、单位传动比、无偏置和内部动态的直接驱动时，`control=` 使用 `effort`，`target=` 使用 `position_pd`。后者由适配器每个物理子步计算一次，再用 `tau_min` 和 `tau_max` 限制总力矩。

```text
tau = kp × (q_des − q) + kd × (dq_des − dq) + tau_ff
```

网页 HIL 和离线仿真共用[机器人预设的 `limits`](sim2real.md#23-预设中的控制限制)。使用这些关节限制时，受控关节须支持直接力矩驱动。目标角、目标速度、增益和目标变化率按预设检查，物理子步按静态上限和已声明的转速限矩曲线限制执行力矩。

未声明这些关节限制时，若离线模型含位置伺服、速度伺服或非单位传动比等执行器，整个模型就只接受 `control=`，通过 `mujoco_ctrl` 交给本机 MuJoCo 处理。这项限制仅适用于离线适配器。真机指令按[输出字段](sim2real.md#按字段定义发送内容)映射。

### 时钟与调度

[控制宿主](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/host.py)与[网页仿真端点](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/web_sim.py)按模拟时间同步步进。

- 网页重置后发送第 0 帧状态。板端收到第 n 帧状态后计算第 n+1 条指令。网页核对代次、会话、序号和模拟时间上的有效期，接受指令后立即回执。回执仅确认接收。
- 网页用这条指令推进一个控制周期，采集并发出第 n+1 帧状态。板端收到匹配回执和该状态后才能继续，最后一条控制也需完成步进才停止。重复心跳不会推进仿真或触发下一次计算。
- 例如控制 50 Hz、物理 200 Hz 的项目，每条有效控制指令对应四个 5 ms 物理子步。网页对提前完成的周期限速到约 1 倍，闭环慢时不额外等待、不跳步、不沿用上一条指令。通信超时仍由本机单调时钟判定。

暂停时，只有与待执行指令匹配、带 `paused: true` 的心跳能延长等待下一步状态的时间。普通心跳不能延长该等待，控制回执有独立超时。连接中断或浏览器冻结过久仍会超时。

**网页实时模式**　页面声明支持 `realtime` 并选用它时，物理按墙钟连续推进，不等指令，指令到达后立即生效。页面每个状态周期发一份状态，控制器每个控制周期拿到最新一份，中间的只读固定头，不解码。

- 控制频率取项目的 `control_hz`。状态频率默认等于 `physics_hz`，可在 `config/runtime.yaml` 顶层用 `state_hz` 改，须整除 `physics_hz` 且是 `control_hz` 的整数倍。
- 控制器超过一个控制周期没算完时，下一次直接用最新状态，跳过的周期数在运行结束时输出（`skipped`）。
- 页面超过 5 个控制周期没收到新指令时停止运行并报故障。
- 指令不等回执即可发下一条，未回执的指令最多 16 条。STOP 仍等回执，之后须重置。
- 状态内容（非有限值、维度、输入有效性）在交给控制器时检查，不合格则运行以故障结束。

页面不支持或选了 `lockstep` 时按同拍运行：每条指令走一个控制周期，适合逐拍对比。

### 远端回执与会话

[远端适配器](https://github.com/OpenLegged/onboard-magic-os/blob/main/src/omo/remote.py)拒绝目标、代次、会话不匹配的状态和逆序帧。重复样本不会刷新有效期。停止帧可复用最后一个控制序号，只有帧类型为 `stop` 且其余标识全部匹配的成功回执才能确认停止。运行结果的 `stop_confirmed` 和 `released` 分别表示仿真停止确认与会话解绑，项目启停结果单独记录在 `lifecycle`。远端仿真在收到停止帧后保留会话，重置后才解除绑定。因此，仿真结果中的 `stop_confirmed=true` 与 `released=false` 可以同时出现。

仿真服务收到停止请求后封锁该代次的后续控制帧。若没有确认停止，不接受宿主重置请求。若在首条控制发出前由网页取消启动，服务核对后可记录 `cancelled_before_control`。进程退出、失联或缺失回执均不能当作停止确认。项目的 `lifecycle.on_start` 和 `lifecycle.on_stop` 记录各自已完成的步骤数，`lifecycle.failed` 给出失败原因。即使网页已确认仿真停止，停止步骤仍可能失败。

### Native clients

旧版 `model-service` 只在设备上执行模型推理。它的目标管理、独立网关及 Agent、原生客户端和分机实验见[旧版模型推理服务与分机原型](archive/model-service.md#native-clients)。完整运行架构见[OMO 架构](architecture.md)。
