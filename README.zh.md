[English](README.md) | 中文

# Onboard Magic OS（OMO）

OMO 把 BotLab 项目部署到 Linux 板卡上，运行项目的控制器、控制计划和模型。网页和板卡共用一套项目格式。切换到真机时，OMO 按项目的 `config/sim2real.yaml` 连接原厂 ROS 1 或 ROS 2 接口。

## 主要特性

- **控制计划与板端任务**　静态控制计划可直接部署；独立板端任务在板卡上显式启动和管理。见[控制计划与板端任务](docs/control-plan.md)。
- **网页 HIL**　板卡运行完整控制器（含模型推理），网页推进 MuJoCo 物理仿真。运行期间，控制器进程通过 OMOB v1 二进制协议直接读写网页连接，每一拍不经过网关或 ROS 中转（[页面链路](docs/page-link.md)）。HIL 支持**锁步（lockstep）**模式（每条状态/指令对应一个控制周期，适合逐拍对照）和**实时（realtime）**模式（物理按墙钟连续推进，控制器每个控制周期取最新状态，并在结束时报告跳过的周期；可在 `config/runtime.yaml` 顶层用 `state_hz` 配置状态频率）。见[网页 HIL](docs/hil.md)。
- **可插拔推理加速**　支持的板卡默认在 NPU、BPU 或 RPU 上推理。模型先与 CPU 结果对照验证，并比较 CPU 与加速器耗时，CPU 更快时保留 CPU 路径。内置后端有 `rknn`、`bpu`、`tensorrt`、`openvino`、`qnn`、`cann` 和 `huixi`。第三方包可在 `botlab.inference.backends` 入口点下注册更多后端。辉羲 R1 可[随项目部署预编译 REF](docs/acceleration.md#随项目部署辉羲-r1-rpu-模型)，由[独立插件](plugins/huixi-r1/README.md)调用板上预装的系统库。可用 `omo accelerate prepare` / `omo accelerate verify`、`--accelerator`、`--no-accelerators` 或 `OMO_ACCELERATORS` 选择或关闭加速。已选加速器失败时会明确报错，不会静默回退到 CPU。见[控制器模型加速](docs/acceleration.md)。
- **真机调试与 ROS 1/2**　在 `config/sim2real.yaml` 中映射原厂节点、话题、消息类型、字段、单位和关节顺序。同时支持 ROS 1 与 ROS 2，包括 ROS 2 Foxy 的原生类型支持和 QoS 处理，以及显式只读原生 DDS 输入（`source: bare_dds`）。有可用的原生 C++ 收发扩展时优先使用，否则回退到 `rospy`/`rclpy`。BotLab 提供只读采集、关节标定、策略输出、启停步骤、停止阻尼和逐帧耗时记录。管理协议还提供 `ros.topics` 只读查询，列出当前 ROS 图的活跃话题，不创建发布者也不写入话题。见[真机调试](docs/real-ros-port.md)与[Sim2Real 配置](docs/sim2real.md)。
- **板端终端**　在 POSIX 板卡上，管理通道提供交互式 PTY 终端会话（`terminal.open`、`terminal.input`、`terminal.resize`、`terminal.close`，输出和退出通过 `terminal.output`、`terminal.exit` 事件推送）；设备 `status` 的 `capabilities.terminal` 声明该能力。
- **板端部署与升级**　按项目部署和切换版本构建、查看运行状态、经现有 WebSocket 连接上传升级包并在失败时自动回滚，或通过 SSH 离线安装和升级。见[安装与发行](docs/install-release.md)。

## 两步连接 BotLab

**板卡安装一次，默认通过局域网或 USB 直连。** 两种连接方式共用一个 OMO 服务、设备 ID、`~/botlab` 项目目录和设备锁。连接后都可部署项目、运行网页 HIL 和调试真机。切换连接前请先停止任务，等板卡确认后再断开当前连接。

打开「硬件 → 添加设备 → 安装引导」，展开默认收起的「手动安装」，填写板卡的 SSH 地址。以下以 macOS 和 Linux 为例，请把 `user@board.local` 换成实际地址。Windows PowerShell、环境要求和排错见 [OMO 使用帮助（AI 助手专用）](docs/omo-assistant.md)（[English](docs/omo-assistant.en.md)）。

**1. 在电脑的空目录中执行安装命令。** 优先复制安装引导指定版本的命令。下面的示例从 GitHub `main` 下载脚本，在电脑上准备安装包并通过 SSH 安装；板卡无需访问外网。首次安装自动生成设备 ID；可在命令末尾添加 `--device ID` 指定 ID。板卡装有 ROS 1 或 ROS 2 时加 `--ros-setup /绝对路径/setup.bash`，指定机器人实际使用的环境脚本（安装器不会自动查找）。要自定义直连令牌时加 `--token 令牌`；首次安装默认值 `botworld` 是公开的。OMO 是纯 Python，安装包不含 C++ 计算内核，板卡无需 C++ 编译器；仅当存在匹配的 C++ 工具链和 CPython `Python.h` 时，安装器才会编译并验证可选的 ROS 1/ROS 2 收发扩展，否则跳过。首次安装完成后服务保持停止。

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local
```

安装器在板卡上创建 `~/.local/bin/omo`，不修改 shell 配置。重新登录后可使用 `omo`；若终端找不到命令，可直接使用 `~/.local/bin/omo`（例如 `~/.local/bin/omo status`）。

**2. 启动 OMO 并[通过局域网或 USB 直连](docs/hil.md#局域网和-usb-直连)。** 在电脑上用安装账号执行：

```bash
ssh user@board.local '~/.local/bin/omo start --autostart'
```

确认输出中有 `OMO: running` 和 `Boot autostart: yes`。`--autostart` 会启用该账号的 linger 和 `omo-hil.target`，服务在 SSH 退出后继续运行，板卡重启时也会自动启动 OMO；开机只启动 OMO，不会自动运行项目。只想启动服务并保留现有设置时，在板卡运行 `omo start`。权限不足或已安装旧版时见[排错说明](docs/omo-assistant.md#4-常见问题)。

在板卡上用 `omo status` 查看服务状态、linger 和自启设置、设备 ID 与地址；启动和查询状态都不显示令牌。需要令牌时运行 `omo token`，它会显示设备 ID 和当前直连令牌，不启动服务。

在新版 BotLab「添加设备」中填写设备 ID 和电脑可达的板卡私网地址（如 `ws://192.168.1.20:50060`），无需输入 Linux 账号密码或保持 SSH 隧道。新设备已预填默认令牌 `botworld`；若板卡使用其他令牌，请替换预填值。请按浏览器提示允许访问本地网络。`botworld` 是公开默认值，板卡所在网络有其他用户时，请在安装时用 `--token` 设置自己的令牌。

**备用方式 · SSH 隧道**　若电脑无法直达板卡私网端口，但 SSH 允许端口转发，请在安装引导里展开「手动安装」和「SSH 隧道选项」，在电脑上执行网页生成的连接命令并保持终端打开。命令先在板上运行 `omo start --autostart` 启动服务，确认常驻和开机自启成功后才会建立转发，并通过 `board_services.py connect --origin` 授权当前网页来源。`--origin` 必须与正在使用的网页来源完全一致。以下以 `https://botlab.enkeebot.com` 为例。

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.local/bin/omo start --autostart && ~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

回到「添加设备」，只填终端显示的**设备 ID** 和 **WS 地址**（默认 `ws://127.0.0.1:50060`），保存后点「连接」。若浏览器提示，请允许 BotLab 访问本机回环地址。板端的 SSH 授权不会自动授予浏览器权限；Ctrl+C 会结束转发并撤销本次网页授权，板端服务可继续运行。

## 第一次运行

打开可信项目，在编辑或演示模式启动网页 HIL。BotLab 会编译、部署并启动当前版本；单独「部署当前项目」只更新板卡上的版本。结束时点「停止」，等板卡返回结果后再切换版本或断开连接。

**HIL 也可能使真机运动。** 板卡会执行项目 Python 代码。HIL 的策略输出只送到网页，但项目还可声明板端启停命令和真机停止阻尼。运行前请在 BotLab 查看[启停步骤与授权](docs/sim2real.md#板端控制权交接)。保存授权本身不会启动项目。

## 常用命令

| 目的 | 命令 |
| --- | --- |
| 查看版本 | `omo --version` |
| 查看板端服务状态 | `omo status` |
| 启动服务 / 启用免登录开机自启 | `omo start` / `omo start --autostart` |
| 查看直连令牌 | `omo token` |
| 本机 MuJoCo 仿真 | `omo sim PROJECT --seconds 2` |
| 检查 Sim2Real 配置 | `omo adapter check PROJECT` |
| 准备 / 验证加速产物 | `omo accelerate prepare MODEL --backend rknn --out DIR --options '{"target_platform":"rk3588"}'` / `omo accelerate verify MODEL --artifact DIR --samples SAMPLES.npz` |
| 强制 CPU 或指定产物 | `omo sim PROJECT --no-accelerators` / `omo sim PROJECT --accelerator DIR` |
| 开发与验证 | `uv sync --locked --extra dev`、`uv run ruff check .`、`uv run pytest` |

## 文档导航

| 主题 | 文档 |
| --- | --- |
| 从这里开始 | [文档索引](docs/README.md) · [当前架构](docs/architecture.md) |
| 安装、连接、升级与回退 | [OMO 使用帮助（AI 助手专用）](docs/omo-assistant.md)（[English](docs/omo-assistant.en.md)）· [安装与发行](docs/install-release.md) |
| 网页 HIL、直连协议、实时与锁步模式 | [网页 HIL](docs/hil.md) · [板端直连协议](docs/board-channel.md) · [页面链路与控制器进程](docs/page-link.md) |
| 模型加速与插件 | [控制器模型加速](docs/acceleration.md) |
| 机型配置与 ROS 1/2 | [Sim2Real 配置](docs/sim2real.md) · [YAML 模板](docs/config/sim2real.yaml) · [真机调试](docs/real-ros-port.md) |
| 控制计划与原生运行时 | [控制计划与板端任务](docs/control-plan.md) · [独立 C++ 控制内核](docs/native-runtime.md) |
| 项目、SDK 与 CLI | [搭建项目](docs/project-setup.md) · [Python SDK 与 CLI](docs/sdk-cli.md) · [错误排查](docs/error-guide.md) |
| 通过 CLI 控制网页 | [控制指南](docs/control-assistant.md)（[English](docs/control-assistant.en.md)） |
| 历史设计与试验 | [文档归档](docs/archive/README.md) |

OMO 使用固定版本的 [botlab-python](https://github.com/OpenLegged/botlab-python) 提供 SDK 和通用运行时。已有项目可继续使用 `from botlab import ...`。请在独立的 Python 3.8+ 环境安装 OMO。用户可用 `botlab docs` 查询 SDK 文档，OMO 文档随包位于 `omo/docs/`。板卡安装器会安装 `runtime` 依赖并配置 `omo serve`。

## License

Proprietary — same as the main BotLab repository.
