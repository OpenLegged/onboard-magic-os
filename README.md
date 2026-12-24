# Onboard Magic OS (OMO)

OMO 把 BotLab 项目部署到 Linux 板卡上，运行项目的控制器、控制图和模型。网页和板卡共用一套项目格式。切换到真机时，OMO 按项目的 `config/sim2real.yaml` 连接原厂 [ROS 1 或 ROS 2 接口](docs/real-ros-port.md#板端依赖)。

- **[控制计划与板端任务](docs/control-plan.md)**　静态图可直接部署。独立任务由板端显式启动和管理。
- **[网页 HIL](docs/hil.md)**　板卡计算控制指令，网页收到指令后推进物理仿真。运行期间控制器进程直接与网页收发，每一拍不经过网关或 ROS 话题（[页面链路](docs/page-link.md)）；两种环境都运行完整控制器，模型推理是其中一步。
- **[硬件加速](docs/acceleration.md)**　模型默认在 NPU 或 BPU 上运行，与 CPU 结果对照通过后启用。
- **[真机调试](docs/real-ros-port.md)**　从工具箱启动数据采集或关节标定，也可以在板卡上运行项目。进入模式本身不会采集数据或启动电机。

[文档索引](docs/README.md) · [当前架构](docs/architecture.md) · [机型配置](docs/sim2real.md) · [English guide](docs/omo-assistant.en.md) · [Python SDK and CLI](docs/sdk-cli.md)

## 两步连接 BotLab

**板卡安装一次，默认通过局域网或 USB 直连。** 两种方式共用一个 OMO 服务、设备 ID、`~/botlab` 项目目录和设备锁。连接后都可部署、运行 HIL 和调试真机。切换前先停止任务，等板卡确认后断开当前连接。

打开「硬件 → 添加设备 → 安装引导」，展开默认收起的「手动安装」，填写板卡的 SSH 地址。以下是 macOS 和 Linux 示例，请把 `user@board.local` 换成实际地址。Windows PowerShell、环境要求和排错见 [OMO 使用帮助（AI 助手专用）](docs/omo-assistant.md)。

**1. 在电脑的空目录中执行安装命令。** 优先复制安装引导指定版本的命令。下面的示例从 GitHub `main` 下载并通过 SSH 安装到板卡。首次安装自动生成设备 ID，也可在命令末尾添加 `--device ID`。安装器在板上编译并验证必装的 [C++ 计算内核](docs/install-release.md#执行内核)。请提前准备 C++17 编译器和匹配的 CPython 开发头文件。首次安装完成后服务保持停止。

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local
```

安装器在板卡上创建 `~/.local/bin/omo`。重新登录后可使用 `omo`。若终端找不到命令，可直接使用 `~/.local/bin/omo`，例如 `~/.local/bin/omo status`。

**2. [局域网或 USB 直连](docs/hil.md#局域网和-usb-直连)**　在电脑上用安装账号执行以下命令，启动 OMO 并配置免登录开机自启。服务在 SSH 退出后继续运行。板卡重启时只启动 OMO，不会自动运行项目。

```bash
ssh user@board.local '~/.local/bin/omo start --autostart'
```

确认输出中有 `OMO: running` 和 `Boot autostart: yes`。`--autostart` 会启用该账号的 linger 和 `omo-hil.target`。若权限不足或已安装旧版，见[排错说明](docs/omo-assistant.md#4-常见问题)。只想启动服务并保留现有设置时，在板卡运行 `omo start`。

在板卡上用 `omo status` 查看服务状态、linger、自启设置、设备 ID 和地址。启动和查询状态都不显示令牌。需要令牌时运行 `omo token`。它会显示设备 ID 和当前的直连令牌，不启动服务。

在新版 BotLab「添加设备」中填写设备 ID 和电脑可达的板卡私网地址（如 `ws://192.168.1.20:50060`），无需输入 Linux 账号密码或保持 SSH 隧道。新设备已预填默认令牌 `botworld`。如果板卡使用其他令牌，请替换预填值。请按浏览器提示允许访问本地网络。默认令牌是公开的，板卡所在网络里有其他人时，安装时用 `--token` 设自己的令牌。

**备用方式 · SSH 隧道**　若电脑无法直达板卡私网端口，但 SSH 允许端口转发，请在安装引导里展开「手动安装」和「SSH 隧道选项」，在电脑上执行网页生成的连接命令并保持终端打开。命令先在板上运行 `omo start --autostart` 启动服务并启用常驻和开机自启，成功后建立 SSH 转发并授权当前网页；常驻和开机自启没有配置成功时不会建立隧道。`--origin` 应与正在使用的网页来源完全一致。以下以 `https://botlab.enkeebot.com` 为例。

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.local/bin/omo start --autostart && ~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

回到「添加设备」，只填终端显示的**设备 ID** 和 **WS 地址**（默认 `ws://127.0.0.1:50060`），保存后点「连接」。若浏览器提示，请允许 BotLab 访问本机回环地址。板端的 SSH 授权不会自动授予浏览器权限。Ctrl+C 会结束转发并撤销本次网页授权，板端服务可继续运行。

## 第一次运行

打开可信项目，在编辑或演示模式启动网页 HIL。BotLab 会编译、部署并启动当前版本。单独「部署当前项目」只更新板卡上的版本。结束时点「停止」，等设备返回结果再切换版本或断开连接。

**HIL 也可能使真机运动。** 板卡会执行项目 Python 代码。HIL 的策略输出只送到网页，但项目还可声明板端启停命令和真机停止阻尼。运行前请在 BotLab 查看[启停步骤与授权](docs/sim2real.md#板端控制权交接)。保存授权本身不会启动项目。

## 继续阅读

| 要做的事 | 文档 |
| --- | --- |
| 理解进程、消息路径和时钟 | [当前架构](docs/architecture.md) |
| 独立运行静态计划和测试控制循环 | [C++ 控制内核](docs/native-runtime.md) |
| 构建 ROS 1 或 ROS 2 收发扩展 | [执行内核](docs/install-release.md#执行内核) · [ROS 1 本机回环测试](docs/install-release.md#ros-1-本机回环测试) |
| 查看部署版本、监控和耗时 | [网页 HIL](docs/hil.md) |
| 接入机型、检查 ROS 映射 | [配置契约](docs/sim2real.md) · [YAML 模板](docs/config/sim2real.yaml) |
| 采集数据、标定关节、运行策略 | [真机调试](docs/real-ros-port.md) |
| 升级、离线安装或回退 | [安装与发行](docs/install-release.md) |
| 创建项目、运行本机仿真或控制网页 | [项目搭建](docs/project-setup.md) · [SDK 与 CLI](docs/sdk-cli.md) · [网页控制](docs/control-assistant.md) |
| 查询旧版推理服务、历史计划和性能对照 | [文档归档](docs/archive/README.md) |

OMO 使用固定版本的 [botlab-python](https://github.com/OpenLegged/botlab-python) 提供 SDK 和通用运行时。已有项目可继续使用 `from botlab import ...`。请在独立的 Python 3.8+ 环境安装 OMO。用户可用 `botlab docs` 查询 SDK 文档，OMO 文档位于 `omo/docs/`。板卡安装器会安装 `runtime` 依赖并配置 `omo serve`。

## License

Proprietary — same as the main BotLab repository.
