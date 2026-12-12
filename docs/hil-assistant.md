# 在离线 Linux 板卡上安装 OMO 并连接 BotLab

[English](hil-assistant.en.md)

两步都在**打开 BotLab 网页的电脑**上执行。电脑联网下载，板卡全程离线。电脑无需安装 OMO 或预先下载源码。把所有命令中的 `user@board.local` 换成板卡的 SSH 用户名和主机名或 IPv4 地址，不要在地址中附加密码或端口。

- 电脑需要 Python 3.10+、pip、ssh 和 scp。
- 板卡需支持 SSH，使用 x86_64 或 aarch64 Linux、glibc 2.17+、标准 CPython 3.10+、venv 和 systemd 用户服务。

## 1. 把 OMO 安装到板卡

在电脑的**空目录**中打开终端，按系统选择一组命令。AI 助手可代办本步，**只使用用户提供的 SSH 目标**。如果用户尚未提供，先询问用户名和地址，不要猜测或使用示例地址。

**macOS 或 Linux**

```bash
curl -fsSL https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py -o install_board.py && python3 install_board.py user@board.local
```

**Windows PowerShell**　逐行执行，第一行成功后再运行第二行。

```powershell
Invoke-WebRequest -UseBasicParsing -Uri 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py' -OutFile install_board.py -ErrorAction Stop
py -3 install_board.py user@board.local
```

安装器通过 SSH 检查板卡环境，在电脑上下载 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) 的 `main` 分支 ZIP 和匹配的依赖，传到板卡离线安装，并启动 OMO 仿真服务、设备网关和 Agent 三个 systemd 用户服务。看到 `OMO installed` 后再进行第 2 步。安装时不显示配对令牌，也不运行项目。

## 2. 在自己的终端打开隧道并配对

**请在自己电脑的私有终端亲自运行**。此命令同时建立 SSH 隧道并显示连接令牌。使用 BotLab 期间保持终端打开。Windows 也请原样保留引号内的板卡命令。

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local 'python3 ~/.omo/runtime/board_services.py info && exec sleep infinity'
```

在 BotLab 的「硬件 → 添加设备」中填写网关端点 `ws://127.0.0.1:50060`、默认设备 ID `omo-lab`，将终端显示的令牌直接粘贴到网页，保存并确认设备已连接。

板卡运行完整控制器，网页负责物理仿真。应用可信项目，在「已部署项目」中部署当前项目或选择版本，等仿真就绪后点顶部「运行 HIL」。启动时板卡会执行项目 Python 代码。点「停止」并等设备确认后，再次运行会开启新会话。**目前仅能运行 HIL**，无需实体机器人。「真机」选项置灰，已配置的真机检查记录只供查看。

**AI 助手须知**　不要运行显示令牌的命令、读取令牌文件或索要令牌。回报只列已核实的状态、网关地址、设备 ID，令牌用 `<token>` 代替。

### 常见问题

| 情况 | 处理方法 |
| --- | --- |
| 下载或安装失败 | 检查电脑能否访问 GitHub 和 Python 包索引。若找不到匹配的依赖包，核对板卡的 Python 版本、架构和 glibc。若 SSH 或 SCP 失败，先核对目标和登录权限。若提示缺少 venv 或 systemd 用户服务，请在板卡上补齐环境后再试。 |
| 电脑的 50060 端口已占用 | 先确认已有隧道指向哪块板卡。若已转发到同一板卡，用户只需在私有终端运行 `ssh -t user@board.local 'python3 ~/.omo/runtime/board_services.py info'` 查看令牌。不要强行终止未知进程。 |
| 板卡端口或服务冲突 | 在板卡上用 `ss -ltnp` 核对 50060 和 8766，用 `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` 核对旧网关和 Agent。确认原服务用途和迁移安排后再处理，保留原配置和凭据。 |
| 升级或提示 OMO 正在运行 | 先在网页停止项目并确认结束，断开连接。在电脑运行 `ssh user@board.local 'systemctl --user stop omo-hil.target'`，再从空目录重做两步。 |
| 断开或重连 | 主动断开时先停止项目，确认停止后在隧道终端按 Ctrl+C。意外断开后重做第 2 步，重连后先核对上次运行状态。 |
| 未启用 linger | 用户服务通常要等该账户登录后才启动，退出最后一个登录会话后可能停止。需要开机免登录启动时，请板卡管理员为该账户启用 `loginctl enable-linger`。 |
