# 在离线 Linux 板卡上安装 OMO 并连接 BotLab

[English](hil-assistant.en.md)

两步都在**打开 BotLab 网页的电脑**上执行。电脑联网下载，板卡全程离线。电脑无需安装 OMO 或预先下载源码。把所有命令中的 `user@board.local` 换成板卡的 SSH 用户名和主机名或 IPv4 地址，不要在地址中附加密码或端口。

- 电脑需要 Python 3.8+、pip、ssh 和 scp。macOS 或 Linux 命令还使用 curl，Windows 命令使用 PowerShell 和 `py -3`。
- 板卡需支持 SSH，使用 x86_64 或 aarch64 Linux、glibc 2.17+、标准 CPython 3.8+（启用 GIL）、venv 和 systemd 用户服务。
- **板卡上**须提前备好 C++17 编译器 `c++`、支持浮点 `std::to_chars` 和 `std::from_chars` 的标准库，以及与板上 Python 匹配的开发头文件 `Python.h`。本流程无需在电脑上安装编译器。
- glibc 2.17 是安装器的预检下限。实际要求取决于目标平台可用的二进制依赖包。Python 3.8 的 ARM64 离线包已在 glibc 2.31 对应的平台标签下验证下载。

选择 OMO 控制器安装流程。网页需要支持 HIL v2 握手和 `omo` 管道。已有 OMO 的板卡也可在隔离网络上使用[局域网或 USB 直连](hil.md#局域网和-usb-直连)做仿真。

## 1. 把 OMO 安装到板卡

如果 BotLab 给出的指南链接含 40 位提交号，使用该提交版本。把下方下载地址中的 `?ref=main` 和 `/main/` 分别替换成 `?ref=提交号` 和 `/提交号/`，调用安装脚本时追加 `--revision 提交号`。下载脚本和安装包必须使用同一提交。

在电脑的**空目录**中打开终端，按系统复制整段命令。首次安装默认生成设备 ID（`omo-` 后接 16 个随机十六进制字符）。如需自定义，在调用 Python 的那一行，将 SSH 参数写成 `user@board.local --device ID`。ID 限 1–64 个 ASCII 字母、数字、下划线或连字符，不能以 `-` 开头。升级时沿用原 ID，安装器会拒绝覆盖不同的 ID。

命令先从 GitHub Contents API 下载安装脚本，失败或超时后改从 raw 地址下载。下载成功后只运行一次安装器。

**macOS 或 Linux**

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local
```

**Windows PowerShell**

```powershell
& {
  $params = @{ UseBasicParsing=$true; TimeoutSec=30; OutFile='install_board.py'; ErrorAction='Stop' }
  try { Invoke-WebRequest @params -Headers @{ Accept='application/vnd.github.raw+json' } -Uri 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' }
  catch { Invoke-WebRequest @params -Uri 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py' }
  py -3 install_board.py user@board.local
}
```

安装器通过 SSH 预检板卡，在电脑上下载 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) 的 `main` 分支 ZIP 和依赖，传到板卡离线安装。板卡编译并验证必装的 [C++ 计算内核](install-release.md#执行内核)，通过后安装器再配置设备和 systemd 用户单元。ROS 2 收发扩展可选。首次安装不启动服务，也不启用登录自启。升级保留原自启设置，遇到正在使用的旧版会提示先停止服务。看到 `OMO installed` 后继续。

## 2. 启动所需服务并连接 BotLab

打开「硬件 → 添加设备 → 安装引导」，在手动安装区填写板卡 SSH 地址。**复制第 2 条命令**，在电脑终端运行并保持窗口打开。引导会根据当前网页自动填入 `--origin`。以下为 `https://botlab.enkeebot.com` 的示例。

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

这条命令建立 SSH 转发。板端脚本检查并按需启动 OMO 服务，确认网关就绪后授权当前网页。它不会重启已有服务或运行项目。

核对终端显示的 `BotLab` 与浏览器当前来源一致。回到「添加设备」，只填终端显示的 `Device ID` 和 `Gateway`（默认 `ws://127.0.0.1:50060`）。保存后点「连接」。只要这个 SSH 会话仍在运行，刷新同一网站后也能重新连接。

### 连接后

**HIL 也可能使真机运动。** 项目的 `lifecycle.on_start` 和 `on_stop` 在板上按顺序执行。若配置了阻尼，HIL 需要通过真机输出检查，并在正常结束且确认仿真停止后向真机关节发布阻尼指令。

**升级真机项目时请核对停止步骤。** OMO 按 `lifecycle.on_stop` 执行，不再自动调用 `io.services.stop`。若驱动需要显式失能，请在停止列表中声明相应命令。命令成功不能证明机器人已停稳。

- **只部署**　在「已部署项目」中部署当前项目或选择已有版本。单独部署不会启动控制器。
- **[网页 HIL](hil.md)**　在编辑或演示模式启动「运行」或「实时仿真」。BotLab 编译、部署并启动当前版本。板卡执行项目 Python 代码，网页负责物理仿真。暂停期间保持连接。切版或删除前，先停止并等板卡确认。
- **[真机调试](real-ros-port.md)**　真机标定和「真机运行」都可能使电机运动。

**项目启停授权**　只对可信项目操作。首次使用[启停步骤](sim2real.md#板端控制权交接)或授权范围发生变化时，在 BotLab 核对设备、版本、命令和阻尼参数，勾选同意后点「保存授权」。保存不会启动项目。确认现场允许这些动作后再手动启动。项目授权保存在板卡上，关闭 SSH 只撤销这次网页连接授权。

**使用范围**　只在可信电脑、板卡和网页来源上使用。配对网站的同源脚本也能提交授权。来源校验会拦截其他网站的浏览器请求，但本地进程可以伪造 `Origin`。板端自动生成并保留内部凭据，硬件凭据不会写入 BotLab 项目。

**AI 助手**　只使用用户提供的 SSH 目标。一次询问缺少的用户名和地址、是否自定义设备 ID，已明确的选择无需重问。安装成功后，从安装结果或第 2 步终端输出取得实际设备 ID，返回设备 ID、WS 地址和完整的第 2 条命令。使用 BotLab 提示词中的实际来源，仅接受 HTTPS 或本机回环 HTTP 来源，保留协议、主机和非默认端口。若来源缺失或无效，请用户从网页复制第 2 条命令。不要猜测设备 ID 或来源，也不要读取凭据文件。安装和连接无需运行项目或授权启停步骤。

### 常见问题

| 情况 | 处理方法 |
| --- | --- |
| 下载或安装失败 | 检查电脑能否访问 GitHub 和 Python 包索引。若找不到匹配的依赖包，核对板卡的 Python 版本、架构和 glibc。若 SSH 或 SCP 失败，先核对目标和登录权限。若提示缺少 venv 或 systemd 用户服务，请在板卡上补齐环境后再试。 |
| 计算内核构建失败 | 在板卡执行 `c++ --version` 核对工具链。找不到 `Python.h` 时补齐与 `python3` 匹配的开发头文件。若编译器报告缺少浮点字符转换支持，请升级 C++ 标准库和编译器，再重试第 1 步。 |
| 电脑的 50060 端口已占用 | 核对已有隧道。若板卡和网页来源相同，直接点「连接」。若切换板卡或网页来源，先关闭自己原有的隧道，再从新网页复制第 2 条命令。保留未知进程。 |
| 板卡端口或服务冲突 | 在板卡上用 `ss -ltnp` 核对回环端口 50060，用 `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` 核对旧网关和 Agent。确认原服务用途和迁移安排后再处理，保留原配置和凭据。 |
| 升级或提示 OMO 正在运行 | 旧版需按此流程重做一次第 1 步以更新连接脚本。先在网页停止项目并确认结束，断开连接，在隧道终端按 Ctrl+C。在电脑运行 `ssh user@board.local 'systemctl --user stop omo-hil.target'`，再从空目录重做第 1 步，按第 2 步连接。 |
| 断开或重连 | 先在网页停止项目并确认结束，再在终端按 Ctrl+C。此操作结束转发并撤销本次网页连接授权，不主动停止服务。若服务已停止或 SSH 意外断开，只需重做第 2 步，重连后先核对上次运行状态。 |
| 未启用 linger | 退出最后一个登录会话后，系统可能停止用户服务。第 2 步会按需启动。需要免登录自启时，还需启用 `omo-hil.target` 的自启，并请板卡管理员为该账户启用 `loginctl enable-linger`。 |
