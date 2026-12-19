# OMO 使用帮助（AI 助手专用）

[English](omo-assistant.en.md)

> 本文是 BotLab 网页「安装引导」里 AI 提示词指向的文档：提示词只有一句话，做法都写在本文。读者是用户委托的 AI 助手。按本文可以把 OMO 安装到板卡并启动，把连接所需的信息交给用户，由用户在 BotLab 中连接；之后可以部署项目、运行网页 HIL 和调试真机。各主题的细节见文末「更多资料」。

OMO 把 BotLab 项目部署到 Linux 板卡上，运行项目的控制器、控制图和模型。板卡安装一次后，可以只部署项目、运行网页 HIL，也可以按项目的 `config/sim2real.yaml` 连接原厂 ROS 接口调试真机。

## 给 AI 助手的要求

只使用用户提供的 SSH 目标。不要猜测设备 ID 或网页来源，也不要读取 `board.env` 等板卡凭据；直连令牌用 `omo token` 查看。安装、启动和连接都不需要运行项目或授权启停步骤。

- **安装前**：一次问清缺少的用户名和地址、是否自定义设备 ID、是否自定义直连令牌；已明确的选择无需重问。
- **ROS 环境**：板卡上装有 ROS 时，安装命令加 `--ros-setup <绝对路径>`，给出机器人实际使用的 ROS 环境脚本（原厂工作区 `setup.bash`）；安装器不会自动查找。路径可以查看板卡上原厂 ROS 节点进程的环境变量（`CMAKE_PREFIX_PATH`、`AMENT_PREFIX_PATH`、`COLCON_PREFIX_PATH`）来确定，是否需要向用户确认由你判断。没传时装出的 OMO 只能做网页仿真，之后带 `--ros-setup` 重装即可。升级时省略 `--ros-setup` 沿用已记录的路径。不要改动用户会话里已有的 `OMO_ROS_SETUP`。详见第 1 步「ROS 环境」。
- **安装后**：通过 SSH 在板卡运行 `omo start` 启动 OMO，按「选择连接方式」的规则定下方式，把用户在 BotLab 中连接所需的信息交给用户。连接由用户在 BotLab 网页里完成，SSH 隧道命令也由用户在自己的终端里运行。
- **选择连接方式**：由你判断，判断不了时问用户。
  - 用**直连**：运行 BotLab 的电脑能访问板卡的私网 IPv4 地址，通常是电脑和板卡接在同一个局域网或 USB 网络上。用户只需在网页里填几项信息。
  - 用 **SSH 隧道**：电脑只能经 SSH 到达板卡，例如跨网段、经跳板机或 VPN，或板卡没有私网 IPv4 地址。直连被浏览器的本地网络权限拦下时也改用它。用户要在终端里运行一条命令并保持窗口打开。
  - 两种都可行、用户没有偏好时用直连。
- **SSH 隧道**：返回 WS 地址和完整的 SSH 命令。使用 BotLab 提示词中的实际来源，仅接受 HTTPS 或本机回环 HTTP 来源，保留协议、主机和非默认端口。若来源缺失或无效，请用户从网页复制第 2 条命令。
- **直连**：返回设备 ID、电脑能访问的 WS 地址和直连令牌。令牌默认是 `botworld`；安装时用了 `--token` 就是那一个；拿不准时在板卡运行 `omo token` 核对。

## 准备

**安装一次，连接时选择 SSH 隧道或局域网 / USB 直连。** 在打开 BotLab 的电脑上下载安装包，通过 SSH 传到板卡。板卡无需访问外网。电脑无需安装 OMO 或预先下载源码。把所有命令中的 `user@board.local` 换成板卡的 SSH 用户名和主机名或 IPv4 地址，不要在地址中附加密码或端口。

- 电脑需要 Python 3.8+、pip、ssh 和 scp。macOS 或 Linux 命令还使用 curl，Windows 命令使用 PowerShell 和 `py -3`。
- 板卡需支持 SSH，使用 x86_64 或 aarch64 Linux、glibc 2.17+、标准 CPython 3.8+（启用 GIL）、venv 和 systemd 用户服务。
- **板卡上**须提前备好 C++17 编译器 `c++`、匹配的 C++ 标准库和 Python 开发头文件 `Python.h`。使用 libstdc++ 9 或 10 时，[计算内核](install-release.md#执行内核)会调用 CPython 处理浮点转换。电脑无需安装编译器。
- glibc 2.17 是安装器的预检下限。实际要求取决于目标平台可用的二进制依赖包。Python 3.8 的 ARM64 离线包已在 glibc 2.31 对应的平台标签下验证下载。
- 安装和启动都经 SSH 执行。SSH 需要输入密码或确认主机指纹时，命令会在终端里询问。这时请用户在自己的终端里运行本文的命令。

请使用配套的 OMO 和 BotLab。新版「安装引导」第 2 步提供两种连接方式。已安装配套版本可跳到第 2 步。

## 1. 把 OMO 安装到板卡

如果 BotLab 给出的指南链接带版本标识（tag 或 40 位提交号），使用那一版。把下方下载地址中的 `?ref=main` 和 `/main/` 分别替换成 `?ref=版本标识` 和 `/版本标识/`，调用安装脚本时追加 `--revision 版本标识`。下载脚本和安装包必须使用同一版本。

在电脑的**空目录**中打开终端，按系统复制整段命令。首次安装默认生成设备 ID（`omo-` 后接 16 个随机十六进制字符）。如需自定义，在调用 Python 的那一行，将 SSH 参数写成 `user@board.local --device ID`。ID 限 1–64 个 ASCII 字母、数字、下划线或连字符，不能以 `-` 开头。升级时沿用原 ID，安装器会拒绝覆盖不同的 ID。板卡上装有 ROS 时，在调用 Python 的那一行再加 `--ros-setup /绝对路径/setup.bash`，给出机器人实际使用的 ROS 环境脚本，见下方「ROS 环境」。要自定义直连令牌时加 `--token 令牌`，见下方「直连令牌」。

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

安装器通过 SSH 预检板卡，在电脑上下载 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) 的指定版本（默认 `main`）和运行依赖（含 `cryptography`），传到板卡离线安装。板卡编译并验证必装的 [C++ 计算内核](install-release.md#执行内核)，通过后安装器再配置设备和 systemd 用户单元。ROS 1 和 ROS 2 收发扩展可选。首次安装不启动服务，也不启用登录自启。升级保留原自启设置，遇到正在使用的旧版会提示先停止服务。看到 `OMO installed` 后继续。

**ROS 环境**　板卡上装有 ROS 时，安装就要给出机器人实际使用的 ROS 环境脚本，即原厂工作区的 `setup.bash`：安装器不自动查找它，在安装命令后加 `--ros-setup /绝对路径/setup.bash`。真机调试要加载原厂消息包，OMO 服务靠这个脚本找到它们。路径向机器人厂商或现场确认；也可以在板卡上查看原厂 ROS 节点进程的环境变量（`CMAKE_PREFIX_PATH`、`AMENT_PREFIX_PATH`、`COLCON_PREFIX_PATH`），其中工作区结果空间下的 `setup.bash` 就是。没有 `/opt/ros`、原厂进程也不带这些变量时，板卡上没有 ROS，不必传。只给 `/opt/ros/<发行版>/setup.bash` 不够，它不含原厂消息包。网页 HIL 不需要 ROS。

安装器会先用这个脚本试加载 ROS：失败则中止，板卡不变；通过后记到 `~/.omo/runtime/ros.env`，之后的升级沿用，不必再传。没有传也没有记录时，装好的 OMO 只能做网页仿真；真机调试会提示无法加载消息类型，届时带 `--ros-setup` 重装一次。用户会话已为服务设置 `OMO_ROS_SETUP`（例如通过 `~/.config/environment.d`）时，安装器不改动它。在板卡运行 `omo status` 可查看已记录的环境。

**直连令牌**　直连令牌是 BotLab 经局域网或 USB 连接板卡时使用的凭据。不传 `--token` 时，首次安装的令牌是 `botworld`，升级则沿用板上已有的令牌。板卡所在网络里有其他人时，安装时用 `--token` 设一个自己的：1–128 个字母、数字或 `.`、`_`、`+`、`-`，以字母或数字开头。之后升级时带上不同的 `--token` 会替换它，这时需要先停止 OMO。`botworld` 是公开的默认值，知道它的人都能在同一网络上连接板卡、部署并运行代码。在板卡运行 `omo token` 可查看当前令牌，它不会启动服务，也不改变令牌。

安装器在板卡上创建 `~/.local/bin/omo`，链接到 `~/.omo/runtime/current/bin/omo`，不修改 shell 配置。重新登录后可使用 `omo`。若终端找不到命令，可直接运行 `~/.local/bin/omo status` 等命令，或在当前终端执行 `export PATH="$HOME/.local/bin:$PATH"`。

## 2. 启动 OMO 并把连接信息交给用户

安装后 OMO 处于停止状态。在电脑上通过 SSH 运行下面的命令，一次启动 OMO 并读出设备 ID、候选地址和直连令牌：

```bash
ssh user@board.local '~/.local/bin/omo start && ~/.local/bin/omo token'
```

`user@board.local` 换成板卡的 SSH 目标。`omo start` 按需启动服务，不启动项目，也不改变自启设置；OMO 已在运行时，它复用现有服务。用 SSH 隧道时不需要令牌，可以只运行 `~/.local/bin/omo start`。只想查看状态而不启动时，把 `start` 换成 `status`。

| 输出 | 含义 |
| --- | --- |
| `Device ID` | 设备 ID |
| `SSH gateway` | SSH 隧道用的 WS 地址，固定是 `ws://127.0.0.1:50060` |
| `Direct gateway candidates` | 直连可用的 WS 地址，每个对应板卡的一个私网 IPv4 地址 |
| `Direct token` | 直连令牌 |

两种方式共用同一个服务，可以随时换用另一种。按「给 AI 助手的要求」里的规则选一种。

### 局域网 / USB 直连

1. 从 `Direct gateway candidates` 中选一个运行 BotLab 的电脑能访问的地址，如 `ws://192.168.1.20:50060`。SSH 目标本身就是其中一个候选地址时，选它。候选地址只代表板卡网卡上现有的地址，其中可能有电脑访问不到的。能在电脑上执行命令时，可以确认该地址的 50060 端口可达，例如 `nc -z -w 2 192.168.1.20 50060`。确认不了时把候选地址都告诉用户。没有候选地址时改用 SSH 隧道。USB 需要提供网络接口。
2. 把下面三项交给用户：

   ```text
   设备 ID：   <Device ID>
   WS 地址：   ws://<板卡私网 IPv4 地址>:50060
   直连令牌：  <Direct token>
   ```

3. 请用户在 BotLab 打开「硬件 → 添加设备」，填写设备 ID 和 WS 地址，保存后点「连接」，并按浏览器提示允许访问本地网络。连接令牌一栏留空即可，默认就是 `botworld`；板卡的自定义令牌或更早版本安装器生成的随机令牌，要填 `Direct token` 显示的那一个。

令牌不会在网络上传输：网页和板卡用它派生密钥，在 `ws://` 上加密并认证消息。不要把令牌填进「使用旧版直连」，那条路径会明文发送令牌。

### SSH 隧道

1. 把下面这条命令完整交给用户，请用户在电脑的终端里运行并保持窗口打开：

   ```bash
   ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
   ```

   把 `user@board.local` 换成板卡的 SSH 目标，`--origin` 换成 BotLab 提示词中的网页来源，示例是 `https://botlab.enkeebot.com`。网页来源缺失或无效时，请用户从网页复制第 2 条命令。这条命令由用户运行：隧道必须在这个终端里一直开着，不要放到后台。
2. 同时把设备 ID 和 WS 地址 `ws://127.0.0.1:50060` 交给用户。命令运行后，终端会显示 `Device ID`、`Gateway` 和 `BotLab` 三行。请用户核对 `BotLab` 与浏览器当前网页一致，在「硬件 → 添加设备」填写 `Device ID` 和 `Gateway`，保存后点「连接」。

隧道把本机端口转发到板卡，并授权这一个网页来源，不需要直连令牌。只要这个终端保持打开，刷新同一网站后可以重新连接。

## 3. 连接之后

两种连接共用设备 ID、`~/botlab` 下的项目、运行记录、启停授权和设备锁。一次只允许一个控制连接。切换前停止任务，等板卡确认后断开原连接。

**HIL 也可能使真机运动。** 项目的 `lifecycle.on_start` 和 `on_stop` 在板上按顺序执行。若配置了阻尼，HIL 需要通过真机输出检查，并在正常结束且确认仿真停止后向真机关节发布阻尼指令。

**升级真机项目时请核对停止步骤。** OMO 按 `lifecycle.on_stop` 执行，不再自动调用 `io.services.stop`。若驱动需要显式失能，请在停止列表中声明相应命令。命令成功不能证明机器人已停稳。

- **只部署**　在「已部署项目」中部署当前项目或选择已有版本。单独部署不会启动控制器。
- **[网页 HIL](hil.md)**　在编辑或演示模式启动「运行」或「实时仿真」。BotLab 编译、部署并启动当前版本。板卡执行项目 Python 代码，网页负责物理仿真。暂停期间保持连接。切版或删除前，先停止并等板卡确认。
- **[真机调试](real-ros-port.md)**　真机标定和「真机运行」都可能使电机运动。两种连接都需要 ROS、当前会话的有效采集数据、适用的启停授权和本次动作确认。

**项目启停授权**　只对可信项目操作。首次使用[启停步骤](sim2real.md#板端控制权交接)或授权范围发生变化时，在 BotLab 核对设备、版本、命令和阻尼参数，勾选同意后点「保存授权」。保存不会启动项目。确认现场允许这些动作后再手动启动。项目授权保存在板卡上，关闭 SSH 只撤销这次网页连接授权。

**使用范围**　只在可信电脑、板卡和网页来源上使用。配对网站的同源脚本也能提交授权。SSH 会话按网页来源授权，本地进程可以伪造 `Origin`。持有直连令牌的人可以部署并运行代码，默认令牌 `botworld` 是公开的。板端自动生成并保留内部凭据，硬件凭据不会写入 BotLab 项目。请限制防火墙访问范围，避免将板卡端口转发到公网。

## 4. 常见问题

| 情况 | 处理方法 |
| --- | --- |
| 下载或安装失败 | 检查电脑能否访问 GitHub 和 Python 包索引。若找不到匹配的依赖包，核对板卡的 Python 版本、架构和 glibc。若 SSH 或 SCP 失败，先核对目标和登录权限。若提示缺少 venv 或 systemd 用户服务，请在板卡上补齐环境后再试。 |
| 计算内核构建失败 | 在板卡执行 `c++ --version` 核对工具链。找不到 `Python.h` 时补齐与 `python3` 匹配的开发头文件。若编译器报告缺少浮点字符转换支持，请升级 C++ 标准库和编译器，再重试第 1 步。 |
| `~/.local/bin/omo` 路径冲突 | 安装预检会提示冲突，保留原有文件或符号链接。请先确认其用途并解决冲突，再重试第 1 步。 |
| 电脑的 50060 端口已占用 | 核对已有隧道。若板卡和网页来源相同，直接点「连接」。若切换板卡或网页来源，先关闭自己原有的隧道，再从新网页复制第 2 条命令。保留未知进程。 |
| 板卡端口或服务冲突 | 在板卡上用 `ss -ltnp` 核对回环和板卡私网地址的 50060 端口，用 `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` 核对旧网关和 Agent。确认原服务用途和迁移安排后再处理，保留原配置和凭据。 |
| 直连失败 | 重新运行第 2 步的命令，核对设备 ID、WS 地址和 `Direct token`。更早版本安装器生成的随机令牌需要手动填入，留空会按 `botworld` 连接。确认电脑能访问该地址的 50060 端口，浏览器已允许访问本地网络，BotLab 页面是通过 HTTPS 或本机回环地址打开的。网卡地址变化后用 `omo status` 查看并更新 WS 地址。仍然连不上时改用 SSH 隧道。 |
| 想更换直连令牌 | 按下面「升级或提示 OMO 正在运行」一行先停止 OMO，再重做第 1 步并加 `--token 新令牌`，然后按第 2 步启动和连接。 |
| 旧版 `--direct` | 先停止旧版独立服务，再升级。旧版仅支持部署和仿真。`~/botlab-direct` 不会自动合并，请从可信工作区重新部署项目。 |
| 真机调试提示无法加载消息类型 | OMO 服务没有加载定义该消息的工作区。在板卡运行 `omo status` 查看已记录的 ROS 环境。没有或不对时，重做第 1 步并加 `--ros-setup 该工作区 setup.bash 的完整路径`。服务正在运行时先按下一行停止。 |
| 升级或提示 OMO 正在运行 | 旧版需按此流程重做一次第 1 步以更新连接脚本。先在网页停止项目并确认结束，断开连接。如有 SSH 隧道，在其终端按 Ctrl+C。在电脑运行 `ssh user@board.local 'systemctl --user stop omo-hil.target'`，再从空目录重做第 1 步，按第 2 步连接。 |
| 断开或重连 | 先在网页停止项目并确认结束，再断开设备。如使用 SSH，在隧道终端按 Ctrl+C 结束转发并撤销本次网页授权。断开连接不会主动停止服务。若服务已停止或 SSH 意外断开，只需重做第 2 步，重连后先核对上次运行状态。 |
| 未启用 linger | 退出最后一个登录会话后，系统可能停止用户服务。第 2 步会按需启动。需要免登录自启时，还需启用 `omo-hil.target` 的自启，并请板卡管理员为该账户启用 `loginctl enable-linger`。 |

## 更多资料

- [网页 HIL](hil.md)（含局域网和 USB 直连）与[直连协议](board-channel.md)
- [机型配置](sim2real.md)、[真机调试](real-ros-port.md)、[安装与发行](install-release.md)（依赖、离线部署、升级和回退）
- [通过 CLI 控制网页](control-assistant.md)、[Python SDK 与 CLI](sdk-cli.md)、[错误排查](error-guide.md)
- [文档索引](README.md)
