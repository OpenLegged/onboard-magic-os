# OMO 使用帮助（AI 助手专用）

[English](omo-assistant.en.md)

> BotLab「安装引导」中的 AI 提示词指向本文。请按下文安装并启动 OMO，把连接信息交给用户，由用户在 BotLab 中连接。连接后可以部署项目、运行网页 HIL 和调试真机。各主题的细节见文末「更多资料」。

OMO 把 BotLab 项目部署到 Linux 板卡上，运行项目的控制器、控制图和模型。板卡安装一次后，可以只部署项目、运行网页 HIL，也可以按项目的 `config/sim2real.yaml` 连接原厂 ROS 接口调试真机。

## 给 AI 助手的要求

只使用用户提供的 SSH 目标。不要猜测已安装设备的 ID 或网页来源。不要读取 `board.env`、`direct.token` 等凭据文件。自定义或旧版令牌默认由用户在自己的终端运行 `omo token` 核对并直接填入 BotLab。用户明确要求代查或交付令牌时，才在板卡运行 `omo token`，仅私下交给该用户。不要把令牌写入项目或日志。安装、启动和连接都不需要运行项目或授权启停步骤。

- **安装前**　使用提示词中填写的板卡 IP 或主机名及 SSH 用户名，组成 `用户名@地址`。将空白和「【待填写】」视为未提供。一次问清缺少的 SSH 信息和是否自定义直连令牌。已明确的选择无需重问。机器人名称可留空，供识别机型或取名参考，不直接用作 SSH 地址或覆盖现有设备 ID。
- **设备 ID**　首次安装默认使用 `omo`。BotLab 会按当前硬件列表从 `omo`、`omo-1`、`omo-2` 依次选取第一个未用的 ID。提示词带有建议 ID 时，优先用该值。你也可以根据已确认的真机型号、板卡名称或用途取一个容易辨认的 ID，例如 `go2-lab` 或 `rdk-x5`。用户指定了 ID 就按用户的要求，不必专门追问名称。升级或重装已有设备时保留板卡原 ID；用户明确要求更换时才加 `--device 新ID`，服务运行中要先停止。
- **ROS 环境**：板卡上装有 ROS 时，安装命令加 `--ros-setup <绝对路径>`，给出机器人实际使用的 ROS 环境脚本（原厂工作区 `setup.bash`）；安装器不会自动查找。路径可以查看板卡上原厂 ROS 节点进程的环境变量（`CMAKE_PREFIX_PATH`、`AMENT_PREFIX_PATH`、`COLCON_PREFIX_PATH`）来确定，是否需要向用户确认由你判断。没传时装出的 OMO 只能做网页仿真，之后带 `--ros-setup` 重装即可。升级时省略 `--ros-setup` 沿用已记录的路径。不要改动用户会话里已有的 `OMO_ROS_SETUP`。详见第 1 步「ROS 环境」。
- **安装后默认直连并启用开机自启**　通过 SSH 运行 `omo start --autostart`，按第 2 步核对结果，再给出设备 ID 和电脑可达的局域网或 USB 网络 WS 地址。请用户在 BotLab 中连接。新设备的「连接令牌」已预填 `botworld`。使用自定义或旧版令牌时，请用户替换预填值。无需让用户选择连接方式或运行隧道命令。
- **仅在直连地址或端口不可达，或用户明确要求时使用 SSH 隧道**　确认 SSH 允许端口转发后，按第 2 步的备用流程提供命令，用户在自己的终端运行并保持窗口打开。若浏览器拒绝访问，请先检查 BotLab 的网站设置并重试。

## 准备

**通过 SSH 安装一次，之后默认通过局域网或 USB 网络直连。** 在打开 BotLab 的电脑上下载安装包，通过 SSH 传到板卡。板卡无需访问外网。电脑无需安装 OMO 或预先下载源码。把所有命令中的 `user@board.local` 换成板卡的 SSH 用户名和主机名或 IPv4 地址，不要在地址中附加密码或端口。

- 电脑需要 Python 3.8+、pip、ssh 和 scp。macOS 或 Linux 命令还使用 curl，Windows 命令使用 PowerShell 和 `py -3`。
- 板卡需支持 SSH，使用 x86_64 或 aarch64 Linux、glibc 2.17+、标准 CPython 3.8+（启用 GIL）、venv 和 systemd 用户服务。
- 板卡无需 C++ 编译器：OMO 是纯 Python。仅当要使用可选的 ROS 1 或 ROS 2 收发扩展时，板卡才需要 `c++` 与匹配的 Python 开发头文件 `Python.h`，缺少时安装器跳过扩展。
- glibc 2.17 是安装器的预检下限。实际要求取决于目标平台可用的二进制依赖包。Python 3.8 的 ARM64 离线包已在 glibc 2.31 对应的平台标签下验证下载。
- 安装和启动都经 SSH 执行。SSH 需要输入密码或确认主机指纹时，命令会在终端里询问。这时请用户在自己的终端里运行本文的命令。

请使用配套的 OMO 和 BotLab。已安装配套版本可跳到第 2 步。

## 1. 把 OMO 安装到板卡

如果 BotLab 给出的指南链接带版本标识（tag 或 40 位提交号），使用那一版。把下方下载地址中的 `?ref=main` 和 `/main/` 分别替换成 `?ref=版本标识` 和 `/版本标识/`，调用安装脚本时追加 `--revision 版本标识`。下载脚本和安装包必须使用同一版本。

在电脑的**空目录**中打开终端，按系统复制整段命令。运行前按以下规则调整调用 Python 的那一行。

- 首次安装时，示例中的 `--device omo` 指定默认设备 ID。若选择了其他 ID，请替换 `omo`。ID 限 1–64 个 ASCII 字母、数字、下划线或连字符，不能以 `-` 开头。首次安装省略 `--device` 会触发安装器的随机命名。
- 升级或重装时去掉 `--device omo`，让安装器沿用板卡记录的 ID。可用 `omo status` 核对。要换 ID 时传 `--device 新ID`：内部凭据、直连令牌和 `~/botlab` 不变，BotLab「添加设备」里保存的旧条目要按新 ID 重新添加。服务在运行时安装器会拒绝改 ID，先按「常见问题」停止服务再重跑。
- 板卡装有 ROS 时追加 `--ros-setup /绝对路径/setup.bash`，给出机器人实际使用的 ROS 环境脚本，见下方「ROS 环境」。要自定义直连令牌时追加 `--token 令牌`，见下方「直连令牌」。

命令先从 GitHub Contents API 下载安装脚本，失败或超时后改从 raw 地址下载。下载成功后只运行一次安装器。

**macOS 或 Linux**

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local --device omo
```

**Windows PowerShell**

```powershell
& {
  $params = @{ UseBasicParsing=$true; TimeoutSec=30; OutFile='install_board.py'; ErrorAction='Stop' }
  try { Invoke-WebRequest @params -Headers @{ Accept='application/vnd.github.raw+json' } -Uri 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' }
  catch { Invoke-WebRequest @params -Uri 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py' }
  py -3 install_board.py user@board.local --device omo
}
```

安装器通过 SSH 预检板卡，在电脑上下载 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) 的指定版本（默认 `main`）和运行依赖（含 `cryptography`），传到板卡离线安装。板卡不编译计算内核；如检测到 ROS 环境，会编译并验证可选的 ROS 1 和 ROS 2 收发扩展，通过后安装器再配置设备和 systemd 用户单元。首次安装不启动服务，也不启用登录自启。升级保留原自启设置；服务在运行时，安装器先自动停止它（正在运行的会话随之结束），再替换单元，同版本重装且单元未变时不停止。停止失败或超时则中止安装，旧版本保持可用。看到 `OMO installed` 后继续。

**ROS 环境**　板卡上装有 ROS 时，安装就要给出机器人实际使用的 ROS 环境脚本，即原厂工作区的 `setup.bash`：安装器不自动查找它，在安装命令后加 `--ros-setup /绝对路径/setup.bash`。真机调试要加载原厂消息包，OMO 服务靠这个脚本找到它们。路径向机器人厂商或现场确认；也可以在板卡上查看原厂 ROS 节点进程的环境变量（`CMAKE_PREFIX_PATH`、`AMENT_PREFIX_PATH`、`COLCON_PREFIX_PATH`），其中工作区结果空间下的 `setup.bash` 就是。没有 `/opt/ros`、原厂进程也不带这些变量时，板卡上没有 ROS，不必传。只给 `/opt/ros/<发行版>/setup.bash` 不够，它不含原厂消息包。网页 HIL 不需要 ROS。

安装器会先用这个脚本试加载 ROS：失败则中止，板卡不变；通过后记到 `~/.omo/runtime/ros.env`，之后的升级沿用，不必再传。没有传也没有记录时，装好的 OMO 只能做网页仿真；真机调试会提示无法加载消息类型，届时带 `--ros-setup` 重装一次。用户会话已为服务设置 `OMO_ROS_SETUP`（例如通过 `~/.config/environment.d`）时，安装器不改动它。在板卡运行 `omo status` 可查看已记录的环境。

**直连令牌**　首次安装未指定 `--token` 时，板卡使用公开默认值 `botworld`。能访问板卡且知道令牌的人可以连接、部署和运行代码。在共享网络上，请用户在自己的终端通过安装参数 `--token` 设置自定义令牌。令牌长 1–128 个字符，以英文字母或数字开头，其余字符可以是英文字母、数字或 `.`、`_`、`+`、`-`。

升级时默认沿用板卡原有令牌。如需更换，请先停止 OMO，再用 `--token` 指定新值。用户可在板卡终端运行 `omo token` 查看当前令牌。此命令不会启动服务或更改令牌。

安装器在板卡上创建 `~/.local/bin/omo`，链接到 `~/.omo/runtime/current/bin/omo`，不修改 shell 配置。重新登录后可使用 `omo`。若终端找不到命令，可直接运行 `~/.local/bin/omo status` 等命令，或在当前终端执行 `export PATH="$HOME/.local/bin:$PATH"`。

## 2. 启动 OMO 并把连接信息交给用户

在电脑上执行以下命令，使用安装 OMO 的板卡账号。默认让 OMO 在最后一个 SSH 会话关闭后继续运行，并在板卡重启后免登录启动。开机只启动 OMO 服务，不会自动运行项目。

```bash
ssh user@board.local '~/.local/bin/omo start --autostart'
```

`--autostart` 需要启用 linger 时先尝试 `loginctl --no-ask-password enable-linger`，权限不足时仅为这一步尝试 `sudo -n`。整个过程不会提示输入或读取 sudo 密码。两次都无权启用时，按文末说明请用户或管理员授权。

**核对结果**　命令成功退出，且输出包含 `OMO: running`、`Linger: yes`、`omo-hil.target: enabled` 和 `Boot autostart: yes`，才可告诉用户常驻和开机自启已配置。若退出码非零，即使看到 `running` 也要按文末排错。可用 `omo status` 只读核对。

请告知用户，linger 会让该账号的 systemd 用户管理器在无人登录时也运行，影响该账号的其他用户服务。默认令牌 `botworld` 是公开的，共享网络请在第 1 步设置自定义令牌。若用户只想启动服务并保留现有设置，使用 `omo start`。未启用 linger 时，最后一个登录会话结束后服务可能停止。

### 默认通过局域网或 USB 网络直连

1. 读取 `Device ID`。在 `Direct gateway candidates` 中选一个运行 BotLab 的电脑能访问的 WS 地址，如 `ws://192.168.1.20:50060`。优先选与 SSH 目标 IP 一致的地址。USB 需要提供网络接口。能在电脑上执行命令时，可用 `nc -z -w 2 192.168.1.20 50060` 等命令检查实际候选地址的端口。无法核实时列出候选地址供用户尝试。直连时不用 `SSH gateway` 的回环地址。
2. 把启动命令返回的实际设备 ID 和选好的 WS 地址交给用户。请用户打开 BotLab「硬件 → 添加设备」，核对预填的 ID 并填写 WS 地址。若板卡 ID 与预填值不同，请用板卡的实际 ID 替换。
3. 新设备的「连接令牌」已预填 `botworld`。首次安装未指定 `--token` 时保留预填值。升级未指定 `--token` 时沿用板卡原有令牌。若使用自定义令牌或旧版安装器生成的随机令牌，请用户用实际令牌替换预填值。拿不准时，请用户在板卡终端运行 `omo token`，将 `Direct token` 的值直接填入网页。
4. 保存新设备。空闲时 BotLab 会自动发起直连，若未自动连接，请点「连接」。按浏览器提示允许访问本地网络。网页和板卡用令牌派生密钥，在 `ws://` 上加密并认证消息，直连握手不会传输令牌。

### 备用方式（SSH 隧道）

当前 BotLab 通过 WS 直连，已移除 SSH 隧道入口。以下步骤仅适用于仍支持隧道的客户端。请先确认板端 `board_services.py connect --help` 列出 `--autostart`。

1. 在直连失败对话框中，请用户点「使用 SSH 隧道连接」，填写板卡 SSH 地址（如 `user@board.local`）生成命令。也可以在「安装引导」中展开「手动安装」，填好板卡 SSH 地址，再展开「SSH 隧道选项」获取命令。
2. 提供完整的隧道命令，请用户在电脑的终端运行并保持窗口打开。

   ```bash
   ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --autostart --origin https://botlab.enkeebot.com'
   ```

   把 `user@board.local` 换成板卡的 SSH 目标，`--origin` 的值换成 BotLab 提示词中的实际网页来源。仅接受 HTTPS 或本机回环 HTTP 来源，只保留协议、主机和非默认端口。若来源缺失或无效，请用户从当前网页「手动安装」里的「SSH 隧道选项」复制命令，不要沿用示例来源。隧道须在终端前台运行。命令在板上运行 `board_services.py connect --autostart`：按 `omo start --autostart` 的做法启动服务、启用常驻和开机自启，核实通过后才授权当前网页来源，输出含 `Boot autostart: yes` 和 `BotLab: <网页来源>`。自启配不好时命令以非零退出，报错与 `omo start --autostart` 一致，此时不授权网页，按文末常见问题处理后重试。只想先连上板卡排查时去掉 `--autostart`：不改自启设置，服务在退出登录后可能停止。
3. 给出设备 ID 和 WS 地址 `ws://127.0.0.1:50060`。请用户核对终端中的 `Device ID` 和 `Gateway`，确认 `BotLab` 与当前网页来源一致。
4. 在直连失败对话框中点「保存 SSH 地址并连接」。BotLab 会把该设备的 WS 地址改为 `ws://127.0.0.1:50060` 并发起连接。也可在添加或编辑设备时手动填写该地址，保存后按需点「连接」。
5. 若浏览器提示，请允许 BotLab 访问本机回环地址（`127.0.0.1`）。

隧道把本机端口转发到板卡。终端命令在板卡上授权当前网页来源，浏览器的访问权限需单独授予。只要这个终端保持打开，刷新同一网站后可以重新连接。

## 3. 连接之后

两种连接共用设备 ID、`~/botlab` 下的项目、运行记录、启停授权和设备锁。电脑和手机可同时直连，至少一端须支持双端协议。使用 SSH 隧道时先连接电脑。空闲时任一端都能发起运行，运行中只有启动方能操作和停止，另一端可继续观测。启动方掉线时等待板端完成停机和恢复，之后再手动启动。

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
| `~/.local/bin/omo` 路径冲突 | 安装预检会提示冲突，保留原有文件或符号链接。请先确认其用途并解决冲突，再重试第 1 步。 |
| 开启 SSH 隧道时电脑的 50060 端口已占用 | 核对已有隧道。若板卡和网页来源相同，直接点「连接」。若切换板卡或网页来源，先关闭自己原有的隧道，再按新网页来源更新命令。保留未知进程。 |
| 板卡端口或服务冲突 | 在板卡上用 `ss -ltnp` 核对回环和板卡私网地址的 50060 端口，用 `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` 核对旧网关和 Agent。确认原服务用途和迁移安排后再处理，保留原配置和凭据。 |
| 浏览器拒绝访问 | 先在浏览器中打开 BotLab 的网站设置，检查并允许相应访问后重试。直连和隧道都可能触发权限提示。浏览器可能分别管理本地网络和本机回环地址的权限，切换隧道不会自动授予权限。 |
| 直连失败 | 重新运行第 2 步的启动命令，核对设备 ID 和 WS 地址。请用户在自己的终端用 `omo token` 核对连接令牌，自定义或旧版令牌需要替换预填的 `botworld`。确认 BotLab 页面通过 HTTPS 或本机回环地址打开。网卡地址变化后用 `omo status` 查看并更新 WS 地址。若电脑无法访问板卡私网地址的 `50060` 端口，但 SSH 允许端口转发，可选「使用 SSH 隧道连接」。 |
| 想更换直连令牌 | 按下方 SSH 升级说明先停止 OMO，再重做第 1 步并加 `--token 新令牌`，然后按第 2 步启动和连接。 |
| 真机调试提示无法加载消息类型 | OMO 服务没有加载定义该消息的工作区。在板卡运行 `omo status` 查看已记录的 ROS 环境。没有或不对时，重做第 1 步并加 `--ros-setup 该工作区 setup.bash 的完整路径`，安装器会停止运行中的服务；完成后按第 2 步重新启动并连接。 |
| 升级 OMO | 先停止任务。在 BotLab 的设备详情中展开「升级 OMO」，按提示在联网电脑上制作升级包，再选择该文件上传安装。上传走已有的 WS 直连，无需 SSH。完成后重新连接查看结果。新版无法安装或启动时，板卡自动恢复原版本。设备详情中没有该入口时，按下一行经 SSH 升级一次。Rockchip 板卡的打包命令带 `--accelerator rknn`，升级包连同 NPU 推理库一起装上或更新（约 409 MB）；旧版 OMO 对这种包报 `unsupported upgrade package format 2`，同样先按下一行经 SSH 升级一次。 |
| 经 SSH 升级或提示 OMO 正在运行 | 先在网页停止项目并确认结束，断开连接；如有 SSH 隧道，在其终端按 Ctrl+C。从空目录重做第 1 步：安装器会自动停止运行中的服务，装完后按第 2 步重新启动并连接。改设备 ID 时安装器不会自动停止，先在电脑运行 `ssh user@board.local 'systemctl --user stop omo-hil.target'`，再带 `--device 新ID` 重做第 1 步。旧版安装器提示 `OMO is active` 时同样先手动停止。 |
| 断开或重连 | 先在网页停止项目并确认结束，再断开设备。如使用 SSH，在隧道终端按 Ctrl+C 结束转发并撤销本次网页授权。断开连接不会主动停止服务。若服务已停止或 SSH 意外断开，只需重做第 2 步，重连后先核对上次运行状态。 |
| 无权启用 linger | 请用户以安装 OMO 的账号在板卡终端运行 `sudo loginctl enable-linger "$(id -u)"`，再运行 `~/.local/bin/omo start --autostart`（隧道命令带 `--autostart` 时重新执行该命令即可）并按第 2 步核对。仅前一条命令使用 sudo。没有 sudo 权限时，请管理员为该账号启用 linger。 |
| 旧版不识别 `--autostart` | 已有 `omo-hil.target` 和 `omo start` 时无需升级。以安装账号在板卡运行 `loginctl enable-linger "$(id -u)"`（权限不足时请管理员启用），再运行 `systemctl --user enable omo-hil.target && ~/.local/bin/omo start`。确认服务已运行，且 `loginctl show-user "$(id -u)" -p Linger` 返回 `Linger=yes`、`systemctl --user is-enabled omo-hil.target` 返回 `enabled`。 |

## 更多资料

- [网页 HIL](hil.md)（含局域网和 USB 直连）与[直连协议](board-channel.md)
- [机型配置](sim2real.md)、[真机调试](real-ros-port.md)、[安装与发行](install-release.md)（依赖、离线部署、升级和回退）
- [通过 CLI 控制网页](control-assistant.md)、[Python SDK 与 CLI](sdk-cli.md)、[错误排查](error-guide.md)
- [文档索引](README.md)
