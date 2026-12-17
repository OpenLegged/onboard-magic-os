# BotLab Control CLI 部署 runbook（AI 助手专用）

> English version: [control-assistant.en.md](control-assistant.en.md)。两份内容同步维护，改其一必须改另一份。

本文件是 BotLab 网页版「CLI 控制」面板提示词的**目标文档**：面板提示词只需一句话指向本文件。
读者是用户委托的 AI 助手。按本文件执行即可把「CLI → 通用中间件 → 浏览器页面」链路跑通。

**目标**：让用户正在使用的 BotLab 网页（编辑器或托管页）连上本地通用中间件，
此后通过 `botlab control` 命令驱动页面里的机器人仿真。

## 0. 链路与前提

- 用户已有浏览器页面，浏览器侧**无需安装任何东西**；本地要安装的只有
  `botlab-python`（提供 `botlab` CLI 与通用中间件）。
- 中间件是**通用的**：`botlab control serve` 一条命令启动，不含任何项目代码。
  项目的能力声明（capabilities）、动作表与控制经验由**页面在配对时上报**，
  中间件按描述符构建——因此**不需要检出被控制项目的源码**。
- 中间件是 WS 服务端，浏览器作为客户端拨入，因此必须跑在用户本地（或用户可达的机器上）。
- 使用网页提示词中的 `--origin`，仅在缺失且无法从当前页面确定时询问用户。保留协议、主机和端口，去掉路径、查询参数和片段。
- 项目自带中间件（如 microduck 的 `python -m microduck_control serve`）仍受支持：
  按项目自己的说明启动即可，后续步骤不变；本文件默认走通用中间件。

## 1. 检查本地环境

此流程只连接电脑上的 CLI 和网页仿真，无需安装板卡服务或下载项目。从源码安装 OMO 时，pip 会编译必装的 [C++ 计算内核](install-release.md#执行内核)。请使用联网电脑，准备标准 CPython 3.8+（启用 GIL）、对应的开发头文件和 C++17 工具链。macOS 和 Linux 需能找到 `c++`。在一个空目录中开始，后续终端都进入同一目录。

已有本指南创建的 `.venv` 时，可用下方对应系统的 `botlab control --help` 检查命令是否可用。复用已安装环境可直接进入第 3 步。更新时先停用原服务，在新目录重新安装。

## 2. 安装 CLI 和中间件

从 [botlab-python 官方 GitHub 仓库](https://github.com/OpenLegged/botlab-python) 的 `main` 分支安装 `botlab-python[serve]`（`[serve]` 包含中间件所需的 aiohttp），无需安装 OMO 或下载浏览器运行时归档。使用独立虚拟环境，本机需 Python 3.10+ 与 git。

**macOS 或 Linux**

```bash
python3 -m venv .venv
.venv/bin/python -m pip install "botlab-python[serve] @ git+https://github.com/OpenLegged/botlab-python.git@main"
.venv/bin/botlab control --help
```

**Windows Developer PowerShell**

请准备 MSVC C++17 编译工具及匹配的 CPython 头文件和导入库（`libs`）。打开与 Python 架构一致的 Visual Studio Developer PowerShell，确认能找到 `cl.exe`。

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install "botlab-python[serve] @ git+https://github.com/OpenLegged/botlab-python.git@main"
.\.venv\Scripts\botlab.exe control --help
```

## 3. 启动中间件并配对

以下命令中的 `botlab` 表示刚安装的可执行文件。macOS 和 Linux 用 `.venv/bin/botlab`，Windows 用 `.\.venv\Scripts\botlab.exe`。启动目录用于发现实例，其他目录可用 `--project` 指向此目录。

1. 用提示词给出的页面来源替换示例地址，在终端 1 启动 `botlab control serve --port 8776 --origin "https://botlab.example.com"`，保持进程运行。服务默认只监听 `127.0.0.1`，只接受明确允许的来源。一个服务实例只配对一个浏览器运行实例。
2. 助手在同一目录的另一个终端执行 `botlab control connection --json`，**只回报 `websocket` 地址**。不要使用显示令牌的选项。
3. 引导用户在网页「手动安装」的「终端 2」步骤复制命令，由用户亲自在同一目录的私有终端执行 `botlab control connection --show-token --json`。用户将 WebSocket 地址与令牌直接填入「CLI 控制」面板，并点击「连接并启用外部控制」。配对本身不会驱动仿真动作。

## 4. 验证

```bash
botlab control state --json
```

`connected` 与 `external_enabled` 均为 `true`、`run_state` 为 `running`、`ready` 为
`true` 时链路就绪。`ready=false` 常见于页面隐藏或仿真暂停——保留配对，恢复后即可发令。

## 5. 控制规则（接管后）

1. 控制前先拉项目经验与能力表（均由页面上报）：
   `botlab control experience --json` 与 `botlab control capabilities --json`；
   经验记录实测参数（如触发行走的最低速度）与坑，capabilities 声明不含这些。
2. 每个动作：读 `state` → 发命令 → `wait --id` 直到 `terminal:true` → 核对物理反馈，
   再发下一条。
3. 工具输出解析失败不等于命令未执行：先查 `state` 的 `active_command_id`，
   确认未接受后才可重发。
4. 参数按 `capabilities` 声明的范围发送；动作别名来自页面声明，通用 CLI 不内置；
   定时移动不是精确导航，实际效果以位置与姿态反馈为准。
5. 网络超时只表示结果未知：先 `wait` 原请求，必要时对同一 request-id 显式 `retry`；
   新的运动决定用新 ID。
6. 退出码：`0` 为请求成功（含 `pending`）、`2` 为请求/连接错误、`3` 为任务失败/取消/过期。

## 6. 安全规则

助手不代查令牌，不要求用户把令牌或含令牌的输出发到聊天中。真实令牌不得写入命令行、
日志或提交。中间件自行管理临时配对文件，勿读取或复制。请求收据目录（默认
`~/.local/state/botlab/control/receipts/`）保持 0700/0600，不复制进项目日志，也不要
删除收据来绕过冲突。

## 7. 出错纪律

先遮盖报错中的令牌，再分析根因，不盲目换端口或重装。已知坑速查：

- 浏览器面板连不上、中间件日志显示 origin 拒绝 → 缺 `--origin`，按第 3 步补页面 origin；
- `state` 显示 `connected:false` → 用户尚未在面板完成配对，重新走第 3 步交付流程；
- `capabilities` / `experience` / 发令返回 `no_project_paired` → 页面还没配对上报描述符，
  或页面过旧不支持下发；确认用户用的是新版页面并重新连接；
- `serve` 报 `missing_dependency` → 按第 2 步检查虚拟环境和 `[serve]` 依赖；
- 中间件重启后旧命令全部被拒 → 实例身份（instance_id）已更换，属预期；重新配对即可，
  不要重放旧 session / episode / request ID；
- 端口相关报错 → 用 `lsof -nP -iTCP:8776` 或 PowerShell 的 `Get-NetTCPConnection -LocalPort 8776` 查占用，不要直接换端口。

协议与托管背景见 [control-protocol.md](control-protocol.md) 与 [control-hosting.md](control-hosting.md)。
