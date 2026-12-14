# Onboard Magic OS (OMO)

OMO 在开发板上部署、运行和调试 BotLab 项目。当前默认运行目标是 **HIL**。板卡执行完整控制器，BotLab 网页推进物理仿真。通用仿真节点不依赖原厂 ROS 接口、机型 YAML 或实体机器人。在配套 BotLab 中选择[真机调试](docs/real-ros-port.md)，可分别启动只读采集、关节标定或项目运行。机型接口和保护条件由项目的 `config/sim2real.yaml` 提供。实机输出仍需现场验证。

## 两步连接 BotLab 网页与板卡

[OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os)直接从 `main` 分支发布。以下两步都在打开 BotLab 网页的电脑上执行。电脑负责下载，板卡无需访问外网。命令中的 `user@board.local` 代表板卡的 SSH 用户名和主机名或 IPv4 地址。

**1. 在电脑的空目录中安装到板卡。** 以下适用于 macOS 和 Linux。Windows PowerShell 命令、系统要求与故障排查见[板卡安装指南](docs/hil-assistant.md)，另有 [English guide](docs/hil-assistant.en.md)。

第 1 步只安装或升级 OMO，配置设备和 systemd 用户单元。首次安装不启动服务，也不启用登录自启。升级保留原自启设置，不会停止运行中的服务。旧版用户请按[升级流程](docs/install-release.md#由板卡安装器管理的服务)重做一次第 1 步，更新连接脚本。

首次安装默认生成设备 ID（`omo-` 后接 16 个随机十六进制字符）。如需自定义，在命令末尾加 `--device ID`。升级时沿用原 ID 和板端自动生成的内部凭据。

```bash
curl -fsSL https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py -o install_board.py && python3 install_board.py user@board.local
```

**2. 看到 `OMO installed` 后，启动所需服务并连接 BotLab。** 在「硬件 → 添加设备 → 安装引导」的手动安装区填写 SSH 地址，复制第 2 条命令到电脑终端执行，使用期间保持终端打开。引导会自动填入当前网页的 `--origin`。以下是官网示例。

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

这条命令建立 SSH 转发，检查并按需启动 OMO 服务，确认网关就绪后授权当前网页。它不会重启已有服务或运行项目。若服务已停止，下次连接只需重做第 2 步。

回到「添加设备」，只填终端显示的设备 ID 和网关地址（默认 `ws://127.0.0.1:50060`），保存后点「连接」。SSH 会话保持期间，刷新同一网站后也能重连。按 Ctrl+C 结束转发并撤销本次网页连接授权，不主动停止服务。

硬件凭据不会写入项目。网页来源校验会拦截其他网站的浏览器请求，但本地进程可以伪造 `Origin`，请只在可信电脑和板卡上使用。

**HIL 也可能使真机运动。** 项目启停命令在板上执行。若配置了阻尼，OMO 会在启动前检查真机输出配置，在正常结束并确认仿真停止后向真机关节发布阻尼指令。

连接后打开可信项目，点击顶部「运行」。BotLab 会自动编译、部署，再在板卡运行标有「当前版本」的控制器。板卡会执行项目 Python 代码。在「已部署项目」中可以切换版本，也可以点「部署当前项目」直接编译并部署工作区修改。单独部署不会启动控制器。详见[部署与切换版本](docs/install-release.md#部署与切换版本)。

网页每收到一条有效控制指令就推进一个项目控制周期，并把新状态发回板卡。等待指令时仿真时间保持不变，运行时长不设上限。打开「指标」可比较实际与目标控制频率、板端计算与闭环耗时，详见[网页 HIL 计时](docs/s1-config-and-lifecycle.md#网页-hil-与离线仿真)。点击「停止」后请等设备确认，再切版或重新运行。项目执行完毕、通信超时或故障也会结束运行。

板卡安装器会在工具链可用时离线编译 [C++ 执行内核](docs/install-release.md#执行内核)，加速控制图调度、常用算子与通信处理。项目文件和 HIL 操作步骤保持不变。

## 其他使用场景

- **用 CLI 控制已打开的网页**　按[CLI 控制指南](docs/control-assistant.md)在电脑上安装 `[serve]` 依赖并单独配对。此流程无需板卡或浏览器运行时归档。
- **运行环境**　`omo serve --device ID` 自动选用 ROS 2，未配置 ROS 的电脑使用本地进程通道。`omo serve` 不带设备 ID 时使用本地通道，`omo ros serve` 要求 ROS 2。见[进阶安装、手动连接与回退](docs/install-release.md)。
- **查看设计与验证范围**　见[目标架构](docs/omo-architecture.md)、[实施计划及验证记录](docs/omo-implementation-plan.md#验证记录)和[配置与运行契约](docs/s1-config-and-lifecycle.md)。现场记录见 [Q1 机载调查](docs/s0-q1-onboard-survey.md)。

同一个 `onboard-magic-os` wheel 提供 `omo`、`botlab`、`botlab-agent` 和 `botlab-hil-gateway`。已有项目继续使用 `from botlab import ...`。请用独立的 Python 3.10+ 环境安装，避免与旧的 `botlab-python` 同时写入 `botlab/`。

## 网页 HIL 与离线仿真

网页仿真和 HIL 共用 BotLab 的[单步控制器输入输出](src/botlab/_control.py)。网页把同一拍的观测和输入交给本地控制器或 OMO，拿到 `ctrl`、`substepPd` 或两者的组合后，用同一段代码推进物理。项目定义的动态增益随目标一起传递。OMO 不另算力矩或重建仿真状态。

在 ROS 2 上，HIL 和真机调试共用[话题收发代码](src/omo/ros/endpoints.py)。每次 HIL 运行由[通用仿真节点](src/omo/ros/managed.py)与板端控制器通过独立命名空间通信。真机调试按项目 YAML 收发原厂消息，无需额外的机型适配节点。

启动时，OMO 从控制图自动收集观测依赖。网页保留完整场景，按控制周期回传机器人状态、已声明的项目参数和观测节点需要的结果。相机、地形扫描、接触和场景物体都由网页采样。修改参数面板后，控制器从后续状态帧读取新值，无需重新部署。

单机器人和多机器人项目都可以用控制图运行网页 HIL。把 `robot.body_position("ball")` 等观测信号接到模型或 `compute(...)` 计算节点即可。多名球员可以共享每拍的比赛决策，各自保留策略历史和动作输出。摆球、复位等场景效果由网页的 `scene.py` 执行。详见[多机器人控制图](docs/project-setup.md#多机器人控制图)。

HIL 支持控制图和使用观测快照的自定义 `Controller.step`，也支持动作回调和参数触发的重置。直接操作本机物理引擎的钩子不属于远程控制接口。网页和 OMO 须同时采用[网页 HIL 协议 v3](docs/s1-config-and-lifecycle.md#网页-hil-与离线仿真)。本机 `omo sim` 用于离线验证关节接口，另有执行器要求。

离线检查可信项目可用 `omo sim PROJECT --seconds 1`。它使用本机 MuJoCo，适合验证机型接口。两种仿真的[指令模式和适用条件](docs/s1-config-and-lifecycle.md#网页-hil-与离线仿真)有所不同。

## 仿真与真机配置随 BotLab 项目保存

项目在 `config/sim2real.yaml` 的 `lifecycle.on_start` 和 `lifecycle.on_stop` 中分别声明启动和停止步骤。HIL、真机标定和真机项目按清单顺序执行。OMO 不推断原厂程序之前是否运行。普通 HIL 可省略 `lifecycle`，纯网页仿真和离线回放不执行这些步骤。

首次使用或配置变更时，在 BotLab 核对可信项目的[启停步骤](docs/s1-config-and-lifecycle.md#板端控制权交接)，勾选并点「保存授权」。保存不会启动项目。确认现场允许这些动作后再点一次「运行」。

- [`config/runtime.yaml`](examples/arm/config/runtime.yaml) 保存项目名、策略频率和物理频率。控制器可读取 `transition_s` 设置起始过渡。OMO 的 `CompiledProject` 在仿真与实测回放中共用可选的 `gravity_guard`。
- [`*.preset.yaml`](examples/arm/arm.preset.yaml) 保存关节名称与顺序、默认姿态、增益、位置范围和转速限矩曲线。控制器通过 `Robot(..., preset=...)` 选用预设。
- [`config/sim2real.yaml`](examples/arm/config/sim2real.yaml) 保存 HIL 与真机共用的启停步骤，也供真机适配与实测回放使用。`robot.model` 声明型号，`robot.preset` 可显式引用同一预设。原厂接口、关节映射、设备限制、保护和单机标定保存在这份清单中。`io.joint_command.effort_mode` 只决定位置 PD 指令的真机力矩字段。

绑定 `robot.preset` 后，清单禁止出现 `conditioning` 和 `simulation`。以 Q1 Boxing 为例，仿真和设备回放共用控制器。控制器从复位首帧关节角开始过渡，在每个策略帧按预设的 `torqueSpeed` 限制 PD 目标角。发送器重发时沿用该目标。若目标超出单机显式指定的范围，设备侧会拒绝指令。

本地 `omo sim` 和 BotLab 原生仿真还会在每个物理步按曲线限矩。网页由浏览器推进物理。硬件执行端的限矩行为需另行核实。未绑定预设的旧清单仍支持独立的 `conditioning`，迁移方法见[转速与力矩限制](docs/s1-config-and-lifecycle.md#23-转速与力矩限制)。

**真机调试按操作检查配置。** 在工具箱中开始「数据采集」只读设备。做「关节标定」时，传感器只需提供关节反馈，没有完整标定也能在当前设备的传感器坐标下测试。保持增益默认取预设的 `kp` 和 `kd`。顶栏「运行」执行真机策略，需要关节与 IMU 数据，以及匹配当前设备的完整标定。两种输出都要检查指令接口、关节限制、控制权和启停配置。详见[真机调试与停止流程](docs/real-ros-port.md)。

用 `omo adapter check PROJECT` 校验整份真机清单，`omo adapter list-io PROJECT` 离线查看预期端点。也可以传入项目内 `config/sim2real.yaml` 的路径。这些命令不会启动硬件输出。整份清单有 `pending` 字段时，BotLab 仍会分别判断哪些操作可用。详见[空白模板](docs/config/sim2real.yaml)与[检查和回放说明](docs/s1-config-and-lifecycle.md#22-只读发现采样与回放)。

## BotLab Python SDK and CLI

BotLab's Python SDK and command-line interface. Declare robot projects with
`project()`, `Robot`, `Model`, `Sensor`, `Motion`, and `Scene` in
`controller.py`, express control logic as composable signals, and run them
in the browser with one command — MuJoCo WASM physics and ONNX Runtime Web
inference. Native CPython execution is available with `--native`.

```bash
# In a clean Python 3.10+ virtual environment on the computer
python -m pip install "onboard-magic-os @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
# Prepare the matching browser runtime as described under Browser runtime.
cd my-robot-project
botlab run
```

`botlab run` (the default) is the live editor debug loop: it serves the
complete BotLab editor — the same web UI as the platform, not a
stripped-down release page — with the project tree, Monaco editor, Console,
Watch, and Metrics panels, and the browser itself executes the project
(MuJoCo WASM + ONNX Runtime Web):

1. Import `controller.py` and collect the project declarations, including
   resources, parameters, and runtime frequencies.
2. Start a local static server and open the browser. The Vite-style startup
   banner prints a clickable `Local` link; browser runs bind to `127.0.0.1`
   by default. Use `--host 0.0.0.0` for ordinary LAN access (HIL is disabled).

The editor opens at `/`. Its localized `index.html` includes the
`window.BOTLAB_LOCAL_PROJECT` flag, so it loads the current directory from
`/local-project.json` without adding parameters to the URL, then executes
`main.py` in the browser and compiles the `PolicyController` signal
expressions into a control plan. There is no embed player in a local run:
`/embed.html` answers 404 (preview a published package with
`botlab build --site`).

In the debug loop, edit the source and refresh the page — the editor rereads
the directory without restarting the command.

`botlab run --native` is the native flow instead: the CLI loads the project
and executes it in a CPython subprocess (native `mujoco` + `onnxruntime` +
NumPy), then opens the same editor straight in presentation mode. The page
drives the native process over a loopback display socket — parameter sliders,
Reset / Play / Stop, keyboard / gamepad / touch / drag input go upstream as
raw device state, state frames, metrics and the clock come back — so
interaction is the presentation mode's, not a read-only viewer.
`Ctrl+C` stops the run. Use `--no-browser` to skip auto-opening, or
`--headless` to run without a browser or HTTP server. In the native flow,
edits take effect by restarting the run: Recompile in the editor (the
header's more-actions menu, or ⌘↵) sends the editor's current text files —
unsaved Monaco buffers included — and the CLI spawns a fresh runner on them
(a scratch copy under `<project>/.botlab/` with the assets linked in; the
files on disk stay as they are) and the page follows its new socket. Assets
still come from disk: an asset imported in the editor but not on disk blocks
Run with a message. Once the project is applied the header's main button is
only Play / Pause, and refreshing the page rereads the declarations without
restarting the runner.

Use `--verbose` to show resources, plan size, and archive size. Use
`botlab build` when you need a `project.botlab.zip` to publish: the project
archive — the same `botlab-project` version 1 container the BotLab editor
saves and uploads, sources and assets with no compiled plan (the plan travels
only inside the `release.zip` a standalone site is built around).

The CLI is project-agnostic: it works with any BotLab project that follows the
two-file `main.py` + `controller.py` contract and contains no robot- or
policy-specific behavior.

## Hardware-in-the-loop

Use the [two-step board setup](docs/hil-assistant.en.md) from the computer
running the BotLab web page. The installer downloads OMO from the official
`main` branch and transfers the package and dependencies over SSH. The board
installs offline. Step 1 configures the device and systemd user units. A
fresh install leaves services stopped and login autostart disabled. Upgrades
preserve existing autostart settings and never stop running services. On
older installations, repeat step 1 once using the guide's upgrade procedure
to update the connection helper.

A first installation generates a device ID with the prefix
`omo-` and 16 random hexadecimal characters. Use `--device ID` to choose a
custom ID. Upgrades preserve the ID and internal credentials on the board.

In **Hardware → Add device → Setup guide**, enter the SSH address and run
the second command generated for this site's origin. It sets up SSH forwarding,
starts the OMO service if needed and waits for its gateway to be ready
before authorizing the site. It never starts a project. Enter the device ID
and gateway URL shown in the terminal, save and click **Connect**. You can
reconnect after refreshing the same site while the SSH session remains open.
Ctrl+C ends forwarding and authorization without stopping OMO.
If OMO stops later, repeat step 2. Use trusted computers and boards because local
processes can forge the `Origin` header. Projects contain no hardware credentials.

BotLab detects the `omo` pipe and defaults to **HIL**. The board runs the
controller and the browser simulates the robot. **Run** compiles and
deploys the workspace, then starts the current version. Under **Deployed
projects**, select an older controller or use **Deploy current project**
to compile edits and make that build current without starting a run.
Wait for **Stop** to finish before switching or deleting versions on the board.

`omo serve --device ID` selects ROS 2 when available. A PC without ROS uses
a local process connection. The simulation node uses generic messages and
needs no vendor packages. **HIL can affect a physical robot.** Project
startup and shutdown steps run on the board. A configured damping step uses
the vendor ROS interfaces to send physical joint commands after a confirmed
simulation stop.

### Compatibility with older model agents

Existing agents without the `omo` pipe retain their previous model deployment
workflow. They run ONNX models on the target while the controller graph and
physics remain on the computer. They do not expose OMO run targets.
The local editor's **Run on Target** and the commands `botlab target`,
`botlab deploy --target <name>` and `botlab run --hil <name>` belong to this
legacy workflow. See the [legacy model agent guide](docs/hil.md) for details.

## Project structure

```text
my-robot-project/
├── main.py                 # Fixed four-line entry point
├── controller.py           # Project declarations and control expressions
├── config/                 # Controller settings, presets and optional device profile
│   ├── runtime.yaml        # name, control_hz, physics_hz
│   ├── sim2real.yaml       # Optional device profile for OMO and recorded measurements
│   ├── parameters.yaml     # tunable parameters (label/default/range/step/unit)
│   ├── keyboard.yaml       # keyboard bindings (gamepad.yaml optional)
│   ├── watch.yaml          # Watch panel curves    ┐ fed via project(panels={...})
│   ├── metrics.yaml        # Metrics panel readouts ┘
│   ├── control.yaml        # optional control_profile for external control
│   ├── observation.yaml    # optional scene-body observation profile (bodies: [...])
│   └── robot.preset.yaml   # Joint order, PD gains, initial state, and calibration
│                            # (one <device>.preset.yaml per calibrated resource)
└── assets/                 # Project-relative MJCF (+ meshes), ONNX, and scene XML
```

See [docs/project-setup.md](docs/project-setup.md) for the step-by-step scaffold:
write the skeleton, drop assets, calibrate presets, declare resources, then the
three-section `create_controller` (observation → policy → output). Existing
root-level presets such as `q1.preset.yaml` remain supported. Use the same
project-relative path in `Robot(..., preset=...)` and `robot.preset` when sharing
a preset with the device profile.

`main.py` must use the standard four-line entry point required by compiled
controller releases:

```python
from botlab import Simulation
from controller import create_controller

sim = Simulation.from_project()
sim.run(create_controller(sim))
```

Write observations, models, and outputs in `controller.py` with the same
general-purpose components used by the browser editor. The same source runs in
both environments:

```python
from botlab import Model, PolicyController, Robot, concat, project

project("My Robot", control_hz=50, physics_hz=200)
robot = Robot("assets/robot/scene.xml", preset="config/robot.preset.yaml")
actor = Model("assets/models/policy.onnx")


def create_controller(sim):
    observation = concat([
        robot.projected_gravity(),
        robot.joint_position(default=robot.default_angles),
    ])
    action = actor(observation).action()
    target = robot.default_angles + robot.action_scale * action[robot.motor_order]
    return PolicyController(robot, target=target)
```

See the BotLab repository's `docs/api/` directory for the complete API
contract, including signal expressions, `policy_bank`, state machines, and
resource preset fields.

Declaration data (runtime settings, parameters, IO bindings, sensor configs,
control profiles) may live in `config/*.yaml` files referenced from
`controller.py` through `read_config("config/<name>.yaml")` — the file is the
declaration data, the source is structure and wiring. The CLI collects them
recursively into the release `files` (same path rules as the browser editor,
so `botlab build` and a browser publish produce identical project digests):

```python
from botlab import Model, PolicyController, Robot, concat, project, read_config

runtime = read_config("config/runtime.yaml")
project(
    runtime["name"],
    control_hz=runtime["control_hz"],
    physics_hz=runtime["physics_hz"],
)
```

Declare Watch and Metrics panel settings through the same entry point:

```python
project(
    "My Robot",
    panels={
        "watch": read_config("config/curves.yaml"),
        "metrics": read_config("config/readouts.yaml"),
    },
)
```

The `watch` and `metrics` keys assign each file's role; filenames carry no
special meaning. Panel data is validated at declaration time and preserved
in the project manifest and project archive. Native and headless runs retain
that metadata without adding Python callbacks or changing the control plan.

Declare the scene bodies whose world truth privileged external observers read
right after `project()`:

```python
from botlab import declare_observation, observation_profile, read_config

declare_observation(observation_profile(**read_config("config/observation.yaml")))
```

`config/observation.yaml` is `bodies: [soccer_ball]` (1–16 unique names; the
final MuJoCo body names in the composed scene). The profile is validated at
declaration time and carried in the manifest (`observation`): the browser
runtime checks the names against its composed scene and publishes
`world_bodies` to privileged observers only (`null` for everyone else), and
`botlab control` passes that section through untouched. The native runner
(`--native`) composes robots only and never merges `Scene` MJCF, so it checks
the names against its model at startup and fails with the browser's message
when a declared body is missing.
`panels={}` explicitly selects the built-in panel defaults. Omit `panels` to
leave older project manifests unchanged; the browser editor retains its legacy
fixed-filename behavior for those projects. Explicit declarations never merge
with unused legacy files. Use a browser runtime that supports `project(panels=...)`.

## Commands

| Command | Description |
| --- | --- |
| `botlab run [DIR]` | Run in the browser: serve the complete editor (the platform web UI) from live sources; the browser executes the project and edits land on reload. Requires the installed browser runtime (see [Browser runtime](#browser-runtime)). `--native` executes locally instead (local MuJoCo + ONNX Runtime), driven from the editor's presentation mode. Neither writes a zip. Supports `--verbose`, `--no-browser`, `--host`, and `--port`. |
| `botlab build [DIR]` | Write `project.botlab.zip` to the project directory or a path selected with `--out`: the project archive (`botlab-project` version 1, the same container the BotLab editor saves and uploads — sources and assets, no compiled plan) for the editor's workspace import. `--site <dir>` additionally assembles a self-contained static site around the site's own `release.zip` (see below). |
| `botlab validate [DIR]` | Collect declarations, compile the plan, and build the archive in memory without starting a server. |
| `botlab run [DIR] --headless` | Native headless run without the viewer server. Supports custom Python controllers and requires the `runtime` extra. |
| `botlab ui sync --botlab <path>` | Cache the browser runtime built from a BotLab checkout's `dist/` for local development (the same archive `ui export` writes and `ui fetch --archive` installs). |
| `botlab ui fetch` | Install the browser runtime built by the BotLab frontend: `--archive <file>` imports an offline archive, `--url <url>` downloads from a mirror (or set `BOTLAB_RUNTIME_URL`). |
| `botlab ui export --botlab <path> --out <file.zip>` | Export the separate version-matched browser runtime distribution from a BotLab build. |
| `botlab ui status` | Show the browser runtime cache location and whether this version's runtime is installed. |
| `botlab docs` | Print where the bundled docs (project setup guide, component reference, decision table, error guide) live in this install. |

Resource names are identities: `Sensor(robot, name="Depth")` refers to the
robot's declared ID even when `Robot(..., name="G1")` has a separate MJCF path.
The CLI validates that reference without treating `G1` as a file.

For MJCF robot and scene resources, validation collects XML includes and file
assets (including compiler `meshdir`, `texturedir`, and `assetdir`) into the
release asset inventory. Relative dependencies may live in sibling directories
inside the project; missing files, cycles and dependencies escaping the project
are reported before packaging. Native model transforms preserve that dependency
layout, so terrain meshes do not need to be copied beneath the robot directory.

## Standalone site (`botlab build --site <dir>`)

`botlab build --site docs/demo` writes a directory you can push to any static
host — GitHub Pages included — around the `release.zip` the embed player
fetches: the project archive (`project.botlab.zip`, exactly as `botlab build`
writes it) plus its `compiled.json` as a root entry — the only place the
compiled plan is written:

```text
docs/demo/
├── index.html        ← the embed runtime entry, renamed
├── assets/, wasm/    ← the runtime closure scanned from the installed browser runtime
└── release.zip       ← fetched by the page itself: project.botlab.zip + compiled.json
```

Every runtime URL is page-relative, so the site works from a sub-path such as
`user.github.io/<repo>/` and needs no special response headers (the embed
runtime is single-threaded). Visitors can drag the robot, drive it with the
keyboard, and switch policies without installing anything.

The site is assembled from the release alone, verified the way the embed
player verifies it on load (container format, compiled plan, sources); nothing
is copied from the project directory. Optional engine builds the release never
selects — the multi-threaded MuJoCo, ONNX Runtime variants for other providers
— are dropped according to the browser runtime's `runtime-variants.json`, so
the result matches BotLab's own `scripts/build-embed.mjs` byte for byte. The
output directory must not exist yet. Keep it outside the project directory, or
delete it before the next build: the next build walks the folder again and
refuses the site's binaries (nothing outside `assets/` may be non-text).

The project must be self-contained: every resource lives under `assets/` in
the project directory, and Python sources, presets and config stay outside
it. A project whose controller needs a live Python runtime
(`Signal.action(modify=...)` or a custom `Controller.step()`) has no compiled
plan, hence no `release.zip`: `botlab build` still writes its project archive
(for workspace import), but `--site` refuses it with a hint before anything
is written.

## Native local runtime (`botlab run --native` / `--headless`)

Plain `botlab run` executes the simulation in the browser (MuJoCo WASM +
ONNX Runtime Web). With `--native`, everything runs natively in a CPython
process: native `mujoco` physics, `onnxruntime` inference, and NumPy signal
math. `botlab run --native` serves the cached editor runtime and opens it in
presentation mode; `--headless` runs without a browser or HTTP server (CI,
smoke tests, no runtime archive needed).

```bash
# In a clean Python 3.10+ virtual environment on the computer
python -m pip install "onboard-magic-os[runtime] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
BOTLAB_STEPS=500 botlab run my-robot-project --headless
```

- `BOTLAB_STEPS=<n>` caps the run at `n` control steps and prints the
  completed count to stderr; without it the loop runs until interrupted.
- Robot/scene sources resolve against the project directory first, then the
  shared assets root (`../..`), so BotLab templates that reference
  `models/...` trees run as-is.
- Resource presets are project-local `*.preset.yaml` files (the built-in
  named-preset registry was removed; see `docs/local-python-runtime.md`).
- Headless depth/RGB cameras need a working EGL driver: start with
  `MUJOCO_GL=egl`. GPU inference needs `onnxruntime-gpu` matching your local
  CUDA/cuDNN; CPU works out of the box.
- Without the `runtime` extra the CLI still compiles and packages projects;
  `botlab run --native` and `--headless` fail up front listing the missing
  packages and the install command — plain `botlab run` keeps working, since
  the browser brings its own runtimes.
- `botlab run --native` installs the live session before `main.py` executes,
  so it runs the same projects as `botlab build` (compiled `PolicyController`
  plans and `Signal.action(modify=...)` hooks) and custom `Controller.step()`
  classes alike.

`botlab run --native` opens a loopback-only WebSocket and prints a token URL
like `ws://127.0.0.1:<port>/display/<token>`; the editor receives it through
`window.BOTLAB_NATIVE_DISPLAY = { ws, token }` baked into `index.html` (`ws`
is `null` when the page is served before the runner is up; the page then asks
`GET native/display` until it has a socket). Downstream: metadata,
little-endian float32 `[time, *qpos, *qvel]` frames each followed by the
runner's `actuatorForces`, metrics / diagnostics, runner `state` / `stats`,
`ack`s, and the one-time facts replayed to every new page (the project's
command nodes, claimed keys, current command readback). Upstream:
`parameter`, `reset`, `play`, `keys`, `gamepad`, `touch`, `drag`, `place`
commands. The runner owns the clock (it holds until the browser plays and
paces the control rate); the socket validates browser origins, limits frame
sizes, and closes on any other message. The wire format is pinned by
`tests/fixtures/display-protocol.json`, mirrored from BotLab. The page
forwards raw device state; the runner computes each command node's vector
(`src/botlab/_runtime/_command_input.py`, a mirror of the browser's keyboard
/ gamepad / observation pipeline), pinned step by step by
`tests/fixtures/command-input.json`, which both repositories replay.

The process belongs to the CLI: `_native.py`'s `NativeRunner` supervises the
runner subprocess (it is up once it prints `display ready: ws://…` to
stderr); the first child runs the project directory itself, `restart(files)`
replaces it on the editor's text files — written into a scratch directory
under `<project>/.botlab/` with the assets hard-linked in, discarded with
the child — and `Simulation.write_result` output still lands in the real
directory (`BOTLAB_RESULTS_DIR`). Every exit of the CLI stops the runner —
`Ctrl+C`, `kill` (SIGTERM is handled like `Ctrl+C`), or an error — and a
runner whose CLI dies without the chance exits on its own once it notices
the parent is gone. On Windows the runner is terminated rather than
interrupted (a child cannot be sent SIGINT there), and it does not notice
a CLI that is ended outright.
Two loopback-only HTTP endpoints exist under `--native`
for the editor's Run: `GET native/display` answers the current `{ws}` (`null`
while the runner is starting), `POST native/run` takes the page's text files
as `{"files": {path: text}}`, restarts the runner on them and answers the
new `{ws}`; both require the session token as `X-Botlab-Native-Token` and
409 while a start or restart is in flight, 400 for a body that is not the
editor's file set, 500 `{error, exitCode, log}` when the subprocess fails to
come up (the editor shows the reason and the stderr tail).

## Documentation

- [Project setup guide](docs/project-setup.md)
  — scaffold a runnable project from scratch: skeleton, assets, presets,
  declarations, three-section controller, config split, and the validate/run
  loop.
- [Component reference](docs/component-reference.md)
  — all public SDK symbols and their contracts.
- [Decision table](docs/decision-table.md)
  — requirement-to-component mapping, code ownership rules, and common
  mistakes.
- [Error guide](docs/error-guide.md)
  — error messages, causes, and fixes.
- [ONNX export guide](docs/onnx-export.md)
  — exporting policy networks to the single-file ONNX the browser runtime loads.
- The same documents ship inside the wheel as `botlab/docs/`, so local AI
  coding agents can read them straight after `pip install`; `botlab docs`
  prints where they are.
- The BotLab repository's `docs/api/` and `docs/examples/` directories contain
  the complete API semantics and tutorials.

`botlab run` binds to `0.0.0.0` on a random available port by default. The
server sends `Cross-Origin-Opener-Policy` and `Cross-Origin-Embedder-Policy`
headers because MuJoCo and ONNX Runtime Web require `SharedArrayBuffer`. A
proxy or reverse proxy must preserve these headers. Successful static asset
requests are intentionally omitted from the access log; HTTP errors remain
visible.

## Browser runtime

The wheel includes OMO, the Python SDK, the native runner and docs.
Use the version printed by `botlab --version` to select a browser archive.
`omo --version` identifies the OMO distribution independently. The editor is a separate, version-matched browser runtime archive
(the BotLab frontend build with its MuJoCo / ONNX Runtime Web WASM), built and
distributed by the BotLab frontend: the CLI never ships it and does not
download it unless a mirror is configured. Every command that opens the editor
needs it — `run` (the browser debug loop, with or without a HIL target),
`run --native` (the same editor in presentation mode, driving the native
process) and `build --site`; `validate`, `--headless` and plain `build` never
fetch it. Install it from a BotLab checkout or from an archive the frontend
team produced:

```bash
botlab ui sync --botlab ../BotLab
botlab ui fetch --archive botlab-browser-runtime-<version>.zip
```

The installed archive is verified against its manifest and file hashes and then
cached for offline use. Missing, version-mismatched, or corrupt runtimes stop
the command and name what to install; execution never silently switches to
another runtime. The generated static site includes the needed WASM so visitors
need no Python installation and make no runtime download through the CLI.

`botlab ui fetch --url <url>` accepts an explicit mirror, and
`BOTLAB_RUNTIME_URL` sets the default download mirror for a team that hosts one.
The default cache is `${XDG_CACHE_HOME:-~/.cache}/botlab/browser/<version>`;
`BOTLAB_RUNTIME_CACHE_DIR` overrides the browser cache root. The runtime stays
outside the installed Python package; `botlab ui status` shows whether this
version's runtime is installed.

To build both distributions from the source checkouts:

```bash
# In BotLab, with the Node version from .nvmrc:
npm ci
npm run build
# In this OMO checkout:
botlab ui export --botlab ../BotLab --out tmp/botlab-browser-runtime-<version>.zip
uv build --wheel --out-dir tmp/core-wheel
```

The exported runtime archive is the frontend distribution named
`botlab-browser-runtime-<version>.zip`: the BotLab frontend publishes it and
OMO consumes it (`ui sync`, `ui fetch --archive`, or a
configured mirror URL). Runtime archives exclude built-in demo apps, templates,
and shared models; project assets continue to be served from `/project/`.
`botlab build --site` trims the site with the cached runtime's
`runtime-variants.json`, so the runtime must come from a BotLab build that
ships `runtime-variants.json`; run `ui sync` or `ui fetch` again after
upgrading BotLab.

## Runtime model

The browser embed runtime reads `./release.zip`: the project archive
(`project.botlab.zip`, a `botlab-project` version 1 container — the one format
the BotLab editor saves and uploads) plus its `compiled.json` as a root entry.
A standalone site serves the same shape under that URL; the package
`botlab build` writes is the archive alone.

```text
project.botlab.zip                          release.zip (site only)
├── botlab.project.json  ← format, version, files, assets, assetBase, assetPaths
├── <text files>         ← main.py, controller.py, presets, config/*.yaml, helper packages, README/LICENSE, .gitignore
└── assets/**            ← every binary resource at its project-relative path
                                            + compiled.json  ← { manifest, compiledController } — the project manifest and the compiled controller plan
```

The archive holds the project's text files as plain entries and every file of
the `assets/` tree: the declared resources, each listed once under its
resource (`resourceId`, `source`, `path`, `name`, `mimeType`, `role`), plus
every other file — the MJCF files they include, an undeclared model, a note —
listed the way the editor lists the folder it opens: a `workspace-asset-…` id,
`source === path`, the `mesh` role.
Project text is whatever the editor treats as text: files with a text
extension, plus extensionless and dot-leading names (`LICENSE`, `NOTICE`,
`.gitignore`, `.env`) whose bytes must be NUL-free UTF-8. A file outside
`assets/` that is not project text is refused with a hint to keep it under
`assets/` — the rule the editor applies when a folder is opened, so nothing is
dropped silently. OS junk (`.DS_Store`, `._*` AppleDouble, `Thumbs.db`,
`desktop.ini`) is skipped by name, as are, wherever they appear, the
directories the editor skips (`.git`, `.hg`, `.svn`, `.botlab`, `__MACOSX`,
`__pycache__`, `node_modules`, `tmp`, `.venv`) and the root-level files the
tools leave behind (`release.zip`, `*.botlab.zip`, the unpacked
`compiled.json` / `botlab.project.json`, MuJoCo's `MUJOCO_LOG.TXT` from a
native run, a template's gallery `manifest.json`).
Other dot directories such as `.github/` are project text like any other.
`compiled.json` pins the plan to these exact
sources — `compiledController.projectDigest` covers the manifest plus every
text file — so a release edited after compiling is rejected instead of run.
`compiled.json` is a derived root entry of the release, never a source file:
the project directory walker skips it, so unpacking a `release.zip` and
building again yields the same files, digest and package. Both zips are
deterministic: the same project snapshot yields the same bytes.

`botlab.identity.json` (`{"id": "<uuid>"}`) is the project's identity and is
ordinary project text. The editor mints it when it installs a workspace and
every package it saves carries it, so `botlab run` and `botlab build` mint it
into the project folder the same way — once, before the project is loaded —
and two builds of one project yield the same bytes. `botlab validate` never
writes it; `botlab run --headless` does not need it.

A release with a compiled controller does not need Pyodide in the browser. The
TypeScript simulation engine—MuJoCo worker plus ONNX Runtime Web—executes the
plan on every control frame without crossing into Python.

Current constraints:

- `main.py` must use the standard four-line entry point.
- `Signal.action(modify=...)` callbacks and custom `Controller.step()`
  implementations need a live Python runtime: the browser debug loop
  (`botlab run`) runs them in Pyodide and `botlab run --native` / `--headless`
  runs them locally. The project has no compiled plan, so there is no
  `release.zip` for it: `botlab build` writes its project archive all the same
  (it imports into the editor), while `botlab build --site` refuses it with a
  hint.
- Legacy projects with a non-empty `botlab.yaml` are not supported by the CLI;
  Python declarations are the only CLI entry point.
- Project assets must use project-relative paths, live under `assets/` and
  exist in the project directory; any other file outside `assets/` must be
  project text. (`botlab run --headless` additionally resolves the shared
  assets root, but `botlab build`/`validate` still require self-contained
  projects.)

## Saved runtime results

Inside an active controller step, `sim.write_result("results/run.1/output.json", value)`
saves JSON output in the project directory. Safe numeric or dotted result directories
are supported. The local editor exposes these files as project text and keeps them
when saving the workspace. `botlab build` and the project digest exclude files only
when both the `results/` JSON path and the `botlab.runtime-result` version 1 envelope
match; ordinary or malformed JSON remains a project input. Updating a generated
result therefore does not change the compiled project or add it to the archive.

## Development

```bash
uv venv
uv pip install -e '.[dev]'
pytest
```

`[dev]` includes the `runtime` extras (mujoco, onnxruntime, numpy, websockets)
so the native runtime tests run; a bare
`uv pip install -e .` skips them and those tests skip too.

Editable installs ship no UI either. Build the full frontend with
`npm run build` in BotLab, then run `botlab ui sync --botlab <BotLab checkout>`
to cache the runtime. Only commands that open the editor or export a site
acquire it.

`src/botlab/sdk/` mirrors only the flat Python SDK modules from BotLab's
`src/domain/python/botlab/`. Re-sync after BotLab-side SDK changes with
`python scripts/sync_sdk.py --botlab <BotLab checkout>`; the script rejects
unexpected upstream subdirectories. The native runner and its tests are
maintained in this repository under `src/botlab/_runtime/` and `tests/`;
SDK synchronization never replaces them. `_host.py` is the CPython
counterpart of the browser's JavaScript bridge; the native runtime installs
its session into it via `set_runtime_session` before a project's `main.py`
runs.

## Candidate wheel acceptance

Before uploading a release, verify the **exact wheel to be uploaded** together
with the separate browser runtime archive it serves and that website assembly
trims with (candidate acceptance requires `--browser-runtime`). From this
checkout, with `uv` on PATH:

```bash
python scripts/verify_wheel.py dist/release-<omo-version>/onboard_magic_os-<omo-version>-py3-none-any.whl \
  --browser-runtime tmp/botlab-browser-runtime-<sdk-version>.zip \
  --out tmp/wheel-acceptance-<omo-version>
```

Use a new output directory for each run. The command installs that wheel with
`[runtime]` into a fresh isolated venv, checks the installed docs, the absence of
any UI snapshot and all four command entry points, then runs `omo sim`, `botlab docs`,
`ui status`, `validate`, a bounded real native `run --headless` simulation and
`build`; candidate mode additionally imports the runtime archive, drives a real
`run --native --no-browser --port 0` (the served page is the editor carrying the
runner's socket, `embed.html` is 404, Ctrl+C stops the runner with exit 130; on
Windows, where no SIGINT can reach a child, the process tree is ended and only
the closed runner socket is checked) and runs `build --site`.
It uses a generated self-contained `main.py` / `controller.py` project with local
MJCF; no BotLab checkout, existing venv, fixed machine path, or fixed port is
required. It does not rebuild, modify, or upload the input wheel.

`report.json` records the input wheel and runtime archive SHA-256, each
command's exit code and the site
directory; command output is saved as separate logs. `validate`, the headless
run and `build` must leave the isolated browser cache absent; candidate mode
imports the runtime before the native run and the site assembly. Browser
acceptance is a separate required step: serve `site/` using an ordinary static
server, open it at a nested URL without isolation headers, and verify the robot
runs and can be dragged. The script deliberately records `browser_verified: false`.

CI additionally runs this command with `--source-wheel` against a non-editable
wheel built from the checkout. It checks docs, CLI, compilation, OMO simulation
and headless MuJoCo. Candidate acceptance also requires the browser archive,
interactive editor and site checks. The wheel bundles `src/` and `docs/`.
Verification never uploads artifacts.

## License

Proprietary — same as the main BotLab repository.
