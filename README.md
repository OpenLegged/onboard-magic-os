English | [中文](README.zh.md)

# Onboard Magic OS (OMO)

OMO deploys BotLab projects to Linux boards and runs their controllers, control plans, and models. The browser and the board share one project format. For real robots, OMO connects to the vendor's ROS 1 or ROS 2 interfaces through the project's `config/sim2real.yaml`.

## Features

- **Control plans and onboard tasks** — Static control plans can be deployed directly; independent onboard tasks are started and managed explicitly on the board. See [Control plans and onboard tasks](docs/control-plan.md).
- **Web HIL** — The board runs the complete controller, including model inference, and the browser steps MuJoCo physics. During a run, the controller process reads and writes the page connection directly over the OMOB v1 binary wire, with no per-frame gateway or ROS relay ([page link](docs/page-link.md)). HIL supports **lockstep** mode (one control period per matched state/command pair, for frame-by-frame comparison) and **realtime** mode (physics advances on the wall clock; the controller consumes the latest state each period and reports skipped periods; `state_hz` is configurable in `config/runtime.yaml`). See [Web HIL](docs/hil.md).
- **Pluggable inference acceleration** — On supported boards, models run on the NPU, BPU or RPU by default after verification against CPU output; a CPU-vs-accelerator benchmark keeps the CPU path when it is faster. Built-in backends are `rknn`, `bpu`, `tensorrt`, `openvino`, `qnn`, `cann`, and `huixi`; third-party packages can register more under the `botlab.inference.backends` entry-point group. For RDK X5 and S100, [package a precompiled BPU model](docs/acceleration.md#随项目部署-bpu-模型) with `omo accelerate bundle`. Huixi R1 uses [precompiled REF models](docs/acceleration.md#随项目部署辉羲-r1-rpu-模型) with a [separate plugin](plugins/huixi-r1/README.md) and preinstalled system libraries. Use `omo accelerate prepare` / `omo accelerate verify`, `--accelerator`, `--no-accelerators`, or `OMO_ACCELERATORS` to choose or disable acceleration. A selected accelerator fails loudly instead of silently falling back to CPU. See [Controller model acceleration](docs/acceleration.md).
- **Real-robot debugging and ROS 1/2** — Map vendor nodes, topics, message types, fields, units, and joint order in `config/sim2real.yaml`. ROS 1 and ROS 2 are both supported, including ROS 2 Foxy native typesupport and QoS handling, and explicit read-only bare DDS inputs (`source: bare_dds`). Optional native C++ transport extensions are used when available, with `rospy`/`rclpy` fallbacks. BotLab provides read-only capture, joint calibration, policy output, lifecycle start/stop steps, stop damping, and per-frame timing logs. The management protocol also exposes the `ros.topics` read-only query for the active ROS graph's topics without creating publishers or writing topics. See [Real-robot debugging](docs/real-ros-port.md) and [Sim2Real configuration](docs/sim2real.md).
- **Board terminal** — On POSIX boards, the management channel provides interactive PTY terminal sessions (`terminal.open`, `terminal.input`, `terminal.resize`, `terminal.close`, with `terminal.output` and `terminal.exit` events); device `status` advertises `capabilities.terminal`.
- **Board deployment and upgrades** — Deploy and switch versioned builds per project, inspect runtime status, upgrade OMO over the existing WebSocket connection with automatic rollback on failure, or install and upgrade offline over SSH. See [Installation and releases](docs/install-release.md).

## Connect BotLab in two steps

**Install once over SSH, then connect directly over LAN or USB by default.** Both connection methods share one OMO service, device ID, `~/botlab` project directory, and exclusive device lock. After connecting, you can deploy projects, run Web HIL, and debug a real robot. Stop the task and wait for the board to confirm before switching connections.

Open **Hardware → Add device → Setup guide**, expand **Manual setup** (collapsed by default), and enter the board's SSH address. The examples below are for macOS and Linux; replace `user@board.local` with the real address. Windows PowerShell, requirements, and troubleshooting are in the [OMO usage guide (for AI assistants)](docs/omo-assistant.en.md) ([中文](docs/omo-assistant.md)).

**1. Run the installer from an empty directory on your computer.** Prefer the revision-specific command from the setup guide. The example below downloads from GitHub `main`, prepares the packages on the computer, and installs over SSH; the board needs no internet access. A first install generates a device ID; add `--device ID` to choose one. If the board has ROS 1 or ROS 2, add `--ros-setup /absolute/path/setup.bash` for the environment script the robot actually uses (the installer never looks for it). Add `--token TOKEN` to set a custom direct-connect token; the default `botworld` is public. OMO is pure Python and ships no C++ compute kernel, so the board needs no C++ compiler. When a matching C++ toolchain and CPython `Python.h` are available, the installer builds and verifies the optional ROS 1/ROS 2 transport extensions; otherwise it skips them. The service stays stopped after a first install.

```bash
(curl -fL --connect-timeout 8 --max-time 30 -o install_board.py -H 'Accept: application/vnd.github.raw+json' 'https://api.github.com/repos/OpenLegged/onboard-magic-os/contents/scripts/install_board.py?ref=main' ||
 curl -fL --connect-timeout 8 --max-time 30 -o install_board.py 'https://raw.githubusercontent.com/OpenLegged/onboard-magic-os/main/scripts/install_board.py') && python3 install_board.py user@board.local
```

The installer creates `~/.local/bin/omo` on the board without modifying shell configuration. Use `omo` in a new login session; if your shell cannot find it, use `~/.local/bin/omo` (for example `~/.local/bin/omo status`).

**2. Start OMO and connect directly over [LAN or USB](docs/hil.md#局域网和-usb-直连).** From the computer, using the installing account:

```bash
ssh user@board.local '~/.local/bin/omo start --autostart'
```

Confirm the output contains `OMO: running` and `Boot autostart: yes`. `--autostart` enables lingering for that account and `omo-hil.target`, so OMO keeps running after SSH exits and starts at boot; boot only starts OMO, not a project. To start the service while preserving existing settings, run `omo start` on the board. See [troubleshooting](docs/omo-assistant.en.md#4-troubleshooting) if permissions are missing or an older version is installed.

On the board, `omo status` shows service state, linger and autostart settings, device ID, and addresses without starting the service or displaying tokens. Run `omo token` to show the device ID and current direct token without starting the service.

In BotLab's **Add device**, enter the device ID and a board private-network address reachable from the computer (for example `ws://192.168.1.20:50060`). No Linux password or SSH tunnel is needed. New devices prefill the default token `botworld`; replace it if the board uses another token. Allow local-network access when the browser prompts. Because `botworld` is public, set a custom token with `--token` during installation on shared networks.

**Fallback · SSH tunnel** — If the computer cannot reach the board's private port directly but SSH allows port forwarding, expand **Manual setup** and **SSH tunnel options** in the setup guide, then run the generated command on the computer and keep the terminal open. The command first runs `omo start --autostart` on the board and only opens the tunnel if the service starts with lingering and boot autostart verified; it then forwards SSH and authorizes the current web origin through `board_services.py connect --origin`. `--origin` must exactly match the web origin in use. The example below uses `https://botlab.enkeebot.com`.

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 127.0.0.1:50060:127.0.0.1:50060 user@board.local '~/.local/bin/omo start --autostart && ~/.omo/runtime/current/bin/python -I ~/.omo/runtime/board_services.py connect --origin https://botlab.enkeebot.com'
```

Back in **Add device**, enter the **device ID** shown in the terminal and the WS address `ws://127.0.0.1:50060`, then save and click **Connect**. Allow loopback access if prompted. SSH authorization on the board does not automatically grant browser access. Ctrl+C ends the tunnel and revokes this web authorization while the board service keeps running.

## First run

Open a trusted project and start Web HIL in Edit or Presentation mode. BotLab compiles, deploys, and starts the current version. **Deploy current project** alone only updates the version on the board. Click **Stop** and wait for the board to confirm before switching versions or disconnecting.

**HIL can also move a physical robot.** The board executes project Python code. HIL policy outputs go only to the browser, but a project can declare board-side start/stop commands and real-robot stop damping. Review the [start/stop steps and authorization](docs/sim2real.md#板端控制权交接) in BotLab before running. Saving an approval does not start the project.

## Common commands

| Task | Command |
| --- | --- |
| Show version | `omo --version` |
| Show board service status | `omo status` |
| Start service / enable boot autostart | `omo start` / `omo start --autostart` |
| Show direct-connect token | `omo token` |
| Run local MuJoCo simulation | `omo sim PROJECT --seconds 2` |
| Check Sim2Real configuration | `omo adapter check PROJECT` |
| Prepare / verify an accelerator artifact | `omo accelerate prepare MODEL --backend rknn --out DIR --options '{"target_platform":"rk3588"}'` / `omo accelerate verify MODEL --artifact DIR --samples SAMPLES.npz` |
| Force CPU or select an artifact | `omo sim PROJECT --no-accelerators` / `omo sim PROJECT --accelerator DIR` |
| Development checks | `uv sync --locked --extra dev`, `uv run ruff check .`, `uv run pytest` |

## Documentation

| Topic | Documentation |
| --- | --- |
| Start here | [Documentation index](docs/README.md) · [Current architecture](docs/architecture.md) |
| Install, connect, upgrade, rollback | [OMO usage guide (for AI assistants)](docs/omo-assistant.en.md) ([中文](docs/omo-assistant.md)) · [Installation and releases](docs/install-release.md) |
| Web HIL, direct link, realtime and lockstep | [Web HIL](docs/hil.md) · [Direct board protocol](docs/board-channel.md) · [Page link and controller process](docs/page-link.md) |
| Model acceleration and plugins | [Controller model acceleration](docs/acceleration.md) |
| Robot profiles and ROS 1/2 | [Sim2Real configuration](docs/sim2real.md) · [YAML templates](docs/config/sim2real.yaml) · [Real-robot debugging](docs/real-ros-port.md) |
| Control plans and native runtime | [Control plans and onboard tasks](docs/control-plan.md) · [Standalone C++ runtime](docs/native-runtime.md) |
| Projects, SDK, and CLI | [Project setup](docs/project-setup.md) · [Python SDK and CLI](docs/sdk-cli.md) · [Error guide](docs/error-guide.md) |
| Control the browser page from a CLI | [Control CLI runbook](docs/control-assistant.md) ([English](docs/control-assistant.en.md)) |
| Legacy designs and experiments | [Documentation archive](docs/archive/README.md) |

OMO uses a pinned [botlab-python](https://github.com/OpenLegged/botlab-python) for the SDK and shared runtime. Existing projects can keep using `from botlab import ...`. Install OMO in an isolated Python 3.8+ environment. `botlab docs` locates the SDK documentation; OMO documentation ships in `omo/docs/`. The board installer installs the `runtime` extra and configures `omo serve`.

## License

Proprietary — same as the main BotLab repository.
