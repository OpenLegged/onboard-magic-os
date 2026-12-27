# 旧版模型推理服务与分机原型

当前 OMO 发行包已移除独立模型服务及其命令。下列命令仅适用于对应的历史版本。

本页供维护既有 `model-service` 部署和复核早期分机试验使用。新设备请看[网页 HIL](../hil.md)和[板卡安装指南](../omo-assistant.md)。

| 使用场景 | 网页或电脑负责 | 板端负责 |
| --- | --- | --- |
| [当前 OMO 网页 HIL](../hil.md) | 物理仿真、场景和交互 | 完整控制器，含观测处理、控制图和推理 |
| [旧版模型 Agent](#compatibility-with-model-service-targets) | 控制器、输入和物理仿真 | 接收指定张量并执行模型推理 |
| [分机调试](#分机调试) | 早期原生客户端、独立网关和 Agent | 独立 OMO 服务，通过回环端口接收转发 |

下文的 **Target manager**、`botlab target`、`botlab deploy --target` 和 `botlab run --hil` 适用于旧版模型 Agent。旧版的模型数量、静态张量及目标机安装约束只限这条推理路径。分机原型单独列在文末，使用原生客户端。单独转发端口无法给当前网页授权。在板卡安装器管理的设备上，避免另起网关或 Agent 占用同一端口和项目目录。

## Compatibility with model-service targets

BotLab can run a project's ONNX models on a Linux target while the browser runs
MuJoCo, the signal graph, project Python and keyboard controls. Project `Model`
declarations carry over. The target needs no robot-specific network service or desktop.

The legacy **model-service** path provides target preparation, versioned model
deployment and synchronous inference. The following target-manager and CLI
instructions apply to that path. Use matching SDK and browser-runtime builds.

## Prepare a target from a clean system

The built-in adapter supports Linux `aarch64` and `x86_64`, glibc 2.17 or later,
Python 3.10 or later, and an available SSH server. Compatible binary NumPy and
ONNX Runtime wheels must exist for the detected Python/glibc/architecture
combination. The Mac downloads these wheels. The board does not need Internet,
pip, virtualenv, BotLab, or project programs preinstalled.

Ubuntu alone is not a compatibility specification. Inspection reports the OS,
architecture, Python, glibc, storage, memory, network interfaces and available
network-management capability. The RDK X5 profile only adds factory-address
hints to discovery. It does not change the project protocol or inference backend.

In a project directory, start `botlab run` and open **Target manager** from the
compact HIL toolbar. Use the three pages **Target settings**, **Deployed
projects**, and **Network settings**. It manages configuration and deployed
projects. Target connection is controlled from the main toolbar.

1. On **Target settings**, add a target and enter its name, hostname/address and
   SSH username. You can enter the SSH password to the right of the username,
   then click **Save target**. The password is remembered by the current
   `botlab run` host process and is not written to the target configuration or
   returned to the browser. Leaving it blank preserves a password already
   remembered for the same connection. Restarting `botlab run` clears this cache.
   For key-based login, set the identity-file path under **Advanced**. SSH is the
   default. Advanced also contains the port (22),
   installation root (`~/botlab`), backend (`onnxruntime`) and the existing-Agent
   TCP connection option. Inspection detects
   the architecture and compatible environment.
2. Close the manager and click **Connect** in the main toolbar. For the first SSH
   connection, the connection dialog automatically checks the target using the
   saved session credentials or SSH key and displays its result. If no usable
   credentials are available or SSH authentication fails, a password dialog lets
   you enter a password and retry the current operation. A wrong password keeps
   the dialog open for another attempt. **Cancel** ends that operation. This
   prompt also applies to SSH management actions such as scanning projects and
   reading target network interfaces. Network failures and host-key errors are
   reported separately. For a new SSH host,
   verify the displayed fingerprint against a trusted source such as the board's
   console, then accept the verified key. Inspection continues automatically.
   Existing trusted keys are also supported.
3. Review the check result. The dialog offers **Cancel** and **Connect**. When
   the Agent is missing, the latter becomes **Install and connect**. Installation
   uploads the Agent and matching Linux dependencies into the chosen BotLab root
   and connects afterward. A successful connection does not require changing
   network settings.
4. Choose **Run on Target** in the main toolbar. Its separate-operation menu
   also provides separate build, deploy, load, run and unload actions. After
   building and deploying to the connected target, **Load project** directly
   connects that exact build. **Run** in this menu starts the connected version
   without rebuilding, deploying or selecting another version.
   In the manager's **Deployed projects** page, choose a target on the left to
   automatically scan its projects. **Scan projects** refreshes the list.
   Expanding a project shows each version's deployment time, short build ID,
   and loaded status. **Load version** selects an existing version of that
   project, or switches to a version of another project, on the connected target.
   Stop the running session before switching. Selecting a version does not build
   or deploy. **Delete version** removes only that deployment. Deleting its last
   version also removes the project. **Delete project** removes all its versions.
   Both deletion actions require confirmation. Stop and unload the loaded version
   before deleting it or its project. Other inactive versions and projects can
   be deleted while a version remains loaded. Browsing a target does not change
   the main toolbar's selected target or active project. Connect the browsed
   target from the main toolbar before loading one of its versions.

Operation progress, completion and errors appear in the main **Output** terminal.
The manager does not repeat logs or completion banners. A failed connection shows
**Connection failed** on the main page. The Output terminal opens automatically
if hidden so the detailed error is visible.

If the address is unknown or SSH is unreachable, use **Network settings** as
described below, then return to **Target settings**.

Initialization uses the installed SDK's Python source and Linux dependency
wheels. It never copies the Mac's native modules or reuses an old robot-specific
`.deps` directory. Agent execution uses `python -S` with its own source and
dependency paths, excluding global Python site packages. Dependency import
checks complete before switching the active Agent release.

The Agent binds `127.0.0.1:50052` on the target. The SDK opens an authenticated SSH
forward and holds a remote login session for the connection lifetime. Connecting
starts the already-installed Agent if needed and waits for an actual Agent hello
through the tunnel before reporting success. Only SSH needs to be reachable from
the host.

### Network setup

Use this page only if you need to discover a board or adjust network settings.

- In **Find a device**, list the Mac interfaces, select the USB/Ethernet
  interface connected to the board, then discover SSH neighbors on that link and
  choose an address. It does not change either device's IP or scan an entire subnet.
- **Mac network settings** changes the selected Mac network service's IPv4 mode
  to DHCP or a static address. macOS presents its own administrator authorization
  dialog. BotLab does not collect that password. Only the selected service is
  changed. A USB/Ethernet link may need a host address in the board's factory subnet
  before discovery can find it. This does not change the board's address.
- **Target network settings** changes the board's network. It requires SSH to be
  reachable first. Use **Read target network interfaces** in this section.
  BotLab uses saved session credentials or SSH keys, asks for a password when
  needed, and requires verification of a new host fingerprint. You can also
  enter the password in **Target settings** beforehand. Change the address only
  when the result reports supported NetworkManager capability. It cannot repair
  a device that has no usable SSH path.

Both network-setting sections are advanced, collapsible operations. Choose DHCP
or static explicitly before applying a change. Remote changes also require an
active NetworkManager-managed connection and either a root SSH account or
passwordless sudo. Other network managers are rejected before modifying the
configuration. For a static target address, leaving the gateway empty clears the
existing gateway. Enter the gateway explicitly if it must be retained.

A target network change creates a 90-second NetworkManager checkpoint and applies
temporary settings. Reconnect through the new address and explicitly confirm to
make them persistent. Without confirmation, NetworkManager rolls back even if
the SSH session closes. For DHCP, discover and supply the new address before
confirming. Keep the SDK process alive while confirming. An expired transaction
must be retried from the restored address.

BotLab still needs a physical and management path to the device. Flashing an OS,
serial-console bootstrap, Wi-Fi credential setup and vendor-specific USB drivers
are not implemented. The CLI's optional `--profile` discovery hints remain
supported. Hiding board type in the manager does not remove that compatibility.

### Command-line workflow

Use matching SDK and browser runtime versions on the host.

```bash
pip install /path/to/onboard_magic_os-<omo-version>-py3-none-any.whl
botlab ui fetch --archive /path/to/botlab-browser-runtime-<sdk-version>.zip
```

Stop and restart any existing `botlab run` process after updating the SDK so the
new host-side credential and project-management behavior is loaded. Reload the
browser after installing its matching runtime.

Register and inspect a target. Replace placeholders with the actual SSH account,
address and verified host key. Supply the password at the prompt.

```bash
# Show local adapters, then discover neighbors on the chosen adapter.
botlab target discover
botlab target discover --interface <adapter-name> --profile generic-linux
# For an RDK X5, --profile rdk-x5 adds its factory-address hints.

botlab target add my-board --ssh-host <address-or-hostname> --user <login-user>
botlab target identity my-board

# After independently verifying the displayed SHA256 fingerprint, save it.
botlab target add my-board --ssh-host <address-or-hostname> --user <login-user> \
  --host-key 'SHA256:<verified-fingerprint>'

botlab target inspect my-board --ask-password
botlab target provision my-board --ask-password
botlab target list
```

For key-based login, add `--identity-file /path/to/private-key` when registering
the target and omit `--ask-password`. Standard SSH-agent/configuration behavior
is available. The terminal prompts for passwords and keeps them out of target profiles. Each separate CLI invocation
needs credentials again unless SSH key authentication is available.

Choose the command for deploying, checking installed versions or launching the editor.

```bash
botlab deploy /path/to/my-project --target my-board --ask-password
botlab target projects my-board --ask-password
cd /path/to/my-project
botlab run --hil my-board
```

`botlab deploy` builds and installs the current model-service artifact. The
existing `botlab build` command still writes the ordinary browser project
archive (`project.botlab.zip`). Use **Build** in the HIL run menu to
build without deploying.

`botlab run --hil my-board` preselects the target. It does not immediately execute
or install anything. Connect from the main toolbar. Optionally enter and save
an SSH password in **Target settings** first, or supply it when prompted. A normal
`botlab run` starts with local simulation selected and also provides the target
manager.

```bash
# Remove only the local saved target. Does not delete board files.
botlab target remove my-board
```

Target settings live in `~/.config/botlab/targets.json`. `BOTLAB_TARGETS_FILE`
overrides this location. They contain connection settings and accepted public
host-key fingerprints, never passwords. Deleting a deployed project and all its
versions is a separate, confirmed action in Target manager.

Password caching lasts for the current host process, including browser reloads,
not across `botlab run` restarts. Long-term **Remember password** storage is not
implemented. A future OS credential-store integration could offer a similar user
experience to a browser password manager, but the current implementation does
not use macOS Keychain, Windows Credential Manager or a Linux secret service.

The SSH helper currently writes a password into a permission-restricted `0600`
file in a temporary directory for `SSH_ASKPASS`. Ordinary SSH commands clean up
that directory when they finish. An SSH tunnel retains it until the tunnel closes.
The password may reach disk in this temporary file. The password is excluded from target profiles and operation logs.

## One-click and separate operations

After preparing a target, **Run on Target** connects when necessary, builds the
current project, deploys it, loads that exact revision, and starts inference.
The Agent verifies and reuses an already-deployed revision. Agents supporting staged deployment advertise `stagedDeploy` and receive missing objects in chunks. Older single-frame deployments send the entire artifact.

| Action | Effect |
| --- | --- |
| Connect target | Open SSH forwarding and the Agent management connection. |
| Build | Validate the local project and package its declared models and manifest. |
| Deploy | Install the last successful build as an immutable target release without rebuilding or executing it. Requires a completed build and a connected target. |
| Load project | Directly load the last successful local build on the connected target and acquire its management ownership. That exact build must already be deployed there. Models load as the browser requests them during execution. |
| Run on Target | Build/deploy/load the current editor project and start the inference session. |
| Run (separate-operation menu) | Start only the currently loaded project/version, after checking that the local source and models match it. No build, deployment or project switch occurs. |
| Stop | End inference and release model execution resources. Deployed files remain and project selection stays loaded. |
| Unload project | Release project ownership after stopping. The target connection remains. |
| Disconnect target | Close the connection and release its runtime/project ownership. Deployed files remain. |
| Load version (Target manager) | Select an existing version on the connected target after stopping. May switch within one project or to another project without rebuilding or deploying. |
| Delete version | From Target manager, remove one inactive deployed version after confirmation. Deleting the last version also removes its project. Stop and unload first if this is the loaded version. |
| Delete project | From Target manager, remove the entire deployed project and all its versions after confirmation. Stop and unload first if this is the loaded project. |

For step-by-step execution, choose **Build → Deploy → Load project → Run**
in the run menu. Deploy remains disabled until a build succeeds. It
sends that build even if local files subsequently change. Choose Build again to
include those edits. Build artifacts live in the current host process, so
restarting `botlab run` requires another build before deploying.

The run menu's **Load project** directly connects the current host process's
last successful build. Connect the target, then build and deploy that version
before loading it. Load project remains disabled until that exact version is
available on the connected target. If you build a newer version, deploy it before
loading again. This action does not fall back to an older deployment.

To choose another project or a historical version, open Target manager's
**Deployed projects** tab, expand a project and choose **Load version** for that
exact deployment. Browsing or expanding a project does not connect it or change
the local editor files. The toolbar shows the connected project and its version.

Several projects and versions can remain deployed, but only one project/session
can own execution at a time. The manager provides independent target browsing,
project scanning, version details, version/project switching, and deletion of a
single version or an entire project. Switching requires the browsed target to
be the connected target, and rejects stale target settings or deleted versions
without changing the current selection. Deletion refreshes both the manager and
the connected target's project inventory. Viewing or loading a deployed version
does not change the local editor source. For a fresh build from the editor, use **Run on Target**.
**Run** in the separate-operation menu preserves the chosen version and requires matching
local source and model files. A mismatch leaves that selection intact and asks
you to open the corresponding local project revision. To reproduce an older
controller/model combination, restore the matching local project revision first.

Model execution occurs in a separate worker process so a stalled native backend
can be terminated while the management Agent remains available. Timeouts bound the wait for failures. Scheduling remains best effort. A disconnect stops the
session. This model-service mode does not continue a standalone controller on
the board.

## Target files and project identity

The default root is `~/botlab`. Set another dedicated root when adding the target
with `--root`. Do not use a symlink or a general-purpose system directory.

```text
~/botlab/
├── agent/
│   ├── releases/<agent-content-id>/
│   │   ├── package/botlab/          # SDK Python source
│   │   ├── deps/                    # Matching Linux binary/pure-Python wheels
│   │   └── manifest.json
│   ├── current -> releases/<id>
│   ├── start-agent.py
│   ├── agent.pid
│   └── agent.log
├── projects/<project-id>/
│   ├── project.json
│   ├── current                      # Selected build ID, stored as JSON
│   ├── releases/<build-id>/
│   │   ├── manifest.json
│   │   └── .deployment.json
│   └── runs/<session-id>.jsonl       # Run lifecycle events
├── objects/<sha256>.bin             # Shared payloads, including controller archives
├── runs/                            # OMO controller run records and logs
├── staging/                         # Incomplete uploads
├── cache/models/                    # Legacy direct-model session cache
└── environments/                    # Reserved. Per-project environments not implemented
```

Local projects carry their ID in `botlab.identity.json` (see the [SDK guide](../sdk-cli.md)).
The first HIL build mints it if the project does not have it yet,
exactly as `botlab run` / `botlab build` do, so a deployment is grouped under
the same ID whichever machine builds the project. Preserve this file when
updating that project. It distinguishes same-name projects, and the browser
sources sent at start are compared against the project on disk, this file
included. Releases are content-addressed and checked before loading.
Deployment stages files, verifies their hashes and embedded weights, then
atomically creates the release directory. Failed uploads leave previous releases
available. Project deletion and local target removal are independent.

OMO controller deployments use this same store when the Agent and OMO
service share a root. Both default to `~/botlab`. The browser uses the same
staging and version selection operations over the dedicated OMO pipe once
opened. The HIL build ID covers the deployment manifest, including its
project digest and resource hashes. A controller release has one project
archive. Its hash identifies the blob. The OMO host starts only an explicit
controller build from a private copy and records that build with the run.
Selecting a model-service build does not implicitly select a controller.

All deployed model-service projects currently share the provisioned Agent's
fixed ONNX Runtime environment. Arbitrary project requirements and independent
per-project dependency environments are not yet supported. The `environments`
directory does not imply those features are available. Run event logs and Agent
logs are stored on disk. The main Output terminal shows host operation logs.
It does not tail the target Agent log file.

If an existing systemd user manager is available, initialization installs and
enables a `botlab-agent-<root-id>.service` user unit. It starts at user login.
Startup at boot without a login requires user lingering to already be enabled.
BotLab reports `autostart` accurately and does not enable lingering implicitly.
Without lingering, the persistent SSH login keeps the user service alive while
BotLab is connected. It may stop after the last login ends. Reconnecting starts
the installed service again, without reinstalling or changing system permissions.
When the user manager is unavailable, provisioning starts a detached managed
process and reports `autostart: false`. A later connection can start the installed
launcher after reboot. A running Agent is reused and is not restarted by another
connection. Neither service mode automatically starts a deployed project.

## Architecture and protocol

```text
Browser: physics + controller graph
    ↕ local authenticated HTTP
Mac: onboard-magic-os Host, build/deploy, target inventory
    ↕ verified SSH tunnel
Linux: BotLab Agent, project store, isolated inference worker
    ↕
ONNX Runtime CPU
```

- `botlab.hil.devices` handles SSH trust and authentication, discovery, system inspection,
  provisioning, network adapters and local forwarding.
- `botlab.hil.host` coordinates HTTP requests, operations, sessions and metrics.
- `botlab.hil.artifacts` builds, validates and persists releases.
- `botlab.hil.agent` and `worker` manage the target and run inference.
- `botlab.hil.backends` defines the model execution interface.
- The browser toolbar and runtime live in the BotLab engine repository and are
  exported as the SDK's separately installed runtime archive.

The underlying wire format remains length-prefixed JSON protocol version 1,
with capabilities negotiated separately for project management. The Host and
updated Agent advertise `deploymentVersions: 1`. Manager version switching and
individual version deletion require this Agent capability and otherwise ask you
to update the Agent first.
Whole-project deletion remains available with older project-management Agents.
A rejected project selection preserves its existing lease when the updated
Agent explicitly confirms that validation made no changes. Transport failures
and other operation errors retain the existing disconnect behavior. Models and
builds use SHA-256 identities. Named tensors carry dtype, shape and data. Session and
sequence IDs reject stale inference results. Errors never silently switch to
local inference. Metrics measure real successful backend calls and latency.

The generic Linux adapter can be reused across compatible boards. A new
accelerator requires a compatible build or conversion path and a backend
that implements the direct Agent interface.

```python
describe()  # {backend, provider, dtypes, ...}
load(path)  # (handle, input_ports, output_ports)
infer(handle, inputs)  # named wire tensors
close(handle)
```

Factories can be supplied to a manually installed Agent as
`--backend vendor_module:create_backend`. Automatic provisioning and the current
persistent deployment format only support `onnxruntime`. Custom accelerator
build/dependency plugins are not implemented by that extension point alone.

### Compatibility with direct TCP targets

The direct TCP mode supports manually prepared targets on an isolated development network.

```bash
# On the target, with a matching SDK build and its [target] dependencies installed:
botlab agent serve --host <trusted-development-interface> --port 50052 --root ~/botlab
# On the host:
botlab target add legacy-board --endpoint <target-address>:50052
```

Direct TCP does not provide authentication or encryption. Use it only on a
trusted isolated development link. The SSH route is the standard onboarding path.
Direct targets cannot use SSH inspection, provisioning or network-management
operations. Older Agents without project capabilities only support direct model sessions.

### Gateway targets (outbound device link)

#### Browser access over SSH

See [the current browser authorization protocol](../hil.md#browser-access-over-ssh).
The examples below use the native client's credentials and independent services.

#### Native clients

The following examples assume existing native service environments with
matching credentials. OMO's two-step setup manages the services itself.
Avoid starting a second gateway or Agent on an installer-managed board.

The resident board agent connects to a device gateway on the same board over
loopback `ws://`. The user's computer reaches that gateway through SSH local
port forwarding. Only SSH needs to be reachable across machines. For a local
trial, the gateway, agent and native coordinator all run on the same computer. The gateway
relays opaque HIL v1 frames, and the inference path carries no receipts or
retry semantics.

```bash
# Native service environments supply BOTLAB_HIL_GATEWAY_TOKEN for the
# gateway and BOTLAB_HIL_TOKEN for the Agent and native coordinator.
botlab-hil-gateway --host 127.0.0.1 --port 50060

# On the board, foreground trial: the resident agent registers and redials
# after link loss:
botlab-agent connect \
  --gateway ws://127.0.0.1:50060 --device rdk-x5-desk \
  --backend onnxruntime --root ~/botlab

# On the user's computer, keep this SSH tunnel running in a separate terminal:
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
  -L 127.0.0.1:50060:127.0.0.1:50060 <user>@<board>

# In another local terminal, connect through the forwarded loopback endpoint:
botlab target add desk-x5 --gateway ws://127.0.0.1:50060 --device rdk-x5-desk
botlab run --hil desk-x5
```

#### Boot autostart (systemd user service)

Both resident processes install on the board as systemd user services. With
user lingering enabled, they start after a reboot without an open board
terminal. Keep the SSH tunnel open on the user's computer while using the services.

```bash
# Existing native service environments provide credentials for both units.
botlab-hil-gateway install \
  --host 127.0.0.1 --port 50060

botlab-agent install \
  --gateway ws://127.0.0.1:50060 --device rdk-x5-desk --root ~/botlab \
  --enable-linger

botlab-hil-gateway uninstall
botlab-agent uninstall [--root ~/botlab]
```

- The two units `botlab-hil-gateway.service` and `botlab-agent-<root-id>.service`
  live in `~/.config/systemd/user/`. The agent unit uses the same root-keyed
  name SSH provisioning writes, so installing or provisioning the same root
  takes the existing unit over — one agent service per root.
- A user unit starts at login. Boot without a login additionally needs user
  lingering. The `--enable-linger` flag runs `loginctl enable-linger` for the
  installing user. This may require sudo. The installer reports failures and
  the actual autostart state. Installation requires a systemd user manager.
- Read logs with `journalctl --user -u <unit> -f`. Uninstall removes
  the unit and the token file. Deployed projects under the root remain.

#### Byte pipes

The separate Agent can relay a service's byte stream through a named pipe.
In this legacy topology, configure the service's loopback address on the Agent.
The current paired OMO service handles its own `omo` pipe in process.

```bash
botlab-agent connect \
  --gateway ws://127.0.0.1:50060 --device rdk-x5-desk \
  --backend onnxruntime --root ~/botlab \
  --pipe omo=127.0.0.1:8766
```

`install` takes the same `--pipe` and writes it into the unit. The device
description lists the names offered (`pipes`). A coordinator opens one with
the JSON request `{"op": "pipe.open", "name": "omo"}` and receives
`{"ok": true, "pipe": "omo"}`. A name the device does not offer, or a
service that does not answer, is refused with `{"ok": false, "error": ...,
"lease_preserved": true}` and the connection stays as it was. From the reply
on, the connection carries the service's bytes in both directions, unframed —
each read goes out as it came — until either end closes. Then the
coordinator's channel is closed with it (`device agent disconnected`) and the
agent dials the gateway again at once, as after a coordinator's normal
goodbye. A service that stops reading for five seconds ends its pipe.

Gateway listeners and endpoints use loopback `ws://` only. Cross-machine
traffic passes through SSH local port forwarding. Native clients retain
bearer authentication through the `Authorization` header. Service credentials
stay in owner-only files outside projects and target settings. The current
BotLab page uses [SSH authorization](../hil.md#browser-access-over-ssh) and sends a binary first frame.

Each device can have one agent and one coordinator. A new agent registration
closes the old pairing. A second coordinator receives `device busy`. If either
side disconnects, the HIL lease ends. A clean coordinator disconnect signals
the agent to redial immediately. After an abnormal drop, the agent waits for
its `--retry-interval` (default 5 s).

Check gateway execution with [the gateway tests](https://github.com/OpenLegged/onboard-magic-os/blob/main/tests/test_hil_gateway.py).
Use the benchmark to compare the wall-clock inference rate to the project's `control_hz`.

```bash
botlab target bench desk-x5 \
  --model policy.onnx --iterations 200 --budget-ms 20
```

The report includes RTT percentiles, effective Hz and whether the serial inference
loop fits the 20 ms budget of a 50 Hz project.

Browser runs default to `127.0.0.1`. Explicit `--host 0.0.0.0` serves ordinary
local simulation on the LAN with HIL disabled. `--hil` requires loopback binding
and cannot be combined with native/headless/export/custom-adapter modes. The
local bridge uses a per-process token plus Host/Origin validation.

## Current limits

- Automatic setup requires Linux aarch64/x86_64, glibc, Python 3.10+,
  SSH and compatible ONNX Runtime CPU wheels. No MCU/RTOS support or OS flashing.
- Static positive tensor dimensions, float32, named multi-input/output models.
  Dynamic shapes, rank-zero graph tensors and ONNX external weight files are
  unsupported. A dynamic `batch` axis from training-side exports runs fine under
  plain ONNX Runtime and the browser engine, then fails HIL deployment with
  `HIL requires static, positive tensor dimensions`. Pin the axis when exporting
  (see [ONNX export](../onnx-export.md), item 4). Each deployment supports up to 32 model declarations.
  Staged deployment sends blobs in bounded chunks without an aggregate byte limit. The legacy single-frame deployment keeps its 32 MiB total
  artifact cap, and the legacy model cache a separate 256 MiB limit.
- One active owner/session. All projects use the same provisioned runtime
  dependencies. No arbitrary target-side project Python or `requirements.txt`.
- No BPU conversion, TensorRT build, full-controller deployment, hardware actuator
  output, synchronized hardware clock or hard real-time deadline guarantee.
- Network changes support macOS host services and NetworkManager targets only.
  Fresh devices still need a reachable bootstrap channel and valid credentials.

## Updating the browser engine

After changing the HIL UI or browser model execution, build the engine, export
and install its runtime together with the matching SDK build.

```bash
# In the engine checkout:
npm run build:dev
# With the updated SDK installed:
botlab ui export --botlab /path/to/BotLab --out /tmp/botlab-browser-runtime.zip
botlab ui fetch --archive /tmp/botlab-browser-runtime.zip
```

The archive contains `botlab-capabilities.json` with `hilProtocol: 1`. The CLI
rejects `--hil` with incompatible cached runtimes. Installing a Python wheel alone
does not update the browser code. No online BotLab deployment is needed.

## 分机调试

为复核早期分机实验，可将网关和 Agent 留在电脑上，板卡只运行 OMO 服务。请单独使用此拓扑，避免与自动安装的常驻服务冲突。先在没有加载原厂 ROS 环境的板端终端中启动服务。选择独立且未被占用的 ROS 域和命名空间。以下以 Humble 和域 83 为例。不要把项目运行在有原厂设备写权限的账户中。回环和 ROS 域只能限定通信范围，不能隔离不可信的 Python 代码。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=83 PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
~/.omo/runtime/current/bin/omo ros serve --listen 127.0.0.1:8766 \
  --namespace /omo --root "$HOME/.omo/simulation"
```

在 PC 上建立转发，保持这个终端打开。把 `user@board` 换成本机已核对过的 SSH 目标。

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8766:127.0.0.1:8766 user@board
```

此时 PC 端 8766 由 SSH 占用，供本机 Agent 的 `omo` 管道使用。此拓扑仅供已有[原生客户端](#native-clients)调试，不会为当前 BotLab 网页创建来源授权。纯 PC 试跑时退出该转发，在同一端口改用 `omo serve`。仿真服务不对公网监听。
