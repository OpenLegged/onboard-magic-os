# OMO 安装、网页连接与离线回退

## 选择运行环境

OMO 使用同一个 `onboard-magic-os` 发行包。PC 和板卡都能运行完整控制器。只运行模型推理的旧 SSH Agent 仍由 `botlab target provision` 管理，详见[模型推理 HIL](hil.md)。

| 入口 | 本机软件 | 物理仿真 |
| --- | --- | --- |
| `omo serve` | Python 3.10+ 和 OMO 的 `runtime` 依赖 | BotLab 网页 |
| `omo ros serve` | 上述环境及匹配同一 Python ABI 的 ROS 2、`rclpy` 和 `std_msgs` | BotLab 网页 |
| `omo sim PROJECT --seconds 1` | Python 3.10+ 和 OMO 的 `runtime` 依赖 | 本机原生 MuJoCo |

`omo --version` 显示发行版本。`botlab --version` 显示与网页运行时归档匹配的版本。项目部署版本由 HIL 的 `build_id` 标识。已有 `from botlab import ...` 项目可沿用原入口。旧版 `botlab-python` 与 OMO 都提供 `botlab/`，必须放在独立虚拟环境中。

## 联网电脑上准备离线包

从选定的 OMO 源码版本构建。以下命令使用新的目录，并假设目标为 Ubuntu 22.04、aarch64、CPython 3.10。其他目标请按实际解释器和平台调整。电脑本机验证可以省略全部 `--python-version`、`--abi`、`--implementation` 和 `--platform` 参数。

```bash
mkdir -p bundle/wheels
uv build --wheel --out-dir bundle
cp scripts/install_release.py bundle/
wheel=$(echo bundle/onboard_magic_os-*.whl)
python3 -m pip download --dest bundle/wheels --only-binary=:all: \
  --python-version 3.10 --abi cp310 --implementation cp \
  --platform manylinux2014_aarch64 --platform manylinux_2_17_aarch64 \
  --platform manylinux_2_27_aarch64 --platform manylinux_2_28_aarch64 \
  "$wheel[runtime]" pip
shasum -a 256 "$wheel"
python3 bundle/install_release.py digest bundle/wheels
```

保存最后两行输出中的两个摘要，随版本记录单独保管。通过可信渠道把 `bundle/` 传到目标。在跨平台下载时，部分依赖的环境标记可能按下载机解释器求值。应在目标 Python 上运行下面的离线安装确认依赖完整。ROS 2 包由目标环境提供。

## 在目标机安装

在 `bundle/` 中运行。把环境变量 `OMO_SHA256` 和 `DEPS_SHA256` 分别设为构建时保存的 wheel 摘要和依赖目录摘要。使用与目标 ROS 匹配的 Python。安装器只读取本地 wheel，过滤目录中旧的 `botlab_python` 和其他 OMO 版本，校验所选 wheel、依赖摘要、安装文件及四个 CLI，成功后切换 `current`。Linux 和 macOS 支持这种版本目录安装。

```bash
python3 install_release.py --root ~/.omo/runtime install onboard_magic_os-*.whl \
  --wheelhouse wheels --sha256 "$OMO_SHA256" --wheelhouse-sha256 "$DEPS_SHA256"
export PATH="$HOME/.omo/runtime/current/bin:$PATH"
omo --version
botlab --version
botlab-agent connect --help
```

系统缺少 `ensurepip` 时，可在安装命令末尾加 `--pip wheels/pip-*.whl`，直接使用已核验的 pip wheel。目标上已有 uv 时也可加 `--uv "$(command -v uv)"`。两个选项任选一个。默认安装方式需要 Python 的 `venv` 和 `ensurepip` 模块。安装器不会写入系统 Python、原厂 ROS 目录、项目、校准文件或服务配置。

## 连接网页

三个进程均在运行控制器的机器上启动。各终端先激活同一 OMO 环境。先确认没有其他进程占用这两个回环端口。若机器已有常驻网关或 Agent，核对实际服务版本和 `--pipe` 参数，避免重复实例。

1. 在终端一启动 `omo serve --listen 127.0.0.1:8766`。若使用 ROS 2，先加载该发行版的环境，确认 `python -c 'import rclpy, std_msgs'` 成功，再启动 `omo ros serve --listen 127.0.0.1:8766`。两者使用同一网页仿真节点，仿真无需原厂话题或机型 YAML。
2. 在终端二启动 `botlab-hil-gateway --host 127.0.0.1 --port 50060 --print-token`。临时令牌只用于本次配对，避免写入共享日志。
3. 在终端三执行以下命令，并按提示输入配对令牌。

```bash
botlab-agent connect --gateway ws://127.0.0.1:50060 \
  --device omo-lab --pipe omo=127.0.0.1:8766
```

4. 对远程板卡，在 PC 上用 `ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:50060:127.0.0.1:50060 user@board` 保持端口转发。本机试跑可直接连接。
5. 在支持 OMO 协议的 BotLab 网页中打开设备网关，使用 `ws://127.0.0.1:50060`、设备 ID `omo-lab` 和令牌配对。应用兼容项目，打开 OMO，确认设备、模式、模型就绪与部署版本后再运行。只加载可信项目，服务会执行项目 Python。网页仿真断连不会自动切到真机。

### 部署与切换版本

- 同机时，`botlab-agent connect` 与 `omo serve` 或 `omo ros serve` 默认共用 `~/botlab`。已有自定义目录时，给两者指定相同的绝对 `--root`。首次共用前，先停止使用该目录的旧版 Agent 并升级到同一个 OMO 包，避免旧进程清理新进程的分块上传。不同机器或不同根目录的历史各自保留，SSH 转发只提供连接。
- 先应用当前修改，再点部署。网页按原 HIL 的项目身份分组，保留原有版本。重复部署会选中相同的构建。上传、切换版本都不会启动控制器。已有多版时，可从 OMO 设备行选择构建 ID，等设备确认再点运行。运行中需先停止，停止后才能在此切版。
- 模型和控制器可属于同一项目。选中模型版时，先在 OMO 中明确选择一个控制器版。模型面板仅管理模型版本。网页重连时，当前选择和上次实际运行的构建可能不同，可分别核对。
- 原 HIL 的 `projects/<id>/releases/<build_id>` 与 `current` 继续使用。早期 OMO 原型在 `~/.omo/serve` 等目录按 tar 摘要保存的项目和 `selected` 文件保留原样。这些记录缺少完整 HIL 清单，请从可信源项目重新部署一次。旧运行日志可在原目录查询。只在显式使用原目录作为 `--root` 时，服务才会读取其中的运行记录。

### 网关留在 PC，控制器移到板卡

这是本次实测的连接方式。网关和 Agent 在 PC 上运行，板端只需 OMO 服务。先在没有加载原厂 ROS 环境的板端终端中启动服务。选择独立且未被占用的 ROS 域和命名空间。以下以 Humble 和域 83 为例。不要把项目运行在有原厂设备写权限的账户中。回环和 ROS 域只能限定通信范围，不能隔离不可信的 Python 代码。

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

接着在 PC 上执行上一节的网关和 Agent 命令，Agent 可加 `--backend onnxruntime --root "$HOME/.omo/agent"`。此时 PC 端 8766 由 SSH 占用。纯 PC 试跑时退出该转发，在同一端口改用 `omo serve`。两种路径均可通过网关配对，仿真服务不对公网监听。

### 两个可直接打开的项目

在仓库根目录运行原生对照命令，或从 BotLab 网页打开表中对应目录。每个目录只包含项目入口、资源与控制器。网页需要在模块顶层声明模型资源，以便在应用项目时建立资源清单。

| 项目 | 运行 2 秒的对照命令 | 第 100 步结束时的关节值 |
| --- | --- | --- |
| [固定基座双关节](../examples/arm) | `omo sim examples/arm --seconds 2` | `joint0=+0.697823 joint1=-1.363218` |
| [浮动基座与 ONNX](../examples/floating-arm) | `omo sim examples/floating-arm --seconds 2` | `pitch=+0.100000 roll=-1.294686` |

打开硬件树中的设备并连接网关，启用 OMO，选择锁步。确认设备版本，部署当前项目，核对构建 ID 并运行 2 秒。检查 100 条已接受指令、0 条拒绝及停止确认。切到按周期运行时另看步间隔。浏览器调度慢或控制器超时可能使指令过期，不能通过放宽限位或自动重发消除超期。

设备管理在场景就绪前也可用。若要让网页读真机检查结果，先在单独的只读采样环境按[机型说明](../adapters/README.md)生成检查文件，再给仿真服务增加 `--inspection /absolute/path/capture.json`。网页读取本地文件的摘要和修改时间，显示实际写入者、端点、采样数和时间戳异常。需重新采样才会更新。原始样本、设备代号和校准记录留在本地。该文件不会被当作仿真反馈。服务只接受 `output_enabled: false` 的检查记录。

## 升级与回退

1. 先停止并核对会话结果。记下项目 ID、构建 ID、运行配置、机型 YAML 与校准版本，备份原配置和服务文件。安装器只管理程序和依赖。项目记录保留在服务的 `--root`，默认是 `~/botlab`。
2. 在相同安装根目录运行新版安装命令。相同解释器 ABI、wheel 和依赖摘要会复用已有目录，即使版本号相同，内容不同也会生成独立目录。安装失败保留当前环境。发行记录及依赖摘要分别位于 `current/release.json` 和 `current/dependencies.sha256`。
3. 新进程从 `current/bin` 启动。已在运行的进程仍使用原版本，需在停止并确认后重启。服务文件若指向固定解释器路径，需核对该路径并按新环境更新，保留原服务和配置备份。
4. 若新版本不符合预期，停止新进程并执行 `python3 install_release.py --root ~/.omo/runtime rollback`。命令会先重新验证上个环境。恢复匹配的配置与校准，再用 `~/.omo/runtime/current/bin/omo --version` 核对并重启。首次从独立旧 SDK 迁移时，旧环境仍在原路径，可切回原服务配置。回退不重新下发任何控制请求。

旧仓库退役前还需核对 BotLab 网页安装提示、发布附件、部署流水线与已有设备均已迁移。保留历史发行物、版本记录和可用的回退路径。

### 从独立 SDK 迁移常驻 Agent

1. 记录原来的解释器、服务单元名、设备 ID、网关地址和 Agent 的绝对 `--root`。保留旧虚拟环境，把项目、配置、校准、日志、服务单元及其环境文件留在版本目录之外。对要修改的配置先做带权限的私有备份，标记匹配的发行摘要。令牌文件只允许服务用户读取。
2. 切换前先停止控制会话。安装器只执行可执行文件的版本或帮助检查，现有进程仍在原环境运行。用 `systemctl --user list-units --all 'botlab-agent-*.service'` 查询用户服务，同时核对有无手动启动、容器或其他服务管理器托管的同设备进程。
3. 在原服务管理器中停止旧 Agent，确认进程退出、网关不再显示该设备。沿用原来的唯一服务单元、设备 ID、环境文件及存储根路径，更新该单元的解释器到 `~/.omo/runtime/current/bin/python` 对应的绝对路径。完整控制器需要在原有 `-m botlab.hil.agent connect` 参数中加入 `--pipe omo=127.0.0.1:8766`。Linux 用户服务按存储根目录生成单元名，换根目录会生成另一个单元。不要同时运行手动的 `connect` 或重复注册另一个服务。
4. 对 systemd 用户服务执行 `systemctl --user daemon-reload`，再用 `systemctl --user start "$AGENT_UNIT"` 启动已确认的原单元。检查 `systemctl --user show "$AGENT_UNIT" -p MainPID -p NRestarts`、网关单次注册和设备 ID。反复掉线重连时先停服务排查重复实例。网关会接受同 ID 的新连接，单看在线设备数量无法排除两个进程抢占。
5. 首次从旧 SDK 迁移后，`rollback` 只认识已安装的 OMO 版本。需要恢复独立 SDK 时先停新 Agent，恢复原单元、旧解释器路径和匹配配置，再启动旧 Agent。禁止将 OMO 版本的 `--pipe` 参数直接交给未支持它的旧版。确认程序版本、设备身份、项目与校准记录匹配后再恢复使用。

### 本机离线迁移验收

使用独立开发环境及可信的本机 wheel。以下四个路径由测试人员提供，依赖目录要同时覆盖新旧包和当前 Python ABI。

```bash
export OMO_TEST_LEGACY=/path/to/botlab_python-0.4.1-py3-none-any.whl
export OMO_TEST_PREVIOUS=/previous/onboard_magic_os-0.1.0a1-py3-none-any.whl
export OMO_TEST_WHEEL=/candidate/onboard_magic_os-0.1.0a1-py3-none-any.whl
export OMO_TEST_WHEELHOUSE=/path/to/wheels
python -m pytest tests/test_install_release.py tests/test_install_release_migration.py -rs
```

测试在临时目录安装旧包和两个摘要不同的 OMO 包，经本机回环网关检查 Agent 切换、重启、重复安装、摘要错误、回退及原文件保留。它只重启测试进程，不调用 systemd、不连接板卡。目标机开机自启和真实用户配置迁移需另行验收。
