# OMO 安装、网页连接与离线回退

## 首次连接板卡

请先按[板卡安装与配对指南](hil-assistant.md)操作。两步都在打开网页的电脑上执行。电脑下载 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) `main` 的 [install_board.py](../scripts/install_board.py) 并运行。安装器识别板卡环境，下载同一分支的源码和依赖，传到板卡离线安装，启用 `omo-hil.target` 下的仿真服务、网关与 Agent。用户随后亲自在私有终端建立 SSH 隧道并查看令牌，直接填入网页。板卡无需访问外网。

首次连接成功后，直接前往[部署与切换版本](#部署与切换版本)。以下手动安装流程供电脑调试、定制 ROS 环境或维护已有设备时使用。已由两步安装配置的板卡无需再手动启动服务。CLI 控制网页属于独立流程，见[控制指南](control-assistant.md)。

## 进阶使用环境

电脑与板卡使用同一个 `onboard-magic-os` 发行包。BotLab 在检测到 `omo` 管道后自动使用板端完整控制器。未提供该管道的旧设备仍可按[旧模型 Agent 手册](hil.md)维护，其模型项目不提供 OMO 运行目标。

| 入口 | 本机软件 | 物理仿真 |
| --- | --- | --- |
| `omo serve` | Python 3.10+ 和 OMO 的 `runtime` 依赖 | BotLab 网页 |
| `omo ros serve` | 上述环境及匹配同一 Python ABI 的 ROS 2、`rclpy` 和 `std_msgs` | BotLab 网页 |
| `omo sim PROJECT --seconds 1` | Python 3.10+ 和 OMO 的 `runtime` 依赖 | 本机原生 MuJoCo |

`omo --version` 显示发行版本。`botlab --version` 显示与网页运行时归档匹配的版本。项目部署版本由 HIL 的 `build_id` 标识。已有 `from botlab import ...` 项目可沿用原入口。旧版 `botlab-python` 与 OMO 都提供 `botlab/`，必须放在独立虚拟环境中。

## 在电脑上调试（进阶）

在联网电脑的空目录中，从官方 `main` 分支安装到独立的虚拟环境。以下命令适用于 macOS 和 Linux。

```bash
python3 -m venv ~/omo-hil-venv
~/omo-hil-venv/bin/python -m pip install "onboard-magic-os[runtime] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
~/omo-hil-venv/bin/omo --version
```

安装成功后直接跳到[手动连接网页](#手动连接网页)。每个运行服务的终端先执行 `source ~/omo-hil-venv/bin/activate`。

## 手动准备离线包（进阶）

需自管离线包时，在**联网电脑**上下载[官方 main 源码 ZIP](https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip)，解压后进入含 `pyproject.toml` 的目录。也可用以下 Git 命令取得同一分支。

```bash
git clone --branch main --single-branch https://github.com/OpenLegged/onboard-magic-os.git
cd onboard-magic-os
```

构建电脑需要 Python 3.10+、pip 和 uv。以下命令使用新的目录，并假设目标为 Ubuntu 22.04、aarch64、CPython 3.10。其他目标请按实际解释器和平台调整。电脑本机验证可以省略全部 `--python-version`、`--abi`、`--implementation` 和 `--platform` 参数。

```bash
mkdir -p bundle/wheels
uv build --wheel --out-dir bundle
cp scripts/install_release.py bundle/
wheel=$(echo bundle/onboard_magic_os-*.whl)
python3 -m pip download --dest bundle/wheels --only-binary=:all: \
  --python-version 3.10 --abi cp310 --implementation cp \
  --platform manylinux2014_aarch64 --platform manylinux_2_17_aarch64 \
  --platform manylinux_2_27_aarch64 --platform manylinux_2_28_aarch64 \
  "${wheel}[runtime]" pip
shasum -a 256 "$wheel"
python3 bundle/install_release.py digest bundle/wheels
```

保存最后两行输出中的两个摘要，随版本记录单独保管。通过可信渠道把 `bundle/` 传到目标。在跨平台下载时，部分依赖的环境标记可能按下载机解释器求值。应在目标 Python 上运行下面的离线安装确认依赖完整。ROS 2 包由目标环境提供。

## 手动安装离线包（进阶）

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

## 手动连接网页

以下仅用于手动安装的环境。使用自动安装时，直接执行[配对指南](hil-assistant.md)中的第 2 步。

三个进程均在运行控制器的机器上启动。各终端先激活同一 OMO 环境。先确认没有其他进程占用这两个回环端口。若机器已有常驻网关或 Agent，核对实际服务版本和 `--pipe` 参数，避免重复实例。

1. 在终端一启动 `omo serve --listen 127.0.0.1:8766`。若使用 ROS 2，先加载该发行版的环境，确认 `python -c 'import rclpy, std_msgs'` 成功，再启动 `omo ros serve --listen 127.0.0.1:8766`。两者使用同一网页仿真节点，仿真无需原厂话题或机型 YAML。
2. 在终端二启动 `botlab-hil-gateway --host 127.0.0.1 --port 50060 --print-token`。请用户亲自在私有终端执行此命令。临时令牌只用于本次配对，不得粘贴到聊天或写入日志。
3. 在终端三执行以下命令，并按提示输入配对令牌。

```bash
botlab-agent connect --gateway ws://127.0.0.1:50060 \
  --device omo-lab --pipe omo=127.0.0.1:8766
```

4. 对远程板卡，在 PC 上用 `ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:50060:127.0.0.1:50060 user@board` 保持端口转发。本机试跑可直接连接。
5. 在 BotLab 网页的「硬件」中添加设备，填写设备 ID `omo-lab`、网关端点 `ws://127.0.0.1:50060` 和终端二的令牌。保存后，链路空闲时自动连接。未填写令牌时，右键点击设备，选「连接」并输入令牌。网页检测到 Agent 提供的 `omo` 管道后，自动使用 OMO，物理仿真留在网页。只加载可信项目，服务会执行项目 Python。网页仿真断连不会自动切到真机。

## 部署与切换版本

运行目标默认选中「HIL」。板卡计算控制指令，网页运行仿真。「真机」置灰，当前设备尚未支持真机输出。仅运行可信项目，项目启动时会在设备上执行 Python 代码。

- 同机时，`botlab-agent connect` 与 `omo serve` 或 `omo ros serve` 默认共用 `~/botlab`。已有自定义目录时，给两者指定相同的绝对 `--root`。首次共用前，先停止使用该目录的旧版 Agent 并升级到同一个 OMO 包，避免旧进程清理新进程的分块上传。不同机器或不同根目录的历史各自保留，SSH 转发只提供连接。
- 先应用项目修改，再从设备的「已部署项目」中点「部署当前项目」，或按构建 ID 选择已有的控制器版本。网页按原 HIL 项目身份分组，保留版本历史。重复部署会选中相同的构建。部署和切版都不会启动控制器。
- 展开「HIL 设置」调整运行时长和节拍。等设备确认版本、网页仿真就绪后，在顶部点「运行 HIL」，可在「设备详情与日志」中查看运行日志。顶部「停止」结束本次会话。等停止确认后可切版，再点「运行 HIL」会开启新会话。重连时可分别核对当前选择和上次实际运行的构建。
- 原 HIL 的 `projects/<id>/releases/<build_id>` 与 `current` 继续使用。早期 OMO 原型在 `~/.omo/serve` 等目录按 tar 摘要保存的项目和 `selected` 文件保留原样。这些记录缺少完整 HIL 清单，请从可信源项目重新部署一次。旧运行日志可在原目录查询。只在显式使用原目录作为 `--root` 时，服务才会读取其中的运行记录。

### 分机调试（进阶）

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

接着在 PC 上执行[手动连接网页](#手动连接网页)中的网关和 Agent 命令，Agent 可加 `--backend onnxruntime --root "$HOME/.omo/agent"`。此时 PC 端 8766 由 SSH 占用。纯 PC 试跑时退出该转发，在同一端口改用 `omo serve`。两种路径均可通过网关配对，仿真服务不对公网监听。

### 两个可直接打开的项目

在仓库根目录运行原生对照命令，或从 BotLab 网页打开表中对应目录。每个目录只包含项目入口、资源与控制器。网页需要在模块顶层声明模型资源，以便在应用项目时建立资源清单。

| 项目 | 运行 2 秒的对照命令 | 第 100 步结束时的关节值 |
| --- | --- | --- |
| [固定基座双关节](../examples/arm) | `omo sim examples/arm --seconds 2` | `joint0=+0.697823 joint1=-1.363218` |
| [浮动基座与 ONNX](../examples/floating-arm) | `omo sim examples/floating-arm --seconds 2` | `pitch=+0.100000 roll=-1.294686` |

在「硬件」中连接设备，确认网页已识别 OMO。在「已部署项目」中部署当前项目并核对构建 ID。将节拍设为「逐帧」（锁步），运行时长设为 2 秒，在顶部点「运行 HIL」。检查 100 条已接受指令、0 条拒绝及停止确认。切到「按周期」运行时另看步间隔。浏览器调度慢或控制器超时可能使指令过期，不能通过放宽限位或自动重发消除超期。

设备管理在场景就绪前也可用。若要让网页读真机检查结果，先在单独的只读采样环境按[机型说明](../adapters/README.md)生成检查文件，再给仿真服务增加 `--inspection /absolute/path/capture.json`。在「设备详情与日志」中点「读取真机检查记录」，网页读取本地文件的摘要和修改时间，显示实际写入者、端点、采样数和时间戳异常。需重新采样才会更新。原始样本、设备代号和校准记录留在本地。该文件不会被当作仿真反馈。服务只接受 `output_enabled: false` 的检查记录。

## 升级与回退

### 由板卡安装器管理的服务

先在网页停止项目、核对结果并断开设备。记录项目和构建 ID，保留原有服务配置、设备凭据及项目目录。在电脑上用 `ssh user@board.local 'systemctl --user stop omo-hil.target'` 停止该板的服务，替换为已确认的 SSH 目标。升级时回到[两步安装指南](hil-assistant.md)，从空目录重新安装并配对。

需要回退时，先确认 `~/.omo/runtime/previous` 指向要恢复的有效版本。在电脑上从[官方 main](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/install_release.py) 获取 `install_release.py`，通过 SCP 传入板卡的独立工作目录。自动安装完成后会清理上传目录，因此不要假设板上保留了该脚本。以下操作在板卡该目录中执行，适用于默认设备 `omo-lab` 和由同一安装器管理的兼容版本。

```bash
python3 -I install_release.py --root ~/.omo/runtime rollback &&
  python3 -I ~/.omo/runtime/board_services.py install --device omo-lab
```

三个 systemd 用户服务都绑定具体发行目录。第一条命令校验并恢复 `current`，第二条命令按恢复后的发行目录重新生成服务配置并启动。核对版本和服务状态，再执行配对指南的第 2 步。若旧版本需要不同的服务配置，先恢复该版本的匹配配置。服务启动失败时保留错误信息，先核对版本、端口与现有进程。

### 手动安装的发行包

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
