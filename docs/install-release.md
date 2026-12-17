# OMO 安装、网页连接与离线回退

## 首次连接板卡

请先按[板卡安装与配对指南](hil-assistant.md)操作。两步都在打开网页的电脑上执行，板卡无需访问外网。

**第 1 步安装或升级。** 电脑从 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) 的 `main` 分支下载并运行 [install_board.py](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/install_board.py)。安装器通过 SSH 预检板卡，在电脑上构建 OMO wheel、下载板端依赖，再传到板卡离线安装，并配置设备和 `omo-hil.target` 下的 systemd 用户单元。首次安装不启动服务，也不启用登录自启。安装器保留原自启设置，需替换运行中服务时会中止。已有设备请先看[升级与回退](#由板卡安装器管理的服务)。

首次安装默认生成设备 ID（`omo-` 后接 16 个随机十六进制字符）。可在手动安装区填写自定义 ID，或在 Python 调用的 SSH 地址后加 `--device ID`。设备 ID 限 1–64 个 ASCII 字母、数字、下划线或连字符，不能以 `-` 开头。内部凭据由板卡自动生成和保留，不写入 BotLab 项目。

**第 2 步按需启动服务并连接。** 在「硬件 → 添加设备 → 安装引导」的手动安装区填入 SSH 地址。引导将当前网页来源填入 `board_services.py connect --origin`。复制第 2 条命令到电脑终端运行。SSH 建立端口转发，脚本检查并按需启动 OMO 服务，确认网关就绪后授权网页。它不会重启已有服务或启动项目。

核对终端显示的网页来源，回到「添加设备」，只填设备 ID 和网关地址（默认 `ws://127.0.0.1:50060`），保存后点「连接」。保持 SSH 会话即可在刷新同一网站后重连。断开前在网页停止项目并等设备确认，再按 Ctrl+C 结束转发。此操作撤销本次网页连接授权，服务可继续运行。若服务已停止，下次连接只需重做第 2 步。

来源由协议、主机和端口确定。更换来源后，先关闭旧隧道，再用新网站生成的第 2 条命令授权。来源校验可以阻止其他网站的浏览器请求，但电脑或板卡上的本地进程可以伪造 `Origin`。只在可信电脑和板卡上使用。

首次连接成功后，直接前往[部署与切换版本](#部署与切换版本)。以下手动安装流程供电脑调试、定制 ROS 环境或维护已有设备时使用。已由两步安装配置的板卡无需再手动启动服务。CLI 控制网页属于独立流程，见[控制指南](control-assistant.md)。

## 进阶使用环境

网页用户只需在板卡安装 `onboard-magic-os`。电脑如需[本地 SDK 和 CLI](sdk-cli.md)，可安装同一个发行包。BotLab 在已配对设备上检测到 `omo` 管道后启用[完整控制器 HIL](hil.md)。既有部署可查阅[旧模型 Agent 手册](archive/model-service.md)或[分机调试记录](archive/model-service.md#分机调试)。

以下入口共用 Python 3.8+ 和 OMO 的 `runtime` 依赖。持续集成覆盖标准 CPython 3.8 至 3.13。3.8、3.9 主要面向依赖旧系统 Python 的板卡。新环境建议选用仍在维护、与设备 ROS 和消息包兼容的 Python 版本。

Python 3.8 和 3.9 解析到 `websockets` 13.1 和 MuJoCo 3.2 或 3.3 系列。离线安装还要求目标架构、解释器 ABI 和 glibc 版本对应的二进制包齐全。板端按目标 Python 的头文件重新编译 C++ 扩展，不能直接复制其他 Python 版本的扩展。

| 入口 | 用途 | 板内通信 |
| --- | --- | --- |
| `omo serve --device ID` | 安装器托管的配对服务，默认监听 `127.0.0.1:50060` | 支持 ROS 1 和 ROS 2，未配置 ROS 时使用本地进程通道 |
| `omo serve`（无设备 ID） | 供外部 Agent 接入的管道，默认监听 `127.0.0.1:8766` | 本地进程通道 |
| `omo ros serve`（无设备 ID） | 供外部 Agent 接入的 ROS 管道，默认监听 `127.0.0.1:8766` | 需要 ROS 1 或 ROS 2 及对应的 Python 运行时和 `std_msgs` |
| `omo sim PROJECT --seconds 1` | 用本机 MuJoCo 离线验证项目 | 无需配对或 ROS |

带 `--device` 的服务需要板端内部凭据 `BOTLAB_HIL_GATEWAY_TOKEN`。两步安装由 systemd 从私有的 `~/.omo/runtime/board.env` 注入，用户无需查看或填写。按第 2 步启动即可。单独运行无设备 ID 的管道不会创建配对网关或授权网页。

配对服务按 `OMO_ROS_VERSION`、`ROS_VERSION` 的顺序选择版本。未指定时先查找 `rclpy`，再查找 `rospy`。使用 ROS 1 进行配对 HIL 时请先启动本机 ROS Master。环境脚本 `OMO_ROS_SETUP` 和版本选择规则见[板端依赖](real-ros-port.md#板端依赖)。

普通 HIL 的 ROS 话题使用 `std_msgs/String`，无需原厂消息包。真机调试或带有真机阻尼步骤的 HIL 还需要对应的原厂接口。安装器不安装 ROS 或原厂消息包。

`omo --version` 显示发行版本。核对板卡实际安装内容时，查看 `~/.omo/runtime/current/release.json` 的 `id`，它由 Python ABI、wheel 摘要和依赖集合摘要决定。同一个版本号可以对应多次构建。`botlab --version` 用于匹配本地网页运行时归档。板卡上的项目以 `project_id` 分组，`build_id` 标识每个部署版本。

已有 `from botlab import ...` 项目可沿用原入口。旧版 `botlab-python` 与 OMO 都提供 `botlab/`，必须放在独立虚拟环境中。

## 执行内核

两步安装的第 1 步会在目标机离线构建 C++ 扩展，使用目标机已有的 `c++`、C++17 标准库和对应的 CPython 开发头文件。在 libstdc++ 9、10 上，原生 JSON 编解码器使用 CPython 的浮点转换接口。电脑打出的通用 wheel 携带 C++ 源码。控制内核缺少构建工具或编译失败时，安装器显示提示，继续使用同一包中的 Python 执行路径。已编译的扩展若加载或完整性检查失败，安装器会中止切换。

安装器分别检测 ROS 1 和 ROS 2 的 C++ 开发环境。缺少相应 SDK 或工具时跳过该扩展。开始构建后若编译或导入失败，安装会在切换前中止。独立开发环境可先加载对应 ROS 的 `setup.bash`，再用运行 OMO 的 Python 执行表中的构建命令。

| ROS 版本 | 所需 SDK | 独立构建命令 | 配对 HIL 和真机的话题收发 |
| --- | --- | --- | --- |
| ROS 1 | `roscpp` 头文件、库及 Boost 依赖 | `python -m omo._build_ros1` | 优先加载 `omo._ros1_native`，缺少时使用 `rospy` |
| ROS 2 | `rclcpp`、`rcl` 及消息类型支持库 | `python -m omo._build_ros` | 优先加载 `omo._ros_native`，缺少时使用 `rclpy` |

两个版本都需要相应的 [Python 运行时与消息包](real-ros-port.md#板端依赖)。原生扩展只负责话题，服务调用仍由 Python 完成。独立运行 `omo ros sim`、`omo ros host` 或 `omo ros relay` 也使用 Python 收发。已安装的原生扩展加载失败时，配对 HIL 和真机会报告错误。

在板上可用下列命令查看当前版本的构建结果。运行记录的 `runtime.kernel` 仅标记控制内核。ROS 扩展的实际加载还需要匹配的 ROS 环境和消息类型库。

```bash
~/.omo/runtime/current/bin/python -I -c 'from omo._kernel import native; print("cpp" if native else "python")'
~/.omo/runtime/current/bin/python -I -c 'from importlib.util import find_spec; print("ROS 1 C++" if find_spec("omo._ros1_native") else "ROS 1 Python")'
~/.omo/runtime/current/bin/python -I -c 'from importlib.util import find_spec; print("ROS 2 C++" if find_spec("omo._ros_native") else "ROS 2 Python")'
```

安装器将本机生成的扩展摘要记入该版本的 `release.json`。原包和依赖未变时，重复安装会复用已验证的环境。若补装编译工具，下一份新版本会重新构建。不要在已激活的版本目录里手动替换二进制文件。

## 在电脑上调试（进阶）

在联网电脑的空目录中，从官方 `main` 分支安装到独立的虚拟环境。以下命令适用于 macOS 和 Linux。

```bash
python3 -m venv ~/omo-hil-venv
~/omo-hil-venv/bin/python -m pip install "onboard-magic-os[runtime] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip"
~/omo-hil-venv/bin/omo --version
```

直接用 pip 安装后默认走 Python 路径。要在这个独立环境启用 C++，执行 `~/omo-hil-venv/bin/python -m omo._build_native`，然后重新启动程序。源码开发时用 `PYTHONPATH=src python -m omo._build_native`。上述显式构建命令会报告编译错误。

安装成功后先执行 `source ~/omo-hil-venv/bin/activate`。可用 `omo sim` 做原生对照，或用 `omo serve` 调试本机控制器服务。网页连接板卡请使用[两步安装指南](hil-assistant.md)。

### ROS 1 本机回环测试

在源码仓库根目录运行以下命令。使用已安装本项目 `dev` 依赖且能导入 `rosmaster`、`rospy`、`std_msgs`、`sensor_msgs` 和 `std_srvs` 的独立环境。测试使用临时 Master、本机回环地址和模拟的设备或网页。先在未构建扩展的环境验证 Python 路径，再构建 ROS 1 扩展并复测。用 `-rs` 查看跳过的测试及原因。

```bash
python -m pytest -rs tests/omo/test_ros1_graph.py tests/omo/test_ros1_loopback.py tests/omo/test_ros1_hil.py
python -m omo._build_ros1
python -m pytest -rs tests/omo/test_ros1_loopback.py tests/omo/test_ros1_hil.py tests/omo/test_ros1_stream.py
```

- `test_ros1_graph.py` 检查启动时的注册核对、运行中的拓扑变化，以及 Master 查询延迟或暂时失败时的后台重试。
- `test_ros1_loopback.py` 检查话题发现、关节与 IMU 采样、指令映射和独立阻尼。
- `test_ros1_hil.py` 检查配对 HIL 跨进程传递状态、指令、回执和原地重置。
- `test_ros1_stream.py` 以 500 Hz 为目标，检查周期发送和测量时间回传。测试还会模拟关节顺序变化、人工接管、第二个发布者、反馈停更、目标过期、连接租约失效和驱动断连，并从接收端核对停发。

虚拟回环只能验证本机的软件路径。实际频率和抖动请在目标设备上通过[板端逐帧耗时](real-ros-port.md#板端逐帧耗时)核对。

## 手动准备离线包（进阶）

需自管离线包时，在**联网电脑**上下载[官方 main 源码 ZIP](https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip)，解压后进入含 `pyproject.toml` 的目录。也可用以下 Git 命令取得同一分支。

```bash
git clone --branch main --single-branch https://github.com/OpenLegged/onboard-magic-os.git
cd onboard-magic-os
```

构建电脑需要 Python 3.8+、pip 和 uv。以下命令使用新的目录，并假设目标为 Ubuntu 22.04、aarch64、CPython 3.10。对于 Ubuntu 20.04 上的 CPython 3.8，请把版本和 ABI 换成 `--python-version 3.8 --abi cp38`，并按板端 glibc 版本选择平台标签。其他目标请按实际解释器和平台调整。电脑本机验证可以省略全部 `--python-version`、`--abi`、`--implementation` 和 `--platform` 参数。

```bash
mkdir -p bundle/wheels
uv build --wheel --out-dir bundle
cp scripts/install_release.py scripts/board_services.py bundle/
wheel=$(echo bundle/onboard_magic_os-*.whl)
python3 -m pip download --dest bundle/wheels --only-binary=:all: \
  --python-version 3.10 --abi cp310 --implementation cp \
  --platform manylinux2014_aarch64 --platform manylinux_2_17_aarch64 \
  --platform manylinux_2_27_aarch64 --platform manylinux_2_28_aarch64 \
  "${wheel}[runtime]" pip
shasum -a 256 "$wheel"
python3 bundle/install_release.py digest bundle/wheels
```

保存最后两行输出中的两个摘要，随版本记录单独保管。通过可信渠道把 `bundle/` 传到目标。在跨平台下载时，部分依赖的环境标记可能按下载机解释器求值。应在目标 Python 上运行下面的离线安装确认依赖完整。所选 ROS 版本的包由目标环境提供。

## 手动安装离线包（进阶）

以下为自管发行包的安装步骤，支持 Linux 和 macOS。**已有安装器托管服务的板卡先按[托管服务升级流程](#由板卡安装器管理的服务)停止服务。** 单独运行 `install_release.py` 会切换 `current`，不会更新服务绑定的发行目录。

在 `bundle/` 中运行。把环境变量 `OMO_SHA256` 和 `DEPS_SHA256` 分别设为构建时保存的 wheel 摘要和依赖目录摘要。使用与目标 ROS 匹配的 Python。安装器只读取本地 wheel，过滤依赖目录中旧的 `botlab_python` 和其他 OMO 版本，校验所选 wheel、依赖摘要、安装文件及四个 CLI，成功后切换 `current`。

```bash
python3 install_release.py --root ~/.omo/runtime install onboard_magic_os-*.whl \
  --wheelhouse wheels --sha256 "$OMO_SHA256" --wheelhouse-sha256 "$DEPS_SHA256"
export PATH="$HOME/.omo/runtime/current/bin:$PATH"
omo --version
botlab --version
botlab-agent connect --help
```

系统缺少 `ensurepip` 时，可在安装命令末尾加 `--pip wheels/pip-*.whl`，直接使用已核验的 pip wheel。目标上已有 uv 时也可加 `--uv "$(command -v uv)"`。两个选项任选一个。默认安装方式需要 Python 的 `venv` 和 `ensurepip` 模块。安装器不会写入系统 Python、原厂 ROS 目录、项目及其标定数据或服务配置。

## 手动连接网页

使用自动安装时，直接执行[连接指南](hil-assistant.md)中的第 2 步。以下命令仅用于手动安装上述离线包、支持 systemd 用户服务的 Linux 板卡。

确认板卡回环端口 50060 没有被其他服务占用。若已有网关或 Agent，先核对服务归属和版本，避免重复实例。在板卡的 `bundle/` 目录执行以下命令。首次配置需要自定义设备 ID 时，可在命令末尾加 `--device ID`。

```bash
python3 -I board_services.py install
```

服务脚本把 `omo-hil-controller.service` 绑定到已验证的发行版本，运行 `omo serve --device <设备 ID> --listen 127.0.0.1:50060`。网关、Agent 和通用仿真服务在同一进程内。升级时，安装器只会移除由它管理且已停止的旧网关和 Agent 单元，保留设备 ID、内部凭据和 `~/botlab` 项目目录。回到电脑执行[连接指南](hil-assistant.md)第 2 步，按需启动服务并授权网页。仅转发端口不会授权网页访问设备。网页仿真断连不会自动切到真机。

## 部署与切换版本

在编辑或演示模式下，配对 OMO 后默认使用[网页 HIL](hil.md)。启动按钮可能显示「运行」或「实时仿真」。板卡计算控制指令，网页运行仿真。通过顶栏的[真机调试](real-ros-port.md)进入数据采集、标定和「真机运行」。仅运行可信项目，项目启动时会在设备上执行 Python 代码。

- 每个项目只有一个「当前版本」。重开同一内置示例沿用同一部署 ID。旧版生成的随机 ID 仍分开显示，避免合并同名的独立项目。
- 在「已部署项目」中点「部署当前项目」会编译工作区的最新内容，部署并将该构建设为当前版本。相同内容复用已有版本。也可点「选择此版本」切换到历史控制器。两种操作都不会启动控制器。
- 顶部运行菜单的「编译」只编译工作区。「部署」编译并部署，不启动控制器。
- 项目可在 `config/sim2real.yaml` 的 `lifecycle` 声明[启停步骤](sim2real.md#板端控制权交接)。首次使用或授权范围变化时，在 BotLab 核对设备、版本、命令及参数。勾选同意并点「保存授权」后，需再次手动启动。授权保存在板卡，关闭 SSH 不会清除它。**HIL 也可能影响真机支撑和使能状态。** 配置阻尼后需通过真机输出检查，正常结束并确认仿真停止后会向真机关节发布阻尼指令。
- 启动 HIL 时网页自动编译、部署，等设备确认版本和场景就绪后再启动。工作区有修改或构建首次部署时，该构建成为当前版本。工作区未改且构建已部署时，沿用所选的当前版本。历史控制器仍使用网页当前场景，请确认二者匹配。编译失败不会部署或启动。
- 首个物理步完成后可以暂停。暂停会保留控制器进程和仿真状态。工作区未改时可从原处继续。暂停中修改工作区后，再次启动会结束旧会话并重新编译、部署。
- 暂停时保持网页与设备连接。网页持续发送暂停心跳，断线或浏览器冻结过久仍会超时。若板端未声明支持暂停，请先停止运行并升级 OMO。
- 「停止」结束运行并保留画面。「重置」回到初始状态。运行中重置且工作区未改时，用同一构建从头运行。暂停后重置会回到初始状态并等待下一次运行。
- 点击「停止」并等设备确认后可删除单个版本或整组控制器版本。确认后会从板卡移除对应构建，不影响本地工作区。删除当前版本会选中剩余的最新版本。删除最后一个版本会清理该项目的部署记录。整组删除逐个执行，中途失败可刷新查看剩余版本。
- 网页按项目控制周期运行，无需设置时长。在「指标」中查看项目指标和推理耗时，右键已连接的设备，选择「设备详情」可查看实际运行的构建。板端日志在「控制台」按运行编号显示。停止后重新运行会开启新会话。
- 原 HIL 的 `projects/<id>/releases/<build_id>` 与 `current` 继续使用。早期 OMO 原型在 `~/.omo/serve` 等目录按 tar 摘要保存的项目和 `selected` 文件保留原样。这些记录缺少完整 HIL 清单，请从可信源项目重新部署一次。旧运行日志可在原目录查询。只在显式使用原目录作为 `--root` 时，服务才会读取其中的运行记录。

### 两个可直接打开的项目

在仓库根目录运行原生对照命令，或从 BotLab 网页打开表中对应目录。网页需要在模块顶层声明模型资源，以便在应用项目时建立资源清单。

| 项目 | 运行 2 秒的对照命令 | 第 100 步结束时的关节值 |
| --- | --- | --- |
| [固定基座双关节](https://github.com/OpenLegged/onboard-magic-os/tree/main/examples/arm) | `omo sim examples/arm --seconds 2` | `joint0=+0.697823 joint1=-1.363218` |
| [浮动基座与 ONNX](https://github.com/OpenLegged/onboard-magic-os/tree/main/examples/floating-arm) | `omo sim examples/floating-arm --seconds 2` | `pitch=+0.100000 roll=-1.294686` |

在「硬件」中连接设备，确认网页已识别 OMO。在「已部署项目」中部署当前项目并核对构建 ID，再启动 HIL。查看控制频率和推理耗时，停止后检查设备确认。上表的两秒限时仅用于原生对照命令。网页有新的控制输出才推进下一周期，板端或网络慢时仿真会落后于实际时间。

### 实时采集与静态检查记录

**安装器托管的设备**　在[真机调试](real-ros-port.md)的工具箱中启动「数据采集」，通过监控和指标查看实时反馈。托管单元默认不提供静态检查记录。不要修改自动生成的单元或添加 systemd 覆盖文件，连接脚本会拒绝不匹配的配置。

**自管服务的静态记录**　如需查阅历史采样，在独立的只读环境按[项目只读检查说明](sim2real.md#22-只读发现采样与回放)用 `omo adapter inspect PROJECT --json` 生成报告，给自管的 `omo serve` 或 `omo ros serve` 增加 `--inspection /absolute/path/capture.json`。该参数只提供检查摘要，网页仍需配对。服务只接受 `output_enabled: false` 的检查报告。

当设备声明 `inspect` 能力时，可在「设备详情」中读取端点、实际写入者、采样数、时间戳异常和文件修改时间。服务重新读取设备上的文件，更新数据需要重新采样。网页不会收到原始采样，记录也不会用作仿真反馈。项目本身可包含设备标定，分享前请核对。

## 升级与回退

### 由板卡安装器管理的服务

安装器在切换发行版本前预检服务配置和运行状态。若需替换运行中服务的配置，预检会提示 `OMO is active` 并中止安装。

先在网页停止项目、核对结果并断开设备，关闭 SSH 隧道。记录设备 ID、项目和构建 ID，保留原有服务配置、设备凭据及项目目录。在电脑上用 `ssh user@board.local 'systemctl --user stop omo-hil.target'` 停止该板的服务，替换为已确认的 SSH 目标。升级时回到[两步安装指南](hil-assistant.md)，从空目录重新安装并连接。省略 `--device` 即可沿用原设备 ID。板端保留原有内部凭据，安装器拒绝覆盖不同的设备 ID。

需要回退时，同样先停止项目、断开设备、关闭隧道并停止 `omo-hil.target`。确认 `~/.omo/runtime/previous` 指向要恢复的有效版本。在电脑上从[官方 main](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/install_release.py) 获取 `install_release.py`，并从备份或目标版本的源码中取得匹配的 `scripts/board_services.py`。通过 SCP 把两个文件传入板卡的独立工作目录。自动安装完成后会清理上传目录。在板卡工作目录中执行以下命令，服务脚本会沿用该板的设备 ID。

```bash
python3 -I install_release.py --root ~/.omo/runtime rollback &&
  python3 -I board_services.py install
```

systemd 用户服务绑定具体发行目录。`install_release.py` 校验并恢复 `current`，`board_services.py install` 按恢复后的发行目录重新生成服务配置。回退到网关与 Agent 分开运行的版本时，旧版脚本会恢复对应的服务单元。核对版本和配置后，执行配对指南的第 2 步启动服务并连接。服务启动失败时保留错误信息，先核对版本、端口与现有进程。

### 手动安装的发行包

1. 先停止并核对会话结果。记下项目 ID、构建 ID、运行配置、项目内的 `config/sim2real.yaml` 与标定版本，备份原配置和服务文件。安装器只管理程序和依赖。项目记录保留在服务的 `--root`，默认是 `~/botlab`。
2. 在相同安装根目录运行新版安装命令。相同解释器 ABI、wheel 和依赖摘要会复用已有目录，即使版本号相同，内容不同也会生成独立目录。安装失败保留当前环境。发行记录及依赖摘要分别位于 `current/release.json` 和 `current/dependencies.sha256`。
3. 新进程从 `current/bin` 启动。已在运行的进程仍使用原版本，需在停止并确认后重启。服务文件若指向固定解释器路径，需核对该路径并按新环境更新，保留原服务和配置备份。
4. 若新版本不符合预期，停止新进程并执行 `python3 install_release.py --root ~/.omo/runtime rollback`。命令会先重新验证上个环境。恢复匹配的项目版本及其内嵌标定，再用 `~/.omo/runtime/current/bin/omo --version` 核对并重启。首次从独立旧 SDK 迁移时，旧环境仍在原路径，可切回原服务配置。回退不重新下发任何控制请求。

### 从独立 SDK 迁移常驻 Agent

本节仅供继续维护[旧版外部 Agent](archive/model-service.md)的用户使用。按两步指南安装的 OMO 已内置网关和 Agent，无需另建这些服务。

单独配置外部 Agent 时，`botlab-agent connect` 与 `omo serve` 或 `omo ros serve` 默认使用 `~/botlab`。若两者在同一台机器上共用项目目录，给两者指定相同的绝对 `--root`。首次共用前先停止旧版 Agent 并升级到同一个 OMO 包，避免旧进程清理新进程的分块上传。不同机器或不同根目录的历史各自保留，SSH 转发只提供连接。

1. 记录原来的解释器、服务单元名、设备 ID、网关地址和 Agent 的绝对 `--root`。保留旧虚拟环境，把项目、配置、校准、日志、服务单元及其环境文件留在版本目录之外。对要修改的配置先做带权限的私有备份，标记匹配的发行摘要。令牌文件只允许服务用户读取。
2. 切换前先停止控制会话。用 `systemctl --user list-units --all 'botlab-agent-*.service'` 查询用户服务，同时核对有无手动启动、容器或其他服务管理器托管的同设备进程。
3. 在原服务管理器中停止旧 Agent，确认进程退出、网关不再显示该设备。沿用原来的唯一服务单元、设备 ID、环境文件及存储根路径，更新该单元的解释器到 `~/.omo/runtime/current/bin/python` 对应的绝对路径。只有已另行配置[控制器管道](archive/model-service.md#分机调试)时，才在原有 `-m botlab.hil.agent connect` 参数中加入 `--pipe omo=127.0.0.1:8766`。Linux 用户服务按存储根目录生成单元名，换根目录会生成另一个单元。不要同时运行手动的 `connect` 或重复注册另一个服务。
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
