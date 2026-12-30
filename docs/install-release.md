# OMO 安装、网页连接与离线回退

## 首次连接板卡

请先按[板卡安装与配对指南](omo-assistant.md)操作。首次安装和升级用同一条 SSH 安装命令，板卡无需访问外网。安装后在 BotLab 选择连接方式。

**第 1 步安装或升级。** 电脑从 [OMO 官方仓库](https://github.com/OpenLegged/onboard-magic-os) 按引导指定的版本（默认 `main`）下载并运行 [install_board.py](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/install_board.py)。安装器通过 SSH 预检板卡，在电脑上构建 OMO wheel 与固定提交的 botlab-python wheel、下载板端依赖，再传到板卡离线安装，并配置设备和 `omo-hil.target` 下的 systemd 用户单元。板卡上装有 ROS 时，安装命令还要用 `--ros-setup` 给出机器人实际使用的 ROS 环境脚本的绝对路径，安装器不自动查找，见[安装指南](omo-assistant.md#1-把-omo-安装到板卡)。首次安装不启动服务，也不启用登录自启。安装器保留原自启设置；需要替换运行中服务的单元时，先自动停止服务再改写，同版本重装且单元未变时不停止。已有设备请先看[升级与回退](#由板卡安装器管理的服务)。

首次安装默认生成设备 ID（`omo-` 后接 16 个随机十六进制字符）。可在「手动安装」区填写自定义 ID（默认收起，点标题展开），或在 Python 调用的 SSH 地址后加 `--device ID`；ROS 环境脚本的绝对路径也在手动安装区填写，或加 `--ros-setup /绝对路径/setup.bash`。要自定义直连令牌时加 `--token 令牌`，不加则首次安装用默认值 `botworld`。设备 ID 限 1–64 个 ASCII 字母、数字、下划线或连字符，不能以 `-` 开头。内部凭据由板卡自动生成和保留，不写入 BotLab 项目。升级时省略 `--device` 沿用原 ID；传不同的 ID 会替换它，见[升级与回退](#由板卡安装器管理的服务)。

默认安装器在板卡创建符号链接 `~/.local/bin/omo`，指向 `~/.omo/runtime/current/bin/omo`。若已有同名文件或链接与目标冲突，预检会提示并保留原文件。安装器不修改 shell 配置。重新登录后可使用 `omo`。若找不到命令，在当前终端运行 `export PATH="$HOME/.local/bin:$PATH"`，或直接使用 `~/.local/bin/omo`。

**第 2 步启动服务并连接。** 在「硬件 → 添加设备 → 安装引导」中展开默认收起的「手动安装」，选择以下任一方式。两者启动或复用同一个 `omo-hil-controller.service`。

- **[局域网 / USB 直连](hil.md#局域网和-usb-直连)**　AI 助手默认用安装账号运行 `omo start --autostart`，手动安装的第 2 步通过 SSH 运行同一条命令。确认 `OMO: running` 和 `Boot autostart: yes` 后即可退出 SSH，板卡重启后也会自动启动 OMO。只想启动服务并保留原有设置时，使用 `omo start`。服务自动适应 USB 网卡接入和地址变化。
- **SSH 隧道**　仅适用于支持隧道的旧版客户端。在电脑上运行[隧道命令](omo-assistant.md#备用方式ssh-隧道)并保持终端打开。命令在板上运行 `board_services.py connect --autostart --origin <网页来源>`：启动服务，按 `omo start --autostart` 的做法启用常驻和开机自启并核实后，才临时授权当前网站；自启没有配置成功时命令以非零退出，不授权网页。核对终端中的网页来源，在「添加设备」填入设备 ID 和 `ws://127.0.0.1:50060`。更换来源后需关闭旧隧道并更新 `--origin` 后重新执行命令。

在板卡上，`omo status` 可查看服务状态、开机自启设置、设备 ID 和地址。`omo start` 和 `omo status` 都不显示令牌。使用直连时，用 `omo token` 查看当前的直连令牌。首次安装不带 `--token` 时使用公开默认值 `botworld`，共享网络请设置自定义令牌。查询状态和查看令牌都不会启动服务。只在新版 BotLab 中填入同一设备 ID、电脑可达的板卡私网 WS 地址和直连令牌。

保存后点「连接」。SSH 和直连共享 `~/botlab`、设备锁和控制权限。切换前先停止任务，等待设备确认后断开连接。使用 SSH 时，Ctrl+C 结束隧道并撤销本次网页授权。断开连接不会主动停止服务。

首次连接成功后，直接前往[部署与切换版本](#部署与切换版本)。以下手动安装流程供电脑调试、定制 ROS 环境或维护已有设备时使用。已由两步安装配置的板卡无需再手动启动服务。CLI 控制网页属于独立流程，见[控制指南](control-assistant.md)。

### 免登录开机自启

`omo start --autostart` 在服务就绪后启用 `omo-hil.target`，再为安装账号启用 [linger](https://www.freedesktop.org/software/systemd/man/latest/loginctl.html)。SSH 隧道命令 `board_services.py connect --autostart --origin <网页来源>` 在授权网页之前做同样的事，输出含 `Boot autostart: yes`；自启配不好时它以非零退出、不授权网页，报错与 `omo start --autostart` 一致。不带 `--autostart` 的 `omo start` 和 `connect` 只启动服务，不改这两项设置。可用 `omo status` 核对。

- `Linger: yes` 表示 systemd 在开机时启动该账号的用户管理器，最后一个会话退出后也保持运行。这会影响该账号的其他用户服务。
- `omo-hil.target: enabled` 表示用户管理器启动时会启动 OMO。仅有 `enabled-runtime` 时，设置会在重启后失效。开机自启只启动 OMO 服务，不会启动项目或恢复 SSH 隧道。

若账号无权启用 linger，命令仅为此操作尝试 `sudo -n`，无需输入密码。无法核实设置时命令返回非零退出码，已启动的服务继续运行，但退出登录后可能停止。权限不足及旧版处理见[常见问题](omo-assistant.md#4-常见问题)。

要取消 OMO 自启，用安装账号运行 `systemctl --user disable omo-hil.target`。这不会停止当前服务或关闭账号的 linger。确认其他服务也无需在退出登录后运行时，才考虑用 `loginctl disable-linger "$(id -u)"` 关闭 linger。

## 进阶使用环境

网页用户只需在板卡安装 `onboard-magic-os`。电脑如需[本地 SDK 和 CLI](sdk-cli.md)，可安装同一个发行包。BotLab 在已配对设备上检测到 `omo` 管道后启用[完整控制器 HIL](hil.md)。既有部署可查阅[旧模型 Agent 手册](archive/model-service.md)或[分机调试记录](archive/model-service.md#分机调试)。

以下入口共用 Python 3.8+ 和 OMO 的 `runtime` 依赖，包括固定提交的 `botlab-python[runtime]`、用于[加密直连](board-channel.md)的 `cryptography>=42`，解码网页相机 JPEG 的 `Pillow>=10`，以及编译控制图执行循环的 `numba>=0.58`。持续集成覆盖标准 CPython 3.8 至 3.13，网页 HIL 的 OMOB v1 线协议也在其中。3.8、3.9 主要面向依赖旧系统 Python 的板卡。新环境建议选用仍在维护、与设备 ROS 和消息包兼容的 Python 版本。

Python 3.8 和 3.9 解析到 `websockets` 13.1 和 MuJoCo 3.2 或 3.3 系列。离线安装还要求目标架构、解释器 ABI 和 glibc 版本对应的二进制包齐全。OMO 本身是纯 Python；板端只在可选的 ROS 收发扩展可用时按目标 Python 的头文件重新编译，不能直接复制其他 Python 版本的扩展。

**ARM64 的 ONNX Runtime 修复包。** SSH 首装和 `--pack` 以目标板平台为准。Linux ARM64 标准 CPython 3.8、glibc ≥ 2.27、默认 CPU 依赖解析为 ONNX Runtime 1.19.2 时，打包电脑用已验证的 `1.19.2+omo.1` 替换官方 wheel，再计算整包摘要。无需检测当前在线核心数。指定 `--accelerator` 的升级包和自动安装 RKNN 工具的 SSH 目标保留原解析。其他架构、Python 版本和依赖版本也保留原解析。

默认由打包电脑从 [GitHub Releases](https://github.com/OpenLegged/onboard-magic-os/releases/tag/ort-1.19.2-omo.1) 下载修复包。无法直接访问 GitHub Releases 时，可将环境变量 `OMO_ORT_WHEEL` 指向已下载的 wheel 完整路径或 HTTPS 镜像地址。下载失败、文件缺失或与安装器内固定的 SHA-256 不符时停止打包。重新构建的归档可能因时间戳而摘要不同，更新摘要前需[重新验收](../tools/ort-cp38/validation.md)。板卡无需联网。

板端安装脚本在切换环境前用独立进程执行 CPU 加法模型。进程崩溃、超时（30 秒）或结果错误时保留现有环境。此检查同样适用于复用和回滚。以 `current/release.json` 中的 `runtime.packages.onnxruntime` 确认发行版本，原生库仍报告 `1.19.2`。打包器从指定 OMO 修订版提取板端脚本，旧修订版不包含此推理检查。

| 入口 | 用途 | 板内通信 |
| --- | --- | --- |
| `omo serve --device ID --direct-token-file 文件路径` | 安装器自动配置，同时支持回环 SSH 和私网直连，端口 `50060` | 支持 ROS 1 和 ROS 2，未安装 ROS 时使用本地进程通道 |
| `omo serve --device ID` | 自管回环网关，默认监听 `127.0.0.1:50060` | 同上 |
| `omo serve`（无设备 ID） | 控制器本地管道，默认监听 `127.0.0.1:8766` | 本地进程通道 |
| `omo ros serve`（无设备 ID） | 控制器 ROS 管道，默认监听 `127.0.0.1:8766` | 需要 ROS 1 或 ROS 2 及对应的 Python 运行时和 `std_msgs` |
| `omo sim PROJECT --seconds 1` | 用本机 MuJoCo 离线验证项目 | 无需配对或 ROS |

托管服务使用两份独立凭据。SSH 配对用的 `BOTLAB_HIL_GATEWAY_TOKEN` 由 systemd 从 `~/.omo/runtime/board.env` 注入，无需查看或填写。直连令牌保存在 `~/.omo/runtime/direct.token`（`0600`）：首次安装不带 `--token` 时是默认值 `botworld`，带上则是给定的令牌；更早的安装器写入的是随机值。服务命令只接收文件路径。请勿将内部凭据复制到项目、日志或旧客户端。单独运行无设备 ID 的管道不会创建配对网关或授权网页。

配对服务按 `OMO_ROS_VERSION`、`ROS_VERSION` 的顺序选择版本。未指定时先查找 `rclpy`，再查找 `rospy`。使用 ROS 1 进行配对 HIL 时请先启动本机 ROS Master。环境脚本 `OMO_ROS_SETUP` 和版本选择规则见[板端依赖](real-ros-port.md#板端依赖)。

普通 HIL 的 ROS 话题使用 `std_msgs/String`，无需原厂消息包。真机调试或带有真机阻尼步骤的 HIL 还需要对应的原厂接口。安装器不安装 ROS 或原厂消息包。

`omo --version` 显示发行版本。核对板卡实际安装内容时，查看 `~/.omo/runtime/current/release.json` 的 `id`，它由 Python ABI、wheel 摘要和依赖集合摘要决定。同一个版本号可以对应多次构建。`botlab --version` 用于匹配本地网页运行时归档。板卡上的项目以 `project_id` 分组，`build_id` 标识每个部署版本。

已有 `from botlab import ...` 项目可沿用原入口。`botlab` 包（SDK、原生运行时、HIL Agent/Gateway 与 `botlab`/`botlab-agent`/`botlab-hil-gateway` 命令）由 botlab-python 提供；OMO 固定依赖它的一个提交（当前 `9490f0e04891db34f6c9658d74884d59c3416782`）。请使用独立虚拟环境，不要在同一环境中另装不同版本的 `botlab-python`。

## 执行内核

**OMO 的安装包是纯 Python，不含编译的计算内核。** 控制图、观测填充和网页通信都由 Python 与 botlab-python 的批量执行器完成，安装不需要 C++ 编译器。唯一的 C++ 部分是可选的 ROS 1 和 ROS 2 收发扩展。部分算子和动态回调的边界详见[执行计划的边界](architecture.md#执行计划的边界)。

安装器分别检测 ROS 1 和 ROS 2 的 C++ 开发环境。缺少相应 SDK 或工具时跳过该扩展。开始构建后若编译或导入失败，安装会在切换前中止。独立开发环境可先加载对应 ROS 的 `setup.bash`，再用运行 OMO 的 Python 执行表中的构建命令。

| ROS 版本 | 所需 SDK | 独立构建命令 | 配对 HIL 和真机的话题收发 |
| --- | --- | --- | --- |
| ROS 1 | `roscpp` 头文件、库及 Boost 依赖 | `python -m omo._build_ros1` | 优先加载 `omo._ros1_native`，缺少时使用 `rospy` |
| ROS 2 | `rclcpp`、`rcpputils`、`rcl` 及消息类型支持库 | `python -m omo._build_ros` | 优先加载 `omo._ros_native`，缺少时使用 `rclpy` |

ROS 2 构建时按 SDK 头文件选择加载方式。提供 `rclcpp/typesupport_helpers.hpp` 时使用 rclcpp（如 Humble）。缺少该头文件时（如 Foxy），扩展通过 `rcpputils` 查找消息包的 `__rosidl_typesupport_cpp` 和 `__rosidl_typesupport_introspection_cpp` 动态库。两份库必须来自同一安装目录。如果两份库的搜索结果来自不同目录，扩展会在加载前报错并列出两个路径。请检查消息包是否完整，并在干净的终端中加载同一套 ROS 和消息工作区的 `setup.bash`。

配置使用 `包名/msg/类型名`。只编译一种类型支持实现的消息包可以从通用入口直接返回该实现的句柄。反射入口必须返回 `rosidl_typesupport_introspection_cpp` 句柄。缺库、缺符号或缺少必要的序列访问函数时会报错。

在已构建的源码目录可运行 `PYTHONPATH=src python -m pytest -q tests/omo/test_ros_cpp_loop.py::test_dynamic_message_support`，无需启动节点或发布消息。确认测试通过且未跳过，再用 `PYTHONPATH=src python -c 'from omo import _ros_native as api; print(api.__file__)'` 核对扩展路径。

两个版本都需要相应的 [Python 运行时与消息包](real-ros-port.md#板端依赖)。原生扩展只负责话题，服务调用仍由 Python 完成。独立运行 `omo ros sim`、`omo ros host` 或 `omo ros relay` 也使用 Python 收发。已安装的原生扩展加载失败时，配对 HIL 和真机会报告错误。

- **Linux 或 macOS**　构建 ROS 扩展时请确保 `PATH` 中有 `c++`。板端离线安装使用板卡已有的工具链。
- **Windows 本机源码安装**　OMO 无需编译。需要自行构建 ROS 扩展时，准备 MSVC C++17 编译工具及匹配的 CPython 头文件和导入库（`libs`）。

| 安装方式 | 构建什么 |
| --- | --- |
| 两步安装或手动安装跨平台离线包 | 无需编译 OMO。板卡上的 `install_release.py` 在切换版本前，仅在 ROS 环境可用时离线编译并验证 ROS 收发扩展。失败时保留原版本 |
| 本机用 pip 安装源码或用 `uv sync` 创建开发环境 | 不编译任何内容 |
| 安装 wheel | `uv build --wheel` 生成 `py3-none-any` wheel，可在任意平台安装 |

以下两条命令检查系统能否找到 ROS 1 和 ROS 2 收发扩展。运行记录的 `runtime.kernel` 固定为 `python`，ROS 扩展的实际加载还需要匹配的 ROS 环境和消息类型库。

```bash
~/.omo/runtime/current/bin/python -I -c 'from importlib.util import find_spec; print("ROS 1 C++" if find_spec("omo._ros1_native") else "ROS 1 Python")'
~/.omo/runtime/current/bin/python -I -c 'from importlib.util import find_spec; print("ROS 2 C++" if find_spec("omo._ros_native") else "ROS 2 Python")'
```

安装器将 ROS 扩展摘要记入该版本的 `release.json`。重复安装时只复用验证通过的环境。已激活的版本目录受完整性校验保护，请通过安装新版本更新。

## 在电脑上调试（进阶）

请先在 macOS 或 Linux 电脑上准备好[编译环境](#执行内核)。在联网电脑的空目录中，从官方 `main` 分支安装到独立的虚拟环境。

```bash
python3 -m venv ~/omo-hil-venv
~/omo-hil-venv/bin/python -m pip install \
  "onboard-magic-os[runtime] @ https://github.com/OpenLegged/onboard-magic-os/archive/refs/heads/main.zip" \
  "botlab-python[runtime] @ git+https://github.com/OpenLegged/botlab-python@9490f0e04891db34f6c9658d74884d59c3416782"
~/omo-hil-venv/bin/omo --version
~/omo-hil-venv/bin/botlab --version
```

安装时 pip 会按 `pyproject.toml` 中固定的 Git 提交获取 botlab-python，请先安装 Git。板端的控制器入口为 `omo serve`。

pip 安装源码不需要编译。在仓库中开发时，执行 `uv sync --locked --extra dev`。

安装成功后先执行 `source ~/omo-hil-venv/bin/activate`。可用 `omo sim` 做原生对照，或用 `omo serve` 调试本机控制器服务。网页连接板卡请使用[两步安装指南](omo-assistant.md)。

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

跨平台离线包使用同一个 `py3-none-any.whl`，直接交给 `install_release.py`，无需额外的构建开关。

构建电脑需要 Python 3.8+、pip、uv 和 git。以下命令使用新的目录，并假设目标为 Linux aarch64、CPython 3.10.18、glibc 2.31。请按板端实际补丁版本、ABI 和 glibc 调整，如 `--python-version 3.8.20 --abi cp38`。电脑本机验证可以省略全部 `--python-version`、`--abi`、`--implementation` 和 `--platform` 参数。

除了 OMO 源码，还要同一提交的 botlab-python 源码。OMO wheel 的 METADATA 声明 `Requires-Dist: botlab-python @ git+https://github.com/OpenLegged/botlab-python@9490f0e04891db34f6c9658d74884d59c3416782`；板卡离线安装器需要依赖目录中恰好有一个 `botlab_python-*.whl`。直接对 OMO wheel 执行 `pip download` 会把该 Git 依赖解析成源码归档，因此先单独构建 botlab-python wheel，再用它下载运行依赖。跨版本下载时，pip 可能按电脑的 Python 判断环境标记。下方显式加入 OMO 需要的 `cryptography` 及跨版本易漏的 `cffi` 和 `typing-extensions`。

```bash
mkdir -p bundle/wheels botlab-python
OMO_BOARD_BUNDLE=1 uv build --wheel --out-dir bundle
wheel=$(echo bundle/onboard_magic_os-*.whl)
cp scripts/install_release.py scripts/board_services.py bundle/
curl -fL -o botlab-python.zip https://github.com/OpenLegged/botlab-python/archive/9490f0e04891db34f6c9658d74884d59c3416782.zip
unzip -q botlab-python.zip -d botlab-python
uv build --wheel --out-dir bundle/wheels botlab-python/botlab-python-9490f0e04891db34f6c9658d74884d59c3416782
botlab_uri=$(python3 -c 'import pathlib, sys; print(pathlib.Path(sys.argv[1]).resolve().as_uri())' bundle/wheels/botlab_python-*.whl)
python3 -m pip download --dest bundle/wheels --only-binary=:all: \
  --python-version 3.10.18 --abi cp310 --implementation cp \
  --platform manylinux2014_aarch64 --platform manylinux_2_17_aarch64 \
  --platform manylinux_2_27_aarch64 --platform manylinux_2_28_aarch64 \
  --platform manylinux_2_31_aarch64 \
  "cryptography>=42" cffi "typing-extensions>=4.13.2" "Pillow>=10" "numba>=0.58" \
  "botlab-python[runtime] @ $botlab_uri" pip
shasum -a 256 "$wheel"
python3 bundle/install_release.py digest bundle/wheels
```

`digest` 覆盖依赖目录中的全部 wheel，包括 `botlab_python-*.whl`（仅忽略目录中旧的 OMO wheel）。`pip download` 可能把本地输入的 botlab-python wheel 再复制一份，完成后应确保目录中只有一个 `botlab_python-*.whl`。

保存最后两行输出中的两个摘要，随版本记录单独保管。通过可信渠道把 `bundle/` 传到目标。请在目标 Python 上运行下面的离线安装确认依赖完整。所选 ROS 版本的包由目标环境提供。

## 手动安装离线包（进阶）

以下为自管发行包的安装步骤，支持 Linux 和 macOS。**已有安装器托管服务的板卡先按[托管服务升级流程](#由板卡安装器管理的服务)停止服务。** 单独运行 `install_release.py` 会切换 `current`，不会更新服务绑定的发行目录。

在 `bundle/` 中运行。把环境变量 `OMO_SHA256` 和 `DEPS_SHA256` 分别设为构建时保存的 wheel 摘要和依赖目录摘要。使用与目标 ROS 匹配的 Python。安装器只读取本地 wheel，要求依赖目录中恰好有一个 `botlab_python-*.whl` 并忽略旧的 OMO wheel。它先按 OMO wheel 中声明的版本约束离线安装 `cryptography`、`botlab-python[runtime]` 及其依赖，再以 `--no-deps` 安装 OMO。安装器校验 wheel 和依赖摘要、固定版本的 botlab-python（版本、提交与源码摘要）、安装文件及命令入口，确认能加载 AES-GCM 和 HKDF 后再切换 `current`。

```bash
python3 install_release.py --root ~/.omo/runtime install onboard_magic_os-*.whl \
  --wheelhouse wheels --sha256 "$OMO_SHA256" --wheelhouse-sha256 "$DEPS_SHA256"
export PATH="$HOME/.omo/runtime/current/bin:$PATH"
omo --version
botlab --version
omo serve --help
python -I -c 'from omo._pin import verify; print(verify()["source_sha256"])'
```

系统缺少 `ensurepip` 时，可在安装命令末尾加 `--pip wheels/pip-*.whl`，直接使用已核验的 pip wheel。目标上已有 uv 时也可加 `--uv "$(command -v uv)"`。两个选项任选一个。默认安装方式需要 Python 的 `venv` 和 `ensurepip` 模块。安装器不会写入系统 Python、原厂 ROS 目录、项目及其标定数据或服务配置。

## 手动连接网页

使用自动安装时，直接执行[连接指南](omo-assistant.md)中的第 2 步。以下命令仅用于手动安装上述离线包、支持 systemd 用户服务的 Linux 板卡。

检查板卡回环和私网地址上端口 50060 的占用情况。若已有网关或 Agent，先核对服务归属和版本，避免重复实例。在板卡的 `bundle/` 目录执行以下命令。首次配置需要自定义设备 ID 时，可在命令末尾加 `--device ID`；板卡上装有 ROS 时再加 `--ros-setup /绝对路径/setup.bash`，指向机器人实际使用的 ROS 环境脚本；要自定义直连令牌时再加 `--token 令牌`。

```bash
python3 -I board_services.py install
```

服务脚本把 `omo-hil-controller.service` 绑定到已验证的发行版本，自动设置 `--device`、`--listen 127.0.0.1:50060`、`--root ~/botlab` 和 `--direct-token-file ~/.omo/runtime/direct.token`（实际使用绝对路径）。脚本沿用 `~/.omo/runtime/ros.env` 记录的 ROS 环境。板卡上装有 ROS 时，安装时用 `--ros-setup /绝对路径/setup.bash` 指定机器人实际使用的 ROS 环境脚本，安装器不自动查找。网关、部署管理和通用仿真服务在同一进程内。升级时，安装器只会移除由它管理且已停止的旧网关和 Agent 单元，保留内部凭据和 `~/botlab` 项目目录；省略 `--device` 时沿用设备 ID。服务在运行且单元需要变更时，安装器先自动停止它。按[连接指南](omo-assistant.md)第 2 步从电脑建立 SSH 隧道或在板卡上查看直连信息。SSH 只转发端口不会授权网页访问设备。网页仿真断连不会自动切到真机。

## 部署与切换版本

在编辑或演示模式下，配对 OMO 后默认使用[网页 HIL](hil.md)。启动按钮可能显示「运行」或「实时仿真」。板卡计算控制指令，网页运行仿真。通过顶栏的[真机调试](real-ros-port.md)进入数据采集、标定和「真机运行」。仅运行可信项目，项目启动时会在设备上执行 Python 代码。

- 每个项目只有一个「当前版本」。重开同一内置示例沿用同一部署 ID。旧版生成的随机 ID 仍分开显示，避免合并同名的独立项目。
- 在「已部署项目」中点「部署当前项目」会编译工作区的最新内容，部署并将该构建设为当前版本。相同内容复用已有版本。也可点「选择此版本」切换到历史控制器。两种操作都不会启动控制器。
- 顶部运行菜单的「编译」只编译工作区。「部署」编译并部署，不启动控制器。
- 真机部署须使用[新版 Sim2Real 清单](sim2real.md)。切换历史构建前核对清单格式、预设限位和设备标定。查验设备报告的底层看门狗能力，`unknown` 表示尚未确认。发送进程失效、断链和断电时的行为需要按设备核实。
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

### 升级 botlab-python 版本

跨仓库联调期间可直接固定完整提交 SHA，发布时再切换到已合入的固定 tag。两种方式都要同步更新锁文件和源码摘要。

1. 在 botlab-python 选定或打好 tag。tag 只打在已合入受保护分支的提交上：dev 上的联调点用 `dev-日期`，正式发布用 `v` 加版本号；打好后不再移动。确认该提交的 `botlab.__version__` 对应的 BotLab 浏览器 runtime 已发布并可用；BotLab 已通过 submodule 引用 botlab-python 的同一提交。
2. 同步更新 OMO 中所有引用该 tag 的位置：`pyproject.toml` 的 `botlab-python @ git+...` 和 `src/omo/_pin.py` 的 `BOTLAB_TAG`、`BOTLAB_COMMIT`、`BOTLAB_VERSION`、`BOTLAB_SOURCE_SHA256`（`REQUIREMENT` 由 tag 自动派生）。`BOTLAB_COMMIT` 填 tag 指向的提交。源码摘要计算方式为 `omo._pin.source_sha256(<botlab-python>/src/botlab)`，覆盖 `botlab` 包下所有 `.py` 与 `.py.typed`；`tests/omo/test_pin.py` 会核对 `pyproject.toml`、`uv.lock` 与 `_pin.py` 一致。
3. 运行 `uv lock` 更新 `uv.lock`，确认 `uv sync --locked --extra dev` 可用。
4. 在支持的最低 Python（3.8）和最新版本上运行 ruff 与 `tests/omo`；修改了公开接口或私有 import 时同步更新 `src/omo` 中的调用点和报告中的私有依赖清单。
5. 检查 OMO 是否仍能从 botlab-python 的公共接口完成构建；若使用了新的私有模块，评估是否可以上游补齐公共扩展点。
6. 刷新说明和安装文档里的 tag（`README.md`、`docs/install-release.md` 等），并按[候选 wheel 验收](sdk-cli.md#candidate-wheel-acceptance)流程重新验证。板卡安装器会从 OMO wheel 的 METADATA 解析固定的 tag 或提交，并自动构建对应 botlab-python wheel，手动离线流程见[手动准备离线包](#手动准备离线包进阶)。

`_pin.verify()` 允许离线安装的 botlab-python wheel 没有 `direct_url.json` 的 commit 字段，但仍强制核对版本与源码摘要；从 git 安装时会同时核对提交。

### 由板卡安装器管理的服务

**经 WS 直连升级（推荐）。** 停止项目后，在 BotLab 的设备详情中展开「升级 OMO」。先在联网电脑上制作升级包，再在网页选择文件上传。`--platform` 的值由网页按板卡给出，格式为 `架构-Python-glibc`。

```bash
python3 install_board.py --pack omo.tar --platform aarch64-3.10.12-2.35 --revision 版本标识
```

只有已配对的加密连接能上传。板端核对 SHA-256、架构和 Python 版本后，由独立的 `omo-upgrade.service` 在原版本旁安装，再更新服务绑定的版本并重启。设备 ID、令牌和 `~/botlab` 保持不变。

服务恢复连接后，首次编译控制循环可能还需几分钟。此时 `status.upgrade` 的 `state` 保持为 `restarting`，`phase` 为 `initializing`，旧版客户端仍会显示正在重启。新服务编译成功并能处理状态查询后，升级服务才写入 `done`。安装、启动或初始化失败（包括初始化超过 10 分钟）时，升级服务会尝试恢复原版本并记录 `failed`。可从 `~/.omo/runtime/upgrade.json` 查看结果，运行 `journalctl --user -u omo-upgrade -u omo-hil-controller` 查看日志。

**带上板卡的推理库。** 板卡不联网时，网页上传的升级包可以把该板卡的推理库一起装上或更新。板端 `status` 的升级能力 `capabilities.upgrade` 如实声明板卡能用的推理库：设备树里有 Rockchip NPU、架构为 aarch64 且 Python 为 3.8–3.12 的板卡带 `accelerator: "rknn"`（与 SSH 安装器会装推理库的条件相同），网页据此在打包命令里加 `--accelerator rknn`。D-Robotics BPU 用板卡子系统自带的 `hbm_runtime`，其他板卡不用推理库，都不声明，命令与原先相同。

```bash
python3 install_board.py --pack omo.tar --platform aarch64-3.10.12-2.35 --accelerator rknn --revision 版本标识
```

安装器在联网电脑上下载与 SSH 安装相同的 rknn-toolkit2 2.5.0、rknn-toolkit-lite2 2.5.0 和 `librknnrt.so`（哈希与 `RKNN_RUNTIME_SHA256` 核对），把解出的约 2.5 万个文件（906 MB）压成一个 `npu.tar.gz`（约 265 MB）放进包里。清单 `omo-upgrade.json` 的 `format` 为 2，`npu` 记录版本号（如 `rknn 2.5.0 python 3.10`，与 `~/.omo/npu/version` 相同）、`npu.tar.gz` 的 SHA-256 和解包后整棵目录的摘要。`--accelerator` 只用于 `--pack`；目标不是 aarch64、Python 不在 3.8–3.12，或 `--revision` 指定的版本还不会安装推理库时，安装器在下载推理库前报错，不会做出缺推理库的包。rknn-toolkit2 的依赖版本由 pip 在打包时解析，包的大小会随之变化；超过板端接受的上传上限 512 MiB 时，安装器报错且不留下文件，不会等到上传才被拒绝。

| 升级包（aarch64、CPython 3.10.12、glibc 2.35，2026-12 实测） | 大小 | 占上传上限 512 MiB（`MAX_ARCHIVE`） |
| --- | --- | --- |
| 不带推理库（格式 1） | 143.9 MB（137.2 MiB） | 26.8% |
| 带 RKNN 推理库（格式 2） | 409.1 MB（390.2 MiB），其中 `npu.tar.gz` 265.3 MB | 76.2%，余 121.8 MiB |

包是不压缩的 tar，上传量等于各文件之和。`npu.tar.gz` 在包里只是一个文件，文件数上限（4096）和收包、解包的内存占用都不受推理库的文件数影响（本机实测服务进程峰值 RSS 44 MiB）。板上另需的磁盘：`upgrade/package.tar` 和解包目录各一份包的大小（解包后即删除 `package.tar`），`~/.omo/npu.new` 解包后约 906 MB，换上新目录到升级结束之间原 `~/.omo/npu` 以 `npu.old` 保留，建议预留 3 GB。解包和核对都逐块进行，内存占用不随文件数增长（本机实测峰值 RSS 68 MiB）。

板端由升级单元里的 `board_services.py` 处理：先在原版本旁安装 OMO，再核对 `npu.tar.gz` 的摘要，把它解到 `~/.omo/npu.new`，解包后核对由每个文件的摘要汇成的整棵目录摘要和 `version` 文件，全部通过后在重启服务前把 `~/.omo/npu` 改名为 `npu.old`、`npu.new` 改名为 `npu`（同一文件系统内的两次改名）。板上 `~/.omo/npu/version` 与包里的版本相同时不重装。新版本安装或启动失败时，回滚 OMO 的同时把 `npu.old` 改回 `npu`；升级成功后才删除 `npu.old`，并清除 `~/.omo/accelerators/*/*.failed`，让之前转换失败的模型重试。推理库损坏、与清单不符或解包失败时整个升级失败并回滚，不会只装 OMO。成功后日志有一行 `OMO: NPU tools rknn 2.5.0 python 3.10 installed`，版本相同时为 `are already installed`。

新旧版本混用时的行为：

- 只认格式 1 的旧版 OMO 收到带推理库的包：上传后明确拒绝 `unsupported upgrade package format 2`，不会只装 OMO 而漏掉推理库。先按 SSH 流程升级一次。
- 旧网页配新版 OMO：仍读 `version: 1` 的平台，命令不带 `--accelerator`，包是所有版本都能装的格式 1，板上的推理库保持原样。
- 带推理库的包上传到没有 Rockchip NPU 的板卡，或包里的 `npu` 字段、`npu.tar.gz` 缺失不成样子：板端拒绝，现有安装不动。

**上板验证步骤。** 带推理库的升级需在真板上验收，步骤如下（需要一块已按 SSH 流程装好本版本 OMO 的 Rockchip 板，网页停止任务并断开设备）：

1. 打包前在板上记录现状：`cat ~/.omo/npu/version`、`du -sh ~/.omo/npu`、`df -h ~`，并确认 `~/.omo/runtime/current/bin/python -c 'from omo.upgrade import _accelerator; print(_accelerator())'` 输出 `rknn`。
2. 在联网电脑上运行网页「升级 OMO → 制作升级包」里的两条命令，确认带 `--accelerator rknn`；包应约 409 MB，`tar -xOf omo.tar omo-upgrade.json` 里 `format` 为 2 且有 `npu`。
3. 网页选择该文件上传，等待 BotLab 自动重连（旧版页面可能需要手动重连）。初始化期间可查询状态。确认控制循环编译成功后，设备详情才显示「上次升级已完成」，板上 `cat ~/.omo/runtime/upgrade.json` 的 `state` 为 `done`。
4. 板上核对：`cat ~/.omo/npu/version` 为 `rknn 2.5.0 python 3.10`（按板卡 Python 版本），`ls ~/.omo` 只有 `npu` 而没有 `npu.new`、`npu.old`，`find ~/.omo/npu -type f | wc -l` 约 25000，`~/.omo/runtime/upgrade` 已删除。部署带 ONNX 的项目（如 `examples/floating-arm`）并启动一次，运行日志里每个模型标 `NPU` 而不是 `CPU (…)`。
5. 同版本跳过：再次上传同一个包，结果仍是「已完成」，日志为 `are already installed`，`~/.omo/npu` 的内容与修改时间不变。
6. 损坏的推理库被拒绝：板上已是同版本时推理库根本不解包（见第 5 步），所以先把 `~/.omo/npu/version` 改成 `rknn 2.4.0 python 3.10` 模拟旧版本，再按第 2 步打一个包，解开后改动 `npu.tar.gz` 的任意一个字节，按原文件名重新打成 tar 上传。设备详情应显示失败，原因为 `The NPU tools in the package are damaged`；板上 `~/.omo/npu/version` 仍是改过的值，目录内容不变，服务仍在运行，`omo status` 为 `running`。最后把 `version` 改回 `rknn 2.5.0 python 3.10`。新版本启动失败并回滚到上一版推理库的路径由自动化测试覆盖（`tests/omo/test_board_services.py`），上板不复现。
7. 旧版拒绝：在一块尚未升级的旧版 OMO 板上上传第 2 步的包，应报 `unsupported upgrade package format 2`，板上的 OMO 与推理库都不变。

安装器在切换发行版本前做只读预检。`active` 列出正在运行的单元，`stops_service` 表示安装阶段是否需要停服。同版本重装且单元不变时，服务保持运行。普通升级需要改写单元时，`board_services.py install` 会同时停止 `omo-hil.target` 和控制器，确认退出并检查 50060 端口后再写入。停止失败或超时会中止安装，原单元仍绑定旧发行目录。此时 `current` 可能已指向新版，排查后请重跑安装。更改设备 ID 或直连令牌、迁移旧服务或服务仅部分运行时，请先手动停服。

先在网页停止项目、核对结果并断开设备，关闭 SSH 隧道。记录设备 ID、项目和构建 ID，保留原有服务配置、设备凭据及项目目录。升级时回到[两步安装指南](omo-assistant.md)，从空目录重新安装并连接：安装器自动停止运行中的服务，装完后按第 2 步重新启动。要改设备 ID 时，先在电脑上用 `ssh user@board.local 'systemctl --user stop omo-hil.target'` 手动停止该板的服务，再带 `--device 新ID` 重装：控制器单元改用新 ID，内部凭据、直连令牌和 `~/botlab` 不变，新 ID 与板上其它 BotLab Agent 冲突时仍拒绝，网页「添加设备」里保存的旧条目要按新 ID 重新添加。省略 `--device` 即可沿用原设备 ID，已记录的 ROS 环境同样沿用，无需再传 `--ros-setup`。板端保留已有内部凭据和直连令牌，旧安装缺少 `direct.token` 时会写入默认令牌 `botworld`；更换直连令牌前请手动停止服务，再带不同的 `--token` 重装。

如果曾单独运行旧版 `--direct`，请先停止旧进程。`~/botlab-direct` 不会自动合并到 `~/botlab`，请从可信工作区重新部署并核对版本。

需要回退时，同样先停止项目、断开设备并关闭隧道。确认 `~/.omo/runtime/previous` 指向要恢复的有效版本。在电脑上从[官方 main](https://github.com/OpenLegged/onboard-magic-os/blob/main/scripts/install_release.py) 获取 `install_release.py`，并从备份或目标版本的源码中取得匹配的 `scripts/board_services.py`。通过 SCP 把两个文件传入板卡的独立工作目录。自动安装完成后会清理上传目录。在板卡工作目录中执行以下命令：服务在运行时 `board_services.py install` 会先自动停止它，脚本沿用该板的设备 ID。

```bash
python3 -I install_release.py --root ~/.omo/runtime rollback &&
  python3 -I board_services.py install
```

systemd 用户服务绑定具体发行目录。`install_release.py` 校验并恢复 `current`，`board_services.py install` 按恢复后的发行目录重新生成服务配置。回退到网关与 Agent 分开运行的版本时，旧版脚本会恢复对应的服务单元。核对版本和配置后，按对应版本的配对指南连接。回退到不支持加密直连的版本时使用 SSH，切勿将直连令牌用于旧客户端。服务启动失败时保留错误信息，先核对版本、端口与现有进程。

### 手动安装的发行包

1. 先停止并核对会话结果。记下项目 ID、构建 ID、运行配置、项目内的 `config/sim2real.yaml` 与标定版本，备份原配置和服务文件。安装器只管理程序和依赖。项目记录保留在服务的 `--root`，默认是 `~/botlab`。
2. 在相同安装根目录运行新版安装命令。解释器 ABI、wheel 和依赖摘要相同且验证通过时，安装器复用已有目录。安装失败保留当前环境。发行记录及依赖摘要分别位于 `current/release.json` 和 `current/dependencies.sha256`。
3. 新进程从 `current/bin` 启动。已在运行的进程仍使用原版本，需在停止并确认后重启。服务文件若指向固定解释器路径，需核对该路径并按新环境更新，保留原服务和配置备份。
4. 若新版本不符合预期，停止新进程并执行 `python3 install_release.py --root ~/.omo/runtime rollback`。命令会先按原发行记录重新验证上个环境。显式回退仍可恢复已安装的旧版纯 Python 环境。恢复匹配的项目版本及其内嵌标定，再用 `~/.omo/runtime/current/bin/omo --version` 核对并重启。首次从独立旧 SDK 迁移时，旧环境仍在原路径，可切回原服务配置。回退不重新下发任何控制请求。

### 从旧版模型服务迁移

请用 `omo serve` 启动板端控制器。旧版独立推理进程不会自动转换成控制器服务。

1. 记录原虚拟环境、服务单元、设备 ID、存储目录和配置。备份项目、标定、日志和凭据，保留文件权限。停止使用中的控制会话。
2. 用 `systemctl --user list-units --all 'botlab-*' 'omo-hil*'` 核对已有服务，同时检查手动启动和容器进程。通过原服务管理器停止旧网关和 Agent。确认端口空闲，避免多个实例写入同一项目目录。
3. 按[两步安装指南](omo-assistant.md)安装并连接 OMO。核对设备身份，从可信源重新部署完整控制器项目。旧模型包不能作为控制器启动。
4. 如需回到旧 SDK，先停 OMO，再恢复原虚拟环境、对应配置及原服务。发行包中的 `rollback` 只管理已安装的 OMO 版本。旧版操作见[归档](archive/model-service.md)。

### 本机离线迁移验收

使用独立开发环境及可信的本机 wheel。`OMO_TEST_PREVIOUS` 需选用旧版 OMO 离线包。以下四个路径由测试人员提供，依赖目录要同时覆盖新旧包和当前 Python ABI。

```bash
export OMO_TEST_LEGACY=/path/to/botlab_python-0.4.1-py3-none-any.whl
export OMO_TEST_PREVIOUS=/previous/onboard_magic_os-0.1.0a1-py3-none-any.whl
export OMO_TEST_WHEEL=/candidate/onboard_magic_os-0.1.0a1-py3-none-any.whl
export OMO_TEST_WHEELHOUSE=/path/to/wheels
python -m pytest tests/omo/test_install_release.py tests/omo/test_install_release_migration.py -rs
```

依赖目录需包含固定提交的 `botlab_python-*.whl`、`cryptography>=42` 及当前 Python ABI 所需的全部依赖。测试在临时目录安装旧包和两个摘要不同的 OMO 包，经本机回环网关检查旧服务迁移、控制器握手、重启、重复安装、摘要错误、回退及原文件保留。它只重启测试进程，不调用 systemd、不连接板卡。目标机开机自启和真实用户配置迁移需另行验收。
