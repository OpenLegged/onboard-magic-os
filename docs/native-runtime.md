# 独立 C++ 控制内核

`runtime/` 提供单独构建的 `omo-runtime` 可执行文件与 `omo_runtime` 静态库。当前可以检查静态计划、回放已标定的测量数据、使用内存设备按真实时钟运行。网页 HIL 与 ROS 1、ROS 2 发送进程继续使用板端安装的 OMO 和 CPython 扩展。这三个新命令都不会连接电机。

## 项目如何执行

```text
开发机   BotLab 项目 → SDK 离线编译 → Control Plan v1 + ONNX 文件
                                           │
机载端   OMO C++ 启动时校验、排序、分配缓冲区、创建模型会话
                                           │
         Device.read → 观测和历史 → 策略推理 → 位置目标
              │                                  │
              └────── 最新关节反馈 → PD 和力矩限幅 ←┘
                                       │
                           Device.publish → 停止时确认结果
```

开发机和板端通过计划与资产交接。SDK 在开发机导入受信任的项目代码。C++ 进程只读取计划和模型，构建及运行均无需 Python 解释器、Python 头文件或 MuJoCo。清单里的 `mujoco` 标识关节坐标和计划 ABI，设备适配器负责将实测数据转换到对应坐标。载入失败时进程直接报错退出。

## 从仓库根目录试跑

准备 C++17 编译器、CMake 3.18+ 和 simdjson 开发包。Ubuntu 可安装 `libsimdjson-dev`，macOS 可用 Homebrew 安装 `simdjson`。内置双关节计划由 `examples/arm` 导出，可以直接使用。

```bash
cmake -S runtime -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --parallel
ctest --test-dir build/core --output-on-failure
build/core/omo-runtime check runtime/tests/arm.json
build/core/omo-runtime replay runtime/tests/arm.json < runtime/examples/arm.jsonl
build/core/omo-runtime bench runtime/tests/arm.json 501 250
```

- `check` 解析版本、能力、端口、图结构和参数，并打开引用的模型。输出关节数、策略频率、所需的 IMU 字段。成功仅说明计划能载入。
- `replay` 每行输入一拍，输出一行位置、速度、增益、前馈、对称力矩上限和计算后的力矩。关节数组按模型原始顺序，位置用弧度，速度用弧度每秒。IMU 使用 wxyz 单位四元数和机体系角速度。单独一行 `{"reset":true}` 清空历史与上一动作。回放不按物理时钟等待。
- `bench` 的两个数字指定发送次数和频率。示例以 250 Hz 发送，策略按计划的 50 Hz 更新，期间每次发送都用最新反馈重算力矩。设备生成合成反馈，结果中的 `hardware=false` 表示所有读写发生在内存中。`max_tick_us` 是本次从读取到发布的最大耗时，不含调度等待，不能用来承诺硬实时延迟。

## 带模型的项目

开发机在已安装本仓库依赖的环境中执行导出。输出目录必须是新目录。仓库自带的两个样例和用户项目都需要使用 SDK 的标准 `main.py` 入口。导出器不会改写入口，计划中的 `projectDigest` 对应实际参与编译的项目文本。

```bash
PYTHONPATH=src python runtime/export_plan.py examples/floating-arm build/policy
```

目标机准备 ONNX Runtime CPU 开发包，设置 `ONNXRUNTIME_ROOT` 指向含 `include/` 和 `lib/` 的目录。也可通过 `-DOMO_ORT_INCLUDE_DIR=...` 和 `-DOMO_ORT_LIBRARY=...` 分别提供 C 头文件目录和动态库完整路径。构建默认不下载依赖。显式指定 `-DOMO_FETCH_ORT_HEADER=ON` 时才从微软下载并核对固定 SHA-256 的 v1.20.1 C 头文件，需配合兼容的 1.20.1 或更新的 1.x 库。

```bash
cmake -S runtime -B build/onnx -DCMAKE_BUILD_TYPE=Release -DOMO_WITH_ONNX=ON
cmake --build build/onnx --parallel
ctest --test-dir build/onnx --output-on-failure
build/onnx/omo-runtime check build/policy/control-plan.json
build/onnx/omo-runtime replay build/policy/control-plan.json < runtime/examples/floating-arm.jsonl
build/onnx/omo-runtime bench build/policy/control-plan.json 501 250
```

部署时整体复制导出目录，保持模型相对路径。目标机动态加载器必须能找到 simdjson 和启用的 ONNX Runtime 库。当前只对 `projectDigest` 检查格式，进程无法从计划反推源码或校验部署身份。管理层仍须验证项目来源、版本及资产完整性。

## 已覆盖的静态计划

| 环节 | 支持范围 |
| --- | --- |
| 输入 | v1 单机器人，常量、关节位置与速度、根节点投影重力、机体系角速度、上一拍动作 |
| 信号 | 索引和拼接、标量和向量运算、仿射变换、限幅、按帧或按项堆叠历史、采样间隔和初始填充 |
| 推理 | CPU，单输入单输出，固定形状的 float32 张量 `[N]` 或 `[1,N]`，权重内嵌。相同模型复用会话 |
| 输出 | 单动作边界、静态增益位置 PD、对称静态力矩限幅和逐关节转速限矩。要求 PD 直读原始关节，执行器顺序与关节一致 |

运行时按 `jointNames` 读取[机器人预设的 `limits`](sim2real.md#23-预设中的控制限制)。加载计划时检查目标速度、工作增益和 PD 力矩范围。运行中按已启用的目标角范围和 `slew` 检查指令，越界或节点输出非有限值会终止运行。计算 PD 力矩时，按反馈速度与 `limits.torqueSpeed` 限制驱动方向的力矩，静态上限仍生效。使用 `Command` 接口的 C++ 代码需重新编译。

Python 回调、多机器人、原始执行器控制和动态增益暂不支持。每个信号上限 65,536 个元素，图中信号与历史缓冲区合计上限 4,194,304 个元素。ONNX Runtime 自身可能在执行时分配内存。

## 设备接入边界

`omo::rt::ControlLoop` 由调用线程驱动，使用单调时钟。默认 `run()` 没有总运行时限。授权失效、主动停止、反馈缺失或超时、目标过期、发送失败和异常都结束循环。进入已授权会话后只请求一次停止，并分别记录退出原因和停止确认。尚未取得授权时不读写设备。

设备接入需实现 `runtime/include/omo/loop.hpp` 的 `Device` 接口。上层必须绑定独占会话、核对机型与关节映射、校验设备限位和标定。每次写入须再检查授权及截止时间，并提供独立看门狗和可验证的停止回执。当前是同步调用，推理或驱动卡住时循环线程无法抢占它。接入真实设备仍需对接现有管理服务、ROS 1 或 ROS 2 与原厂消息，完成 ARM 板卡负载、掉线和停机验证。

## 与现有 OMO 对照

安装开发依赖后，以下测试把相同测量序列分别交给 C++ 和 OMO 的 `ReplayController`，逐拍比较七组输出。另有独立的 CTest 覆盖时钟、过期、停止确认及模型错误。

```bash
PYTHONPATH=src OMO_RUNTIME_BIN="$PWD/build/onnx/omo-runtime" OMO_RUNTIME_ONNX=1 \
  python -m pytest runtime/tests
```
