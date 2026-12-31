# 接管前的策略预热

**默认关闭，显式开启。** 真机策略计算进程在报告 `ready` 之前，对项目里每一个**确认无状态、无副作用的 CPU ONNX Runtime 会话**各跑两次推理，用零输入把 ONNX Runtime 的首次调用开销移到启动期。预热不推进策略时间、不写设备、不碰控制器的任何缓冲区、循环状态或计数器。只影响首个控制周期的推理耗时，不改变任何一帧的目标。

对应 [issue #32](https://github.com/OpenLegged/onboard-magic-os/issues/32)。

## 背景：Q1 上的首帧数据

启元 Q1 上的 Boxing 真机策略使用 ONNX Runtime 单线程。一次 880 帧运行中，从板端收到本帧最早的反馈到首次 ROS 发布完成，第一帧为 **41.85 ms**，后续 879 帧中位数为 **12.33 ms**；目标控制周期为 20 ms，首帧超出一个周期。

| 指标 | 首帧 | 后续帧中位数 |
| --- | ---: | ---: |
| 策略计算 | 33.02 ms | 5.05 ms |
| 其中 ONNX 推理 | 11.97 ms | 1.22 ms |
| 策略主线程 CPU 时间 | 22.65 ms | 4.76 ms |

模型会话在计算进程返回 `ready` 前已经创建。第一帧还会按真实反馈准备测量项，此外可能有延迟初始化或线程调度开销。上述区间存在包含或重叠关系，**现有数据无法确认单一根因**。本文的预热只针对其中可以隔离的一块：ONNX Runtime 会话的首次 `run`。启动至首发的秒级等待另行统计。

## 预热做什么

`src/omo/real/warmup.py` 在 `compute_worker` 里、`gc.collect()` 之前、`ready` 之前运行：

1. 列出共享会话池 `shared_session_pool()` 里**已加载**的会话，按资源 ID 逐一检查（见下节）。不合规的记为 `skipped`，带原因。
2. 对合规会话调用 `session.bind({})`。这会新建一份**私有**的 IOBinding 和全零的输入/输出缓冲区，形状取模型端口声明的静态形状。它和控制器之后为模型节点创建的 binding 是两个对象，不共享任何数组。
3. 在私有 binding 上 `run()` 两次：第一次吸收首次调用开销，第二次给出热态参考值。
4. 私有 binding 随作用域结束释放。这是全部清理：没有线程、文件或套接字。

被吸收的是 ONNX Runtime 进程级与会话级的首次调用成本：内存 arena 的增长与首次触页、kernel 的惰性初始化、feeds/fetches 管理器的建立、线程池的启动（多线程时）。**不会**被吸收、也刻意不去碰的：模型节点自己的 binding 创建（它在策略首次 `_infer` 时才发生）、按真实反馈准备测量项、观测填充、编译图与 Python 的首调路径、线程调度。这些要么需要真实反馈，要么无法可靠复位，保留原有行为。

### 为什么无状态、无副作用

- 控制器在 `ready` 时**还没有任何 binding**：`ModelProcessor._binding` 在第一次 `_infer` 才创建。预热访问不到它，也不会替它创建。
- 循环状态（recurrent state）由 `ModelProcessor` 以独立的 numpy 数组持有，每步显式拷入、拷出会话缓冲区；ONNX Runtime 的 CPU 会话本身是输入的纯函数，运行之间不保留任何影响输出的状态。预热的零输入只写自己的数组。
- 预热直接调用 binding 的 `run()`，不经过 `ModelProcessor._run_bound`，因此 `inference_observers`、`inference_timings`、步计数和 `calls` 都看不到它。首帧遥测里的 `calls` 仍为 1，`inference_ms` 仍是策略自己的测量。
- 唯一被改变的是 ONNX Runtime 的内部运行时状态（arena、线程池、缓存）——这正是目的，且对输出不可见。

## 哪些会话会被预热

`_confirm()` 要求**全部**成立，否则记为 `skipped` 并写明原因：

| 条件 | 跳过时的原因 |
| --- | --- |
| 对象类型**恰好**是 botlab 自带的 `OnnxRuntimeSession` 或其内部的 `_OrtSession`。子类、形似对象、`AcceleratorSession`（RKNN、BPU、辉羲 R1、TensorRT 等）和任何自定义 `InferenceSession` 都不行——它们的 `run` 可能驱动硬件或在调用间保存状态 | `unsupported session type <类名>` |
| 剥开包装后，内部恰好是 `_OrtSession` 包着原生 `onnxruntime.InferenceSession` | `unsupported ONNX session wrapper` |
| 实际会话 `get_providers()` 恰为 `["CPUExecutionProvider"]` | `not CPU-only: [...]` |
| 每个输入的每一维都是正整数。动态维不猜形状 | `input '<名>' has no static shape [...]` |
| 会话未被关闭 | `session is closed: ...` |
| 模型图是确定性的（见下） | `cannot verify a deterministic, stateless CPU graph` |

类型判断用 `type(session) in (_OrtSession, OnnxRuntimeSession)` 的精确匹配，不是 `isinstance`：一个重写了 `bind`/`run` 的子类就是自定义后端。

### 图级确定性检查

`src/omo/real/warmup_graph.py` 的 `deterministic()` 直接解析 ONNX Runtime 实际加载的模型字节（`InferenceSession._model_bytes`，会话池始终以字节构造会话，所以一定存在；从路径构造的会话没有字节可查，直接跳过），不依赖 `onnx` 包，板端无需安装。只有**标准域**内、全部节点都在已知纯算子表里（`Add`、`MatMul`、`Gemm`、`Relu`、`Tanh`、`Conv`、`LayerNormalization` 等）的平面图才通过。以下一律拒绝：随机算子（`RandomNormal`、`Dropout`、`Multinomial`）、控制流（`Loop`、`If`）、训练图、本地函数、非标准域（如 `com.microsoft`）以及无法解析的布局。

这比"ORT 会话是输入的纯函数"更严：它排除输出本身随机的图，也排除含自定义算子的图——后者即使无状态，也可能在首次 `run` 里初始化设备。

## 开启方式

环境变量 `OMO_POLICY_WARMUP`，由**策略计算进程**读取：

| 取值 | 含义 |
| --- | --- |
| 未设置、空、`0`、`off`、`false` | 关闭（默认）。worker 的握手、stderr 与改动前完全一致，不多一行日志 |
| `1`、`on`、`true` | 开启。大小写不敏感，首尾空白忽略 |
| 其他 | worker 以 `OMO_POLICY_WARMUP must be 0 or 1, got ...` 拒绝启动，策略不可用。拼错的设置不能悄悄让首帧保持冷态 |

该变量已在 `src/omo/manage.py` 的 `_host_environment` 白名单里（提交 `a600a94`），经托管服务启动的 sender 与常驻 worker 都能收到它。在板端服务环境（如 systemd 单元的 `Environment=`）或运行 `omo ros host` / `omo wire host` 的 shell 里设置即可。

## 记录：预热做了什么、花了多少

开启时，worker 的 `ready` 握手多一个 `warmup` 字段，发送端在 `omo-inference` 之后把它打印为一行 `omo-warmup:`（stderr，与 `omo-inference` 同一日志）：

```text
omo-warmup: {"status": "warmed", "runs": 2, "total_ms": 1.5168,
  "sessions": {"assets/policy.onnx": {"status": "warmed", "shapes": {"obs": [1, 780]},
                                      "bind_ms": 0.0931, "run_ms": [0.5312, 0.3564]}}}}
```

| 字段 | 含义 |
| --- | --- |
| `status` | 整体结果，按 `failed` > `cancelled` > `deadline` > `warmed` > `skipped` 取最严重者 |
| `runs` | 每个会话的运行次数，固定为 2 |
| `total_ms` | **预热带来的额外启动成本**：从列出会话到最后一个会话结束的墙钟时间。它落在 `StartupTiming` 的 `policy` 阶段内，可对比开/关时 `phases_ms.policy` 的差 |
| `sessions.<资源 ID>.bind_ms` | 建立私有 binding 的时间 |
| `sessions.<资源 ID>.run_ms` | 两次 `run()` 各自的墙钟时间。首个含首次调用开销，第二个是热态参考 |
| `sessions.<资源 ID>.shapes` | 实际绑定的输入形状 |
| `reason` | `skipped` / `failed` / `cancelled` / `deadline` 时说明原因。`failed` 的格式是 `异常类名: 消息` |

时间用 `perf_counter`，保留 4 位小数（µs）。所有值有限，可直接 `json.loads`。

### 失败、取消、超时与正常退出

| 情形 | 行为 |
| --- | --- |
| 某个会话 `bind` 或 `run` 抛出 `Exception` | 该会话记 `failed`，释放其私有 binding，**继续**处理下一个会话。worker 照常 `ready`，策略的首帧按原样冷跑——与没开预热时一样。模型真有问题时首帧会以同一个错误停止策略 |
| 不支持预热 | 没有模型时 `status: skipped`、`sessions: {}`；有模型但都不合规时逐个写原因。不绑定任何会话 |
| 启动取消 | 每个会话开始前用 `select` 看一眼控制套接字。`ready` 之前那里不应有数据，所以可读即发送端已放弃（EOF）。未开始的会话全部记 `cancelled`，不再增加延迟。预热**不读**套接字，EOF 留给后面的步进循环按原路径处理，常驻 worker 正常退出 |
| 超出预算 | 预算 `BUDGET_S = 2.0` s，在会话之间检查。超时后未开始的会话记 `deadline`。一个慢会话本身可以超出预算，总延迟至多为预算加一个会话。发送端给整个握手 60 s |
| 正常退出 | 预热只持有私有 binding，退出时随作用域释放；`gc.collect()` 在预热之后执行，首帧之前没有预热留下的垃圾。常驻（standby）worker 一次运行结束后回到 keeper，下一次运行重新加载会话、重新预热 |

`KeyboardInterrupt` 等非 `Exception` 照常穿透，由 `compute_worker` 原有的 `ExitStack` 清理。

## 离线实测（开发机，**不是 Q1**）

以下数据来自 x86_64 开发机（12 vCPU 虚拟机，Intel i5-12500，ONNX Runtime 1.30.0 CPU 提供程序，Python 3.11，`OMO_ORT_THREADS=1`），**不能替代 Q1 验收**。它验证的是机制与记账，不是收益。

**方法**　合成 Gemm-Relu-MLP 策略 `780 → [1024, 512, 256] → 2`（Tanh 输出），经真实 `open_policy` 路径每次启动新的 worker 子进程，worker 绑定到一个 CPU；回放相同位置 60 帧；每档 10 次冷启动。`inference_ms`、`compute_ms` 取自 worker 的步回复，与 Q1 数据同源；`reply_ms` 是发送端从请求到收到回复的墙钟时间，不含 ROS 发布。

| 指标（中位数，ms） | 关闭预热 | 开启预热 |
| --- | ---: | ---: |
| 首帧 ONNX 推理 `inference_ms` | 0.535（0.490–0.754） | 0.395（0.308–0.503） |
| 后续帧 ONNX 推理 | 0.429 | 0.433 |
| 首帧策略计算 `compute_ms` | 2.056（1.712–2.675） | 2.039（1.517–2.318） |
| 后续帧策略计算 | 0.858 | 0.867 |
| 首帧请求到回复 `reply_ms` | 3.375 | 3.409 |
| 首帧计算超过 20 ms 的比例 | 0 / 10 | 0 / 10 |
| 预热自身 `total_ms` | — | 1.517（1.253–1.734） |
| 预热两次 `run_ms` | — | 0.531 / 0.356 |

**读法**

- 这台机器上 ONNX Runtime 的首次调用开销约为 **0.11 ms**（冷态首帧 0.535 对后续 0.429）。开启预热后，首帧推理 0.395 ms，与稳态无差别；预热自己的第一次运行 0.531 ms 正好吸收了这块开销，第二次 0.356 ms 是热态。
- 首帧策略计算几乎没变（2.056 → 2.039）。首帧里推理之外还有约 **1.1–1.6 ms**（节点 binding 建立、测量项准备、首调路径），这是本预热刻意不碰的部分，在这台机器上它是首帧开销的主体。
- 额外启动成本 1.5 ms，不到一个控制周期的十分之一。
- 不绑核的两组（同一小模型 8 次、`780 → [4096, 2048, 1024] → 2` 大模型 8 次）结论相同：首帧推理与预热开销同量级，但虚拟 CPU 调度让后续帧推理的中位数在 0.42–4.7 ms 之间漂移，冷热对比被淹没在噪声里。**在这台机器上，首帧超出 20 ms 的比例为 0，没有 Q1 那种量级的首帧问题可供回收。**

Q1 报告的推理首帧差距（11.97 对 1.22 ms）约为本机的 100 倍，首帧整体 41.85 ms 超出周期。差距来自慢核上更大的首次触页、频率爬升与调度延迟，还是别的因素，只能在 Q1 上分辨。

## 在 Q1 上验收

1. 在服务环境中设置 `OMO_POLICY_WARMUP=1`，`OMO_ORT_THREADS` 与平时一致。
2. 同一模型、同一线程数、同一输入回放，关闭与开启各做**多轮冷启动**（每轮都是新进程）。每轮从日志取 `omo-warmup:` 行，从 `<编号>.timing.csv` 取首行与后续行。
3. 对比：首帧 `inference_ms`、`compute_ms`、`first_output_ms`；后续帧分位数；`StartupTiming` 的 `phases_ms.policy`（含预热）与启动到首发的总时间；首帧超出一个控制周期的比例；首个发布结果。
4. 核对首帧 `calls == 1`，`omo-warmup` 里每个策略会话都是 `warmed`，并且首个目标与随后序列、循环状态和历史观测与关闭预热时一致。
5. 独立报告策略准备时间：首帧 `compute_ms − inference_ms` 不受本预热影响，应单独列出。

## 验收状态

- [ ] Q1 上多轮冷启动的前后数据，首帧超出一个控制周期的比例，策略准备时间单独报告。**待 Q1 实测**；本文的离线数据不能替代。
- [x] 首个有效目标与后续序列、循环状态、历史观测与原策略一致，不消耗首个真实输入。`tests/omo/test_policy_warmup.py`：`ModelProcessor` 节点级（binding、循环状态缓冲区、输入输出、步计数、观察者全部不变，后续步与从未预热的节点逐步相等），`open_policy` 子进程级冷/热目标序列相等且等于模型解析值，standby 常驻 worker 两代运行各自从零状态开始。
- [x] 不支持预热、预热失败、启动取消、正常退出。预热不获取设备、不发送控制命令；握手、超时、授权检查未改动。
- [x] `OMO_POLICY_WARMUP` 进入 `_host_environment` 白名单（`a600a94`，`src/omo/manage.py`）。

## 已知限制

- 预热吸收的是会话级开销。策略自己的 binding 仍有一次性的首次使用成本，这部分留在首帧。
- 多线程会话的线程池在预热后会短暂自旋再休眠；若 `ready` 到首个请求的间隔超过自旋窗口，这部分收益会衰减。Q1 为单线程，不受影响。
- 只处理 `shared_session_pool()` 里的会话。经 `Model.predict` 或其他路径加载的模型不在此列。
- 图级检查是白名单：含非标准域算子（如 `com.microsoft` 的 `Gelu`）或控制流的模型即使无状态也不会预热，日志以 `cannot verify a deterministic, stateless CPU graph` 说明。
- 开启后 `open_policy` 的 stderr 多一行。现有测试在 `OMO_POLICY_WARMUP` 未设置的前提下断言 stderr 恰好一行；不要在跑测试的环境里全局设置它。

## 2026-12-31 RK3588 补验（按本轮指定设备）

Orange Pi 5 Plus、Linux ARM64、Python 3.10、CPUExecutionProvider 单线程。隔离网络，使用真实策略子进程和虚拟关节输入。每组先冷后暖，各启动独立进程；每档运行 30 帧，共 10 对。模型为两输入的循环累加器，检查每步调用一次、循环状态及全部目标。复现单组：

```sh
OMO_WARMUP_REPORT=tmp/bench/1 python -m pytest -s tests/omo/test_benchmark_warmup.py -k real_worker
python -m scripts.benchmark_warmup --cold tmp/bench/1/cold.json --warm tmp/bench/1/warm.json
```

各组中位数，单位 ms，顺序为关闭 / 开启：

- 策略就绪 1188.2239 / 1197.4102；预热阶段本身 1.0545。进程就绪差还包含调度和加载波动。
- 首帧测量准备 0.5788 / 0.5822，模型推理 0.1140 / 0.0802，计算总计 3.4263 / 3.3770。逐组扣除准备与推理后的其余计算 2.7225 / 2.7077，仍占主要部分。
- 首帧从请求到回复 4.5364 / 4.5099，两组超过 20 ms 均为 0/10；600 帧按冷热配对，全部目标逐值一致。
- 先在每轮的后 29 帧取计算耗时分位数，再跨轮取中位数：p50 为 0.3473 / 0.3503，p95 为 0.5174 / 0.7150，p99 为 0.8044 / 0.9286。

此模型上首帧推理略降，未见后续延迟改善，保持默认关闭。时间终点是工作进程回复，未测试执行器发布。此数据仅适用于 RK3588 上的测试模型；原始 Q1 Boxing 工况仍无复测数据。
