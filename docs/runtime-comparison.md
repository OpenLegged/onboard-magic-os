# 运行时差异报告

安装开发依赖后，在 OMO 根目录运行 `uv run --no-sync python -m scripts.compare_runtime processors`。工具复用测试里的原生计划执行器，按 50 Hz 回放网页已录制的处理器输入。输出 JSON，浮点数绝对容差为 1e-9，相对容差为零。首次偏离时输出节点、步骤、输出下标、预期值、实际值及单例重跑命令。没有浏览器输入的类型列在 `not_executed` 中。它们不计入执行数。

网页样本有变更时，用以下命令回放候选文件并生成本地审查补丁。输入须为可信的 BotLab 处理器样本。每次选用新的补丁文件名，避免把上次的成功结果当作本次结果。

```sh
mkdir -p tmp
python -m scripts.compare_runtime review \
  --golden "$BOTLAB_CHECKOUT/src/domain/python/golden/processors.json" \
  --patch tmp/processors.patch
```

缺输入、已有类型的样本数减少、声明或协议不兼容、缺少实现、数值不一致时返回非零，不生成新补丁。通过时输出样本数、步数、待补输入类型数和是否存在变更。补丁可能包含配置、输入和输出，仅供本地审查。请核对差异并单独运行跨端测试，脚本不修改仓库或自动合并。

## 对照两份已有的轨迹

```sh
python -m scripts.compare_runtime trace --web tmp/web.json --native tmp/native.json
```

两份文件使用相同结构，最小示例见 `tests/omo/test_compare_runtime.py` 的 `trace()`。单控制器与多控制器都要提供非空的 `controllers` 数组，控制器名称必须是唯一的非空字符串。每步 `output` 的键必须与声明一一对应。步骤索引为非负整数，按记录顺序严格递增，重置步也可以从 0 重新开始。顶层的 `format` 为 `omo-runtime-trace`，`version` 为 1，`run` 记录运行频率与参数，`declaration` 记录节点类型。按原顺序提供 `steps`，每步含 `index`、`time`、`dt`、`inputs`、`reset`、`nodes`、`output`、`events`、`metrics`。将观测和用户输入写入 `inputs`，将节点输出和策略状态写入 `nodes`。时间、输入与声明严格匹配。控制输出和状态绝对容差为 1e-6。以 _ms、_us 或 _ns 结尾的耗时指标按名称、单位、有限性与非负性检查。

默认只输出分类和步骤。加 `--private` 可在本机查看字段和值，勿公开私有结果。差异返回 1，格式读取错误返回 2。声明变化应核对 SDK 锁定版本，缺失节点要补齐原生实现，协议不一致应先对齐版本，缺失输入需重新录制。对照已有轨迹不会启动浏览器或连接设备。真实联调范围见[联调记录](hil-integration-check.md)。

## 直接运行两端并对照 HIL

在已安装前端依赖的 BotLab 检出上使用项目指定的 Node 版本，设置 `BOTLAB_CHECKOUT` 指向该目录，执行 `uv run --no-sync pytest tests/omo/test_runtime_capture.py`。单控制器、双控制器和 ONNX 策略都回放原生记录的同一批输入。单独的 HIL 用例通过内存总线暂停、恢复和重置后检查 ONNX 目标。未指定仓库且相邻目录缺少 BotLab 时会跳过；跨仓检查设置 `BOTLAB_REQUIRE_ENGINE_REPO=1` 使缺失检出直接失败。
