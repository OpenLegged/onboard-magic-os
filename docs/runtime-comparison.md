# 运行时差异报告

安装开发依赖后，在 OMO 根目录运行 `uv run --no-sync python -m scripts.compare_runtime processors`。工具复用测试里的原生计划执行器，按 50 Hz 回放网页已录制的处理器输入。输出 JSON，浮点数绝对容差为 1e-9，相对容差为零。首次偏离时输出节点、步骤、输出下标、预期值、实际值及单例重跑命令。没有浏览器输入的类型列在 `not_executed` 中。它们不计入执行数。

网页录制样本有变更时，先检查声明与协议版本，运行以下命令生成供审查的更新。diff 的退出码 1 表示有差异。核对后再更新样本，执行回放。工具不写回仓库，不会自动合并。

```sh
mkdir -p tmp
diff -u --label a/tests/fixtures/processors.json --label b/tests/fixtures/processors.json \
  tests/fixtures/processors.json "$BOTLAB_CHECKOUT/src/domain/python/golden/processors.json" >tmp/processors.patch
```

## 对照两份已有的轨迹

```sh
python -m scripts.compare_runtime trace --web tmp/web.json --native tmp/native.json
```

两份文件使用相同结构，最小示例见 `tests/omo/test_compare_runtime.py` 的 `trace()`。单控制器与多控制器都要提供非空的 `controllers` 数组，控制器名称必须是唯一的非空字符串。每步 `output` 的键必须与声明一一对应。步骤索引为非负整数，按记录顺序严格递增，重置步也可以从 0 重新开始。顶层的 `format` 为 `omo-runtime-trace`，`version` 为 1，`run` 记录运行频率与参数，`declaration` 记录节点类型。按原顺序提供 `steps`，每步含 `index`、`time`、`dt`、`inputs`、`reset`、`nodes`、`output`、`events`、`metrics`。将观测和用户输入写入 `inputs`，将节点输出和策略状态写入 `nodes`。时间、输入与声明严格匹配。控制输出和状态绝对容差为 1e-6。以 _ms、_us 或 _ns 结尾的耗时指标按名称、单位、有限性与非负性检查。

默认只输出分类和步骤。加 `--private` 可在本机查看字段和值，勿公开私有结果。差异返回 1，格式读取错误返回 2。声明变化应核对 SDK 锁定版本，缺失节点要补齐原生实现，协议不一致应先对齐版本，缺失输入需重新录制。对照已有轨迹不会启动浏览器或连接设备。真实联调范围见[联调记录](hil-integration-check.md)。
