# 网页与原生执行联调记录

2026-12-30 在 Linux x86_64 上验证。OMO 基于 `bba4aa1`，含本分支的回归修改。BotLab 检出基线为 `b7b58e4`，网页安装引导仍指向 OMO `de0a4f1`。本次用 OMO 的锁定依赖 botlab-python `9490f0e`，与 BotLab 提交记录中的子模块指针一致。测试使用独立工作树中的锁定源码和冻结轨迹，没有切换原工作区的子模块或安装板端版本。

## 复现

在 OMO 根目录运行。将 BOTLAB_CHECKOUT 设为有可用前端依赖的 BotLab 目录，环境应有支持加载 TypeScript 的 Node。

```sh
export BOTLAB_CHECKOUT="$(cd ../BotLab && pwd)"
uv sync --locked --extra dev
cmp tests/fixtures/processors.json "$BOTLAB_CHECKOUT/src/domain/python/golden/processors.json"
cmp tests/fixtures/omo-direct-link.json "$BOTLAB_CHECKOUT/src/domain/hil/golden/omo-direct-link.json"
uv run --no-sync pytest tests/omo/test_golden_replay.py tests/omo/test_browser_contract.py \
  tests/omo/test_hil_subscription.py tests/omo/test_web_clock.py tests/omo/test_web_sim.py \
  tests/omo/test_rgb_preview.py tests/omo/test_omob_chain.py tests/omo/test_omob_page.py
```

## 已验证范围

- 处理器轨迹和直连协议样本与网页仓库逐字节一致。原生计划执行器回放处理器样本通过，握手、状态、重置和控制帧通过契约检查。
- 本机 Node 加载 BotLab 页面代码，连接回环地址上的 OMO 服务，执行配对、部署、同步步进、控制回执和停止。原测试在收到 STOP 后固定等 150 ms，可能漏收管理回复。改为等待两条确认后连续六轮通过。
- 另用测试时钟验证暂停、恢复、重置和停止，用原生仿真验证扫描历史按子步采集以及重置后重新采样。两个相机各自保留最近一帧，替换、清除与重置通过原生宿主测试。

## 仍需实测

- 在同一小场景对照原生、浏览器仿真与真实板卡 HIL 的逐帧记录。Node 测试没有运行浏览器渲染器，也没有接入板卡。
- 在 Linux ARM64 Python 3.10 板卡上按[离线安装指南](install-release.md)记录 ABI、glibc、包摘要与源码摘要，断网验证安装、控制运行时、服务和完整的 HIL 运行，记录推理次数与耗时。

## 173 补充验证

在 Linux x86_64 上以 BotLab `f38a07c4`、botlab-python `9490f0e` 运行配对测试。自定义控制器在控制步发布两像素 RGB，网页端用实际的 `OmoPreview` 和 `OmoWireSim` 模块从配对 WebSocket 读回红、绿两像素，再由页面更改参数，确认首像素切换为蓝色并最终清除预览。页面最后收齐 STOP 回执、停止回复与 run.ended。独立的 Vitest 用例覆盖慢读取、图像替换、清除和连接失效。未验证 Chrome 实际绘制。

`hil.preview` 是独立的管理请求，使用当前 `project_id`、`build_id`、`run_id` 与 `sensor`，仅在运行声明 `rgb_preview: true` 时使用。响应字段 `rgb` 为 null 时显示原图，否则为 RGB8 HWC 的 Base64 数据，同行提供整数 `height` 和 `width`。单帧最多 76800 像素。与控制帧共用传输连接，网络拥塞仍会影响可用带宽。

### 板端冷启动比较

同一设备、线程数、项目、推理提供方和输入条件下，按变更分别采集基线与候选版的成功运行日志，失败和取消单列，不能混入统计。不要仅为采集时序启动未确认安全的真机。运行

```sh
python -m scripts.compare_startup --before tmp/before/*.log --after tmp/after/*.log
```

报告按组输出各阶段和首条发布的 p50、p95、p99。host 包含进程启动开销，不能直接当作 source ROS 耗时。policy_ros_overlap_ms 为策略与 ROS 初始化时间窗口的交集。旧版缺少该字段时不推算。总时间取实际首条发布时刻与开始时刻之差。单个周期内的观测准备与推理时间另用 `scripts/first_frame.py` 分析。
