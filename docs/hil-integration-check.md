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
- 相机输入覆盖网页到控制器的方向。处理后 RGB 回传、慢显示端丢旧帧与断线恢复仍需独立验证。
- 在 Linux ARM64 Python 3.10 板卡上按[离线安装指南](install-release.md)记录 ABI、glibc、包摘要与源码摘要，断网验证安装、控制运行时、服务和完整的 HIL 运行，记录推理次数与耗时。
