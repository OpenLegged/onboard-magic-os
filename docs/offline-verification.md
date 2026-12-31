# 离线安装包检查与 RK3588 联调

在打包机上用 `uv sync --locked --extra dev` 准备检查环境（包含 `packaging`）。检查器读取 `install_board.py --pack` 的原始 tar 文件，无需连接设备。

```sh
uv run --no-sync python scripts/check_offline_bundle.py tmp/omo-arm64.tar \
  --platform aarch64-3.10.12-2.35 --report tmp/report.json
```

传输后用 `--expect-sha256` 指定打包机上记录的摘要。检查项包括清单和 wheel 内容、固定的 SDK 源码摘要、平台标签、依赖闭包、可选加速工具。出现警告时核对目标系统；内核版本等环境标记可能需要板端判断。报告含包名和元数据，仅在本地保留。继续按[安装指南](install-release.md)核对实际安装、导入和服务。

## 2026-12-31 隔离验收

Orange Pi 5 Plus，RK3588、aarch64、CPython 3.10.12、glibc 2.35、ROS 2 Humble。OMO 0.5.0 候选运行时代码 `a600a94`，BotLab `f38a07c4`，botlab-python `9490f0e`。两端包 SHA-256 一致：`715e67dada06b94f62543d760d220e09fce8b961c418382da446ef55bad48a1c`。SDK 136 个文件摘要 `9e353d862b82a0803d2d89965e0ea88f3ed32fedba8f5c0d67bc90730561686e`。

- 打包机传入 tar 和测试依赖。在板端私有临时目录里用 `unshare -Urn` 关闭安装进程的网络，执行包内 `install_release.py --root <临时目录> install`，传入 OMO wheel 及摘要、`--wheelhouse` 和本地 `--pip` wheel。安装器完成固定依赖检查和原生扩展编译。加载 Humble 环境后成功导入 `_ros_native`。未切换系统服务。
- 将 simdjson 1.0.2 的 ARM64 开发包和动态库按系统软件源摘要核对后解压到临时前缀。按[独立内核](native-runtime.md)用该前缀构建，graph、loop、bench 三项通过，未启用独立内核的 ONNX 选项。
- 用已安装环境运行 `tests/omo/test_omob_page.py`，Node 24 在板端运行 BotLab 页面模块，服务绑定回环随机端口。经 WebSocket 部署、启动、同步步进、停止。检查每个收到的推理样本调用一次、推理耗时为正且不超过计算时间；另一路检查红绿像素、蓝绿替换及清除。173 上通过独立 Chrome 154 页面运行相同配对场景，服务在 173。两次都收齐停止回执、管理回复和结束事件。随后完成以下跨机直连。
- `tests/omo/test_runtime_capture.py` 在同一批 MuJoCo 样本上比较原生和网页执行器。另用内存总线的 HIL 适配器回放同一 ONNX 策略，暂停后恢复、重置并逐步对照目标。子步扫描顺序与重置另外由 `test_hil_subscription.py` 验证。

## 板端计时（毫秒，中位数）

- 5 对独立 Python 进程，继承同一 Humble 环境，导入 rclpy 与 sensor_msgs。重复 source 727.44，直接启动 478.10。
- 3 对启动，使用 `test_live.py` 的模拟驱动与真实策略进程。基线在启动策略线程后立即等待就绪，候选允许并行。仅模拟端口时至首次模拟发布为 1237.40 / 1247.74，未见改善。另在独立网络命名空间仅启用回环，创建无指令的 JointState 发布者，端口初始化中启动独立 rclpy 进程等待发现；串行 1863.36，并行 1294.52。未向硬件发布命令。
- `test_policy_warmup.py` 的累加模型，5 对独立工作进程，前六步每步调用一次且输出相同。首步推理冷态 0.1085，开启预热 0.0752。未验证 Q1 Boxing 策略的周期超时率，预热保持默认关闭。

## 173 Chrome 到 RK3588 的跨机补验

2026-12-31 在板端独立临时目录重新离线安装同一包。以 `test_omob_page.py` 的两个配对用例为基础，板端测试夹具通过回环管理连接部署项目，启用仅绑定测试网卡的临时直连服务。173 上的 Chrome 154 使用 BotLab `BoardChannel`、`OmoWireSim` 和 `OmoPreview`，通过加密 WebSocket 直接连接板端，启动、步进并停止项目。两例都通过：

- 图像、深度与扫描输入经过 ONNX 控制器，检查监控样本调用次数和推理耗时。
- 预览依次返回红绿、蓝绿、清除，检查控制序号、STOP 回执、管理回复及运行结束事件。

浏览器运行独立测试页面，部署由板端夹具完成。未接管机器人，未替换系统服务。完整编辑器交互测试与跨机协议测试分开执行。
