# OMO 文档索引

[架构与数据流](architecture.md)说明运行位置、进程分工和控制周期。安装、连接和日常使用按 [OMO 使用帮助（AI 助手专用）](omo-assistant.md)或 [OMO usage guide (for AI assistants)](omo-assistant.en.md)操作。

## 部署与调试

- [网页 HIL](hil.md)涵盖 SSH 隧道、[局域网和 USB 直连](hil.md#局域网和-usb-直连)、部署、同步步进和监控指标。开发者另见[直连协议](board-channel.md)与[页面链路与控制器进程](page-link.md)（运行期间控制器进程直接读写网页连接）。
- [Sim2Real 配置](sim2real.md)说明项目绑定、预设限位、设备接口与启停授权。可对照[精简模板](config/sim2real.yaml)和[多话题示例](config/sim2real-mapped.yaml)填写。
- [真机调试](real-ros-port.md)涵盖数据采集、关节标定、策略输出、停止结果和逐帧耗时。[板端轨迹录制](robot-recording.md)说明怎样下载 NPZ、CSV，按时间对齐传感器和控制目标。
- [安装与发行](install-release.md)包含依赖、离线部署、升级和回退。

## 项目与开发

- [独立 C++ 控制内核](native-runtime.md)介绍静态计划、测量回放、内存设备和硬件接入边界。
- [搭建项目](project-setup.md) · [选用组件](decision-table.md) · [组件参考](component-reference.md) · [ONNX 导出](onnx-export.md) · [错误排查](error-guide.md)
- [Python SDK 与 CLI](sdk-cli.md) · [本机原生运行时](sdk-cli.md#native-local-runtime) · [开发与打包](sdk-cli.md#development)
- [通过 CLI 控制网页](control-assistant.md) · [English guide](control-assistant.en.md) · [控制协议](control-protocol.md) · [托管接口](control-hosting.md)

## 版本和历史

[归档](archive/README.md)保留旧版模型推理服务、阶段计划、性能试验和 Q1 现场记录。安装后运行 `botlab docs` 可定位 botlab-python 的随包文档；OMO 自身文档随 wheel 安装在 `omo/docs/`。文档间的链接和模板可离线打开，源码与示例链接指向 GitHub `main`。
