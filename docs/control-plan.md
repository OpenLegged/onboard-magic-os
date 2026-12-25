# BotLab 控制计划与机载任务

## 项目和执行器

公共 SDK 由 [botlab-python](https://github.com/OpenLegged/botlab-python) 维护。网页子模块、本地 CLI 与 OMO 的 Python 运行时固定到同一个 tag，当前值见 OMO 的 `pyproject.toml`。板端离线安装包分别携带 OMO 和 botlab-python 的 wheel。控制图执行、模型管理、时钟、设备适配和任务归 OMO。板端独立选择 C++ 加速或 Python 处理器。无需在同一环境安装两个提供 `botlab` 的包。

- Web 仿真和本地开发各自执行计划。网页 HIL 由板端计算控制指令，网页提供同拍观测并推进物理。真机由板端采样和调度。
- `Controller.step` 的 `qpos` 和 `qvel` 与 `scene_qpos` 和 `scene_qvel` 都是整场快照。旧版 OMO 依赖机器人切片的源码请改用 `robot_qpos`、`robot_qvel`。关节和基座具名字段始终属于当前机器人。信号图 `robot.qpos(indices)` 的索引仍以机器人为起点。
- 四个新节点为 `proc-sample-hold`、`proc-signal-dropout`、`obs-ray-scan` 和 `obs-sensor-samples`。后两者需由物理宿主采样。HIL 使用网页仿真的传感器数据。真机运行仍需实际反馈映射。普通运行时回放不代表每个节点都有 C++ 实现。

## 生成与验证

在装有配套 botlab-python 的开发环境中，可运行以下命令。

```bash
botlab build ./project --control-plan ./project/control-plan.json
```

把文件与原始项目文本和资源一同交付。网页连接支持 v1 的 OMO 时会自动生成此文件。计划包含解析后的 `manifest` 和 `compiledController`，使用现有 ABI、必需节点清单和项目摘要。部署归档与 `build_id` 还覆盖计划字节和资源。摘要用于一致性检查，不验证发布者身份。仅部署可信项目。

管理器通过 `status.capabilities.control_plan` 报告 SDK 版本、计划版本、ABI、观测约定及 HIL 和真机各自的静态节点、控制器组、场景回调和自定义控制器能力。提交归档和启动所选版本均校验实际计划。设备配置、测量和输出模式还会单独校验。使用历史构建时，以该构建的内容为准。

真机在 `real.optional_metric_nodes` 中单独列出只用于指标时可省略的观测类型。网页和板端分别检查图中每个节点的用途。例如，`robot.base_height()` 仅用于 `metrics` 时，仿真保留高度值，真机缺少高度测量时跳过这项指标及其衍生指标。只要高度还参与动作、控制输出或信号发送，真机就会拒绝该计划。原始计划和摘要保持不变。旧版板端未声明此能力时，网页继续按原有节点清单检查。

有 `control-plan.json` 时，加载器验证声明、摘要、资源和图，直接注册图并执行，跳过项目的 `controller.py` 和 `main.py`。损坏的计划会被拒绝。包含 `compute()`、自定义控制器、动作修改器或场景回调时使用源码路径，要求相应宿主支持。更新源码或资源后须重新构建。已有历史源码项目继续由板端 Python 加载。

升级 SDK 时，按[安装指南](install-release.md)更新 OMO 的 botlab-python 依赖、源码摘要及锁文件。`SDK_REVISION` 直接取自 `omo._pin.BOTLAB_COMMIT`，即固定 tag 指向的提交。将 BotLab 的 `vendor/botlab-python` 子模块和 CLI 安装引导固定到同一 tag，并将板端安装引导和 CI 指向配套的 OMO tag。核对网页导出的 `src/domain/python/golden/processors.json` 与 `tests/fixtures/processors.json`，再从 BotLab 执行 `bash scripts/ci/check-omo.sh ../onboard-magic-os`，验证 SDK 文件、处理器回放和模板运行结果。

## 板端独立任务

`omo task` 是板端本地的前台任务管理命令，可由板端服务管理器托管。它不开放网络接口，不自动启动，不会接管正在运行的网页任务。网页调试继续按原有连接和续租规则停止。本地任务由独立的板端进程管理，即使没有打开网页也可工作。请在安装 OMO 的同一系统账号和设备环境中操作，以共享控制权锁。

运行前核对当前项目、完整构建 ID、设备标定和已批准的生命周期。命令 `omo task run --help` 列出参数。实际运行必须明确提供 `--root`、`--project-id`、`--build-id`、`--device` 和 `--confirm-motion`。启动与恢复都会核对版本、文件、机型配置、批准及新鲜反馈，使用既有的真机发送进程和停机确认流程。

默认不限制任务总时长。任务可持续运行至正常结束、主动停止、进程退出或发生故障。需要定时结束时，可传入 `--seconds` 和正数秒数，例如 `--seconds 259200` 表示 72 小时，启动等待和暂停时间都计入。未指定时，任务记录的 `seconds` 为 `null`。任务总时长独立于[发送超时](sim2real.md#43-真机输出保护)、控制权和停机确认。观测年龄和多路时间差仅供监控。

- `omo task status --root DIR` 查看任务 ID、代次和结果。任务日志在 `DIR/tasks/<id>.log`。
- `pause`、`stop` 使用同样的根目录和 `--task-id`。收到操作请求后请通过 status 查看实际结果。暂停会停止并释放设备，只有已确认停止的任务可以进入暂停。阻尼模式不支持暂停。
- `resume` 还需要同一个 `--build-id` 和新的 `--confirm-motion`，重新准备并从初始状态运行下一代控制器。不会继续发送暂停前的旧指令。
- 发送阻尼和已确认静止分别报告。若停止或释放未确认，先核查设备状态。管理进程退出会关闭子进程租约。中断的任务不会自动恢复。

自动测试使用模拟发送器和回环进程。真实设备上的控制权交接、时序、停止回执和故障处理仍需按机型验收。
