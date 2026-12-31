# 真机启动动作

项目维护者在完成离线回放和设备安全评估后，可在 `config/sim2real.yaml` 声明允许用于真机启动的动作子集。例如

```yaml
real_motion:
  default: 0
  options:
    - {value: 0, label: short}
    - {value: 2, label: long}
```

默认值必须与项目声明的离散参数 `motion_id` 一致。选项中的每个整数和名称须匹配控制器声明，允许本地化名称中的一种。不得仅凭仿真可用推断动作适用于真机。

配对页面从 `robot.observe` 的 `real_motion` 读取选项，核对当前项目的参数和部署构建。操作者在启动确认框核对设备、构建、名称及动作编号。`start` 沿用当前设备、构建和观测流，增加整数 `motion_id`。旧客户端省略时只选项目默认值。标定不接受该字段。

运行记录 `start_motion` 表示板端接收的选择。策略进程在报告就绪前再次检查已加载控制器并应用参数。协议的启动回复仅表示进程已启动，实际输出仍以首条控制回执为准。选择过期、名称不匹配或策略加载失败时检查运行错误，不能据此认定设备已运动。

上面的基础配置只授权启动。运行中 `robot.input` 会拒绝动作覆盖。先停止并重新确认动作。禁止把仿真场景复位当作真机姿态过渡。

## 可选：连续策略内切换参考片段

未声明 `real_motion.transition` 的项目仍只支持启动选择。下面仅为测试用双关节夹具，数值不可直接用于机器人。项目维护者必须依据设备和训练约定逐项确定限值、初始关节姿态和片段长度。

```yaml
real_motion:
  default: 0
  options:
    - {value: 0, label: short}
    - {value: 2, label: long}
  transition:
    steps: 3
    max_step: 0.06
    position_tolerance: 0.1
    max_velocity: 0.1
    max_angular_velocity: 1.0
    max_tilt_rad: 0.2
    clips:
      - {value: 0, frames: 3, start: {joint0: 0.0, joint1: 0.0}}
      - {value: 2, frames: 8, start: {joint0: 0.0, joint1: 0.0}}
```

- 只支持单个连续运行的位置 PD 计划，固定增益、前馈和扭矩边界。控制器必须读取 `robot.commands("motion_id")` 和 `robot.commands("motion_frame")`。后者的数值参数从 0 起，覆盖最长片段。片尾保持最后一个参考帧；不允许 `reset_on_change`、`end_after_steps`。仿真工程不会自动获得此能力。
- 参考时间在过渡中保持目标片段第 0 帧。沿用同一策略、循环状态、观测历史和上一策略动作；输出端从前一目标按剩余步数插值，再经过原有斜率、限位及发送检查。只有按连续策略训练并验证的项目可启用。需要重建历史、重设物理状态或切换推理模型的项目应停机后重选。
- 每个受控关节必须有初始角；位置、倾角和每周期最大目标变化用 rad，关节速度和 IMU 角速度用 rad/s。开始前检查实测姿态、速度与时效；不满足则继续原动作并拒绝。过渡中越界或目标不连续将触发停止。仍需硬件看门狗和现场保护。
- `robot.motion` 绑定配对连接、`device_id`、`project_id`、`build_id`、`run_id`，携带递增 `seq`、最近收到的策略 `frame` 与 `motion_id`。不续租，不覆盖键盘快照。`ok` 只说明已排队；以实际命令的 `telemetry.motion_status` 或运行记录为准。过渡期间 `motion_id` 仍指向此前动作，完成后 `effective_frame` 给出新动作完全生效的策略帧号。停止和断开沿用原有撤权路径。

回归入口：`tests/omo/test_transition.py`、`tests/omo/test_dual_clients.py` 和 BotLab 的 `robot-debug-real-run.spec.ts`。RK3588 的测试使用虚拟传感器与隔离工作进程；Chrome 的界面测试使用模拟板端。
