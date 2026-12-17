# 高擎 Pi Plus 五参数 ROS 1 驱动

独立 catkin 包，适用于这块 Pi Plus 的 22 电机配置和 ROS Noetic。硬件节点 `/hightorque/five_param/driver` 动态链接 `~/sim2real/install/lib/liblivelybot_serial.so`，直接调用原厂 C++ SDK。无需启动原厂运动主控，也不依赖 OMO。

**同一时间只能有一个进程控制电机总线。** 安装包不会自动启动。原厂主控运行时保留原状。启动硬件节点会让 SDK 打开串口、初始化通信板、配置电机超时及查询状态。原厂析构流程还包含停机和电机复位。切换控制器、停止或超时可能使机器人失去支撑。

## 接口

| 端点 | 类型 | 用法 |
| --- | --- | --- |
| `/hightorque/five_param/command` | `hightorque_five_param/JointCommand` | 订阅绝对目标，每条消息一帧 |
| `/livelybot_real_real/<电机标签>_controller/state` | `livelybot_serial/MotorState` | 原厂 SDK 发布 22 路反馈，含 `pos`、`vel`、`tau` |

IMU 继续使用独立的 `/yesense_imu_node` 和 `/imu/data`。驱动只处理电机。

每帧的 `name` 使用原厂**电机标签**，顺序任意，五列数值必须逐项对应。详见 [JointCommand.msg](msg/JointCommand.msg) 和 [端口与 ID 表](src/driver.hpp)。例如 `L_hip_yaw` 按原厂映射对应模型的 `l_hip_pitch_joint`。方向、零位和模型关节重排由上游转换一次。驱动接收电机坐标，原厂 SDK 负责单位编码和电机型号相关修正。

| 字段 | 含义 | 本驱动的输入校验范围 |
| --- | --- | --- |
| `position` | 目标位置，rad | ±6.284 |
| `velocity` | 目标速度，rad/s | ±50 |
| `effort` | 前馈力矩，N·m | ±20 |
| `kp` | 位置增益，N·m/rad | 0 至 100 |
| `kd` | 速度增益，N·m/(rad/s) | 0 至 10 |

这些范围只用于拦截异常输入。前馈力矩上限约束不了加入位置和速度误差项后的总力矩。单机行程、增益、输出力矩和变化率仍需按实际关节限制。上游不要把 PD 力矩再次加入 `effort`。

- 默认 `include_head:=false` 接收 12 条腿部和 8 条手臂目标。每帧将 `Head_Yaw`、`Head_Pitch` 的五个参数全部置零，头部没有位置保持力。设为 `true` 时每帧必须齐全提供 22 路。两种模式都需要 22 路有效反馈。
- 每次发送都要使用同一时钟域下最新、严格递增的 `header.stamp`。建议同板发送，仅保留一个命令发布者。接收队列深度为 1。原生周期重发由上游完成，驱动不缓存重放上次目标。
- 整帧通过校验后，每轴调用 `motor::pos_vel_tqe_kp_kd2(q, dq, tau_ff, kp, kd)`，然后调用一次 `robot::motor_send_2()`。5 个串口分别传输，不能保证电机物理同步。
- 驱动无需使能服务。空闲时仅轮询状态，反馈正常后直接执行第一帧有效新指令。任何可向该话题发布有效消息的进程都可能驱动电机。请保持本机 ROS 环境隔离，确保指令发布者唯一。
- 指令流中出现缺项、重复、未知名称、非有限值、超范围、旧帧、反馈丢失、SDK 限位或命令超时，驱动调用 `robot::set_stop()`，停止后只轮询状态。下次执行需要反馈恢复正常，指令时间戳晚于启动或最近一次停止，且整帧有效。不会重放上次目标。正在发送时退出也请求停机。
- 默认命令及反馈超时各 100 ms。单调时钟每 5 ms 检查一次，命令有效期扣除传输延迟。默认向 SDK 请求 150 ms 电机超时，仅覆盖新节点命名空间里的参数。板端固件的实际停机效果和串口断连行为尚未做真机验证。软件看门狗无法保证进程崩溃或串口阻塞时停机。

## 开发模式常驻

[development.launch](launch/development.launch) 使用本机 ROS Master、原厂电源节点、Yesense IMU（/dev/ttyS7，460800）和独立五参数节点。开发模式不启动原厂运动主控。用户级服务 [ht-pi-plus-dev.service](systemd/ht-pi-plus-dev.service) 与 OMO、BotLab 以及 SSH 会话独立。服务仅手动启动，不更改原厂开机入口。重启板卡后，原厂桌面自启动照常生效。禁止两个启动器同时运行。

在可靠支撑机身、无人接触、无控制程序发指令时切换。先在原厂启动终端用 Ctrl+C 退出整套 roslaunch，等待 Master 和电机串口释放。单独关闭原厂运动节点会触发自动重启。旧项目的临时交接模式必须先完整退出，不能与本版本混用。

已安装服务的板子使用以下命令启动或查看状态。启动脚本在本机 11311 端口或串口被占用时退出。

```bash
systemctl --user start ht-pi-plus-dev.service
systemctl --user status ht-pi-plus-dev.service
journalctl --user -u ht-pi-plus-dev.service -n 40
```

停止策略、确认机身支撑和现场状态后，使用 `systemctl --user stop ht-pi-plus-dev.service` 结束开发模式。服务不会自动恢复原厂主控。确认进程和串口均已释放后，可在机器人桌面执行 `~/sim2real/sim2real_pi_plus_rknn.sh` 恢复原厂。若要复用已有的独立 Master 和 IMU，可仅启动 [hardware.launch](launch/hardware.launch)，不要再同时启动开发服务。

## OMO 对接

[sim2real.yaml](examples/config/sim2real.yaml) 示例把 22 路状态和 1 路 IMU 对接到 BotLab。20 轴目标共用一条五参数消息。示例采用 50 Hz 控制、200 Hz 命令周期，未测真机时延。OMO 的 ROS 1 环境需加载消息工作区 `~/hightorque_five_param_ws/install/setup.bash`，并连接同一 ROS Master。单独加载原厂工作区无法发现本包定义的 JointCommand。

```yaml
lifecycle:
  on_start: []
  on_stop: []
```

常驻模式不调用启停脚本或 ROS 使能服务。支持空停止列表的 OMO 在结束时撤销发布者。驱动在最后一帧到期后向 SDK 请求停机，继续采集反馈。没有退出阻尼，不能据此确认物理停机。若 OMO 仍强制要求独立停机回执，预检将阻止输出。示例仅供离线核对映射，单机标定和限位需实测。

## 构建与隔离测试

将此包放入工作区的 `src/hightorque_five_param`。默认 SDK 前缀为 `$HOME/sim2real/install`。开发测试可使用以下命令，不启动硬件驱动。每次 rostest 使用独立 Master，请勿使用 `--reuse-master`。

```bash
source /opt/ros/noetic/setup.bash
source ~/sim2real/install/setup.bash
cd ~/hightorque_five_param_ws
catkin_make -j2 -l2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON install
catkin_make -j2 -l2 tests
source devel/setup.bash
export ROS_HOSTNAME=127.0.0.1 ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:19842
rostest hightorque_five_param driver.test
rostest hightorque_five_param driver.test include_head:=true
rostest hightorque_five_param sdk.test
~/.omo/runtime/current/bin/python -B -m unittest discover -s src/hightorque_five_param/examples
```

前两项验证 ROS 整帧路由、超时、非法输入与新帧恢复。SDK 测试只构造原厂 `motor` 和内存缓冲区，逐个核对五字段编码和 22 路反馈回调，不创建 `robot` 或串口对象。模拟反馈重映射到测试命名空间。最后一项在 OMO 内离线验证坐标转换和序列化前的命令布局。

## 安装常驻服务

在独立且干净的 catkin 工作区完成上面的构建和测试后，以下命令只安装服务定义。若板上还留有老版交接脚本，应保留旧工作区备份，使用新的安装目录。

```bash
mkdir -p ~/.config/systemd/user
install -m 0644 ~/hightorque_five_param_ws/install/share/hightorque_five_param/systemd/ht-pi-plus-dev.service ~/.config/systemd/user/
systemctl --user daemon-reload
```
