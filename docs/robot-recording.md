# 板端轨迹录制

在 BotLab「真机调试」连接已配对的 OMO，打开「工具箱 → 数据采集 → 板端轨迹录制」。默认关闭。勾选后随对应任务录制，每次单独保存。在「设备上的录制」查看进度，任务结束后下载 NPZ 或 CSV。录制不改变[真机控制权交接、反馈检查和停止流程](real-ros-port.md)。

## 选择采集方式

| 目的 | 操作 | 一行数据代表什么 |
| --- | --- | --- |
| 分析运行中策略的输入和输出 | 勾选「真机运行与关节标定」，按原流程确认真机运行 | 一次策略请求使用的反馈，配上这次决策第一次成功发布的目标 |
| 分析关节标定响应 | 同一选项，按原流程确认真机标定 | 一次正弦目标计算所用的反馈和第一次成功发布的目标 |
| 检查静态偏置、噪声和反馈时序 | 勾选「手动只读采集」，点击「开始采集」，结束时点击「停止采集」 | 一次可用的观测快照，不含外部控制器的指令 |

只读和动作是两个独立任务。手动只读录制在转入动作时结束。自动预检和动作结束后的自动恢复订阅不录制。只读进程不发布指令。任何模式下，切换项目、断开连接或停止任务后，都应先检查录制状态和原任务的停止结果。

策略记录以**决策**为单位。50 Hz 策略、500 Hz 发送时，每秒通常约 50 行。板端等待首次成功发布的回执，未成功发布的请求、重复发送和退出时的阻尼指令不单列。重发过程中重新计算的限幅变化不在文件中。关节标定按标定目标更新记录，通常接近指令频率。只读录制按项目控制频率轮询最新反馈，最低目标频率为 30 Hz。三个模式都可能重复读取同一传感器样本，均不保存每条 ROS 消息。网页显示帧率和曲线窗口不决定文件行数。

## 读取 NPZ

下例用于检查一段策略录制。按实际下载文件名传给 Python。先检查元数据和步号，分析时再根据具体设备的时钟选择有效的连续区间。

```python
import json
import sys
import numpy as np

with np.load(sys.argv[1], allow_pickle=False) as data:
    meta = json.loads(data["metadata_json"].item())
    print(meta["kind"], meta["status"], meta["dropped"], meta["clock"])
    print(data["joint_names"], data["topic_names"])
    print("反馈形状", data["joint_pos"].shape)
    print("不连续步数", np.count_nonzero(np.diff(data["step"]) != 1))
    if "published_at" in data:
        latency_ms = (data["published_at"] - data["requested_at"]) * 1000
        print("计算请求到首次发布的中位耗时 (ms)", np.median(latency_ms))
    if "raw_action" in data:
        print("动作形状", data["raw_action"].shape)
```

NPZ 的第一个维度是样本。CSV 将数组按名称展开，如 `joint_pos[left_knee_joint]`、`imu_quat[w]`、`raw_action[0]`。CSV 只有表头和逐行数值，完整元数据随 NPZ 提供。

| 字段 | 含义 |
| --- | --- |
| `metadata_json` | JSON 字符串。版本 `schema=omo.recording.v1`，含设备、项目、构建、任务类型、录制状态、采样统计、标定、时钟、单位和配置频率。标定动作的 `excitation` 含关节、幅值、频率和时长 |
| `joint_names`、`topic_names` | 分别对应关节向量和话题时间向量的列顺序。关节按项目标准顺序排列，驱动数组可以另有顺序 |
| `step`、`requested_at` | 从 1 开始的步号和板端单调秒。策略取发起计算时刻，标定取生成目标时刻，只读取采样时刻 |
| `state_stamp`、`topic_stamp`、`topic_received_at`、`topic_sequence` | 关节状态时间、逐话题所选时间、板端单调接收秒、接收序号。未收到的话题留空 |
| `age_ms`、`skew_ms` | 读取时各话题中最大的数据年龄及最新与最早时间之差，单位 ms |
| `joint_pos`、`joint_vel`、`joint_effort` | 关节角度 rad、速度 rad/s、驱动上报的力矩 N·m。力矩来源和精度取决于设备 |
| `imu_valid`、`imu_quat`、`imu_gyro`、`imu_acc`、`projected_gravity` | IMU 有效标记、姿态四元数 wxyz、角速度 rad/s、线加速度 m/s²、由姿态计算的单位重力方向。无 IMU 时标记为假，对应值在 NPZ 中为 NaN，CSV 中为空 |
| `sensor_0` 等 | 项目映射的额外具名传感器。原始名称见元数据的 `sensors` |
| `published_at`、`write_sequence` | 首次成功发布的板端单调秒和发送序号。序号间隔可能包含重发。发布时间只说明发送端成功发布，无法据此确定电机何时执行 |
| `q_des`、`dq_des`、`kp`、`kd`、`tau_ff` | 位置 PD 模式经发送端限幅的目标角度、速度、增益和有效前馈力矩。固定零前馈记 0。驱动实际映射的字段和前馈关节见 `command_fields`、`feedforward_joints` |
| `tau` | 直接力矩模式的目标力矩 N·m |
| `raw_action` | 策略提供单个一维动作向量时保存，最多 4096 维。按策略输出顺序，不能直接套用关节顺序。只读、标定或无此向量的控制器省略此字段 |

**对齐时钟。** `requested_at`、`published_at`、`topic_received_at` 使用同一块板上的单调时钟。元数据 `clock=receipt` 时，`state_stamp` 和 `topic_stamp` 采用接收时间，无法还原独立的硬件采样时刻。`clock=ros` 时使用 ROS 测量时间，不能直接减去单调时间。只读监控遇到未设置的测量时间时可能退回接收时间，请留意网页警告。列表的 `created_at` 是 Unix 秒，仅用于定位文件。

**用于系统辨识。** 先核对 `joint_coordinates` 和 `complete`，后者表示标定是否完整。若为传感器坐标或部分标定，先检查方向、零位和 IMU 修正。用 `status`、`dropped` 和 `step` 检查文件连续性，再用 `topic_sequence`、`topic_stamp` 和 `imu_valid` 判断传感器更新与缺测。同一行包含决策前的反馈和该步目标，运动响应要看之后的反馈。构造相邻步样本时，避免跨越文件边界或丢帧区间。板端轨迹包含控制所用的物理量，项目的观测拼接、历史窗口和归一化仍由训练代码决定。

## 存储和传输

- 板端保存在控制器存储根目录下的 `runs/recordings/`，最多 50 次，开始前需至少 64 MiB 可用空间。没有自动覆盖。删除需确认，整个录制及两种格式一起删除。
- 控制循环只尝试把快照放入 256 帧的队列，写盘在线程中进行。队列满会计入 `dropped`。单次录制的数值暂存上限为 64 MiB，CSV 上限为 128 MiB。达到上限或剩余容量不足时停止追加，结束后尽量导出已有部分。控制权释放与 ROS 端口关闭先于最终打包。
- `recording` 表示正在录制或整理，`ready` 表示导出成功，`partial` 表示有丢帧或超出容量，`error` 表示无有效数据、写入失败或导出中断。仅 `ready` 和 `partial` 可下载。`dropped` 只统计录制器未写入的快照。断电、强制结束进程可能导致整次未完成的录制无法下载。
- 仅已配对页面可使用。活动控制器运行时可查看列表，下载与删除要等控制器停止。录制管理请求不续租，不改变运动授权。

### 管理协议

`status.capabilities.robot_recording = 1` 表示支持录制。为 `robot.observe` 或真机 `start` 添加布尔字段 `record: true` 选择录制。成功启动后只读回执含 `recording_id`，真机回执含 `run.recording_id`。旧客户端省略此字段沿用原流程。

| 操作 | 除请求 id 和 op 以外的参数 | 成功回执 |
| --- | --- | --- |
| `robot.recordings` | 无 | `recordings` 按创建时间倒序，含 ID、项目、构建、类型、状态、帧数、丢帧数、时长、平均频率和文件字节数 |
| `robot.recording.read` | `recording_id`、`format`（`npz` 或 `csv`）、`offset`（从 0 开始的字节偏移） | 原 ID、格式、偏移、总字节数 `size` 和 Base64 编码的 `data`。每块原始数据最多 192 KiB |
| `robot.recording.delete` | `recording_id` | 已删除的 `recording_id`。录制中不可删除 |

文件 ID 由板端产生，接口不接受文件路径。客户端按解码字节数推进偏移，每次核对录制 ID、格式、偏移和总大小，换连接或开始控制后停止下载。
