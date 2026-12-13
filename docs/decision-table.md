# 选型决策表（需求 → 组件）

写 `controller.py` 前对着这张表选组件。第一列覆盖实践中绝大多数需求；
不在表里的需求先看「判断法」，再考虑逃生口。

## 分支与逻辑

| 需求 | 用什么 | 不要用 |
|------|--------|--------|
| 每帧按条件二选一（便宜分支） | `where(cond, a, b)` | — |
| 每拍只推理选中的技能 | `policy_bank(mode, ...)`，可用 `enabled=` 暂停该节点推理 | `where`（两边都执行） |
| 多机器人共用一次比赛决策 | 共用一个 `compute` 节点的输出 | 在每个球员分支重复构造决策节点 |
| 按键触发技能切换 | `commands(mappings=...)` + `state_machine` | Python `if`（构图期只跑一次） |
| 翻倒/姿态自动恢复 | `state_machine` 的 `when` 转移 | — |
| 定时返回（N 步后切状态） | `after_steps=N` 转移 | `frame.index` 手算（可行但脆） |
| 周期性动作（步态相位） | `phase_clock(machine.steps, period_steps=)` | — |
| 多个布尔条件的组合 | `&`/`\|`/`~` 或 `all_of`/`any_of` | — |
| 阈值分类为整数 | 比较 + `rule_index` | — |

## 观测

| 需求 | 用什么 |
|------|--------|
| 标准姿态观测（ang vel + gravity + dof pos/vel + last action + command） | 各观测信号 + `concat`，顺序照抄训练侧 |
| 堆叠历史帧（frame stack） | `history(src, n, layout=)`——layout 必须匹配训练惯例 |
| 减去默认关节位姿 | `robot.joint_position(default=robot.default_angles)`（**不会自动减**） |
| 观测缩放（训练时乘了系数） | `scale=` 参数原样写 |
| 深度图入观测 | `sensor.depth_frame()` + `delay(..., age=frame.age_steps)` + `resize` |
| 控制图读取场景刚体位置 | 直接使用 `robot.body_position("ball")`，无需附加清单 |
| 逐拍处理组合按键和手柄输入 | `user_input(keys)` 接入 [`compute`](./component-reference.md#自定义计算节点)，用 `UserInput(values["controls"], keys)` 读取 |
| 网页 HIL 动态调参 | `project(parameters=...)` 声明，控制拍内读取 `sim.parameters.get(name)` 或接入指令轴 |
| 自定义 Python 控制器需要额外字段 | 构造时 `robot.bind_observations(ball_pos=robot.body_position("ball"))`，每拍读 `observation["ball_pos"]` |
| 读平台没有命名的状态 | `robot.mujoco("site.xpos", 3, target="tool")` |
| 外部观察者需要场景真值 | `declare_observation(observation_profile(bodies=["ball"]))` 供特权控制会话读取 |
| 指令向量宽度不齐 | `concat` 补 `constant(0, size=k)`（microduck：3 速度 + 10 零） |

## 策略与输出

| 需求 | 用什么 |
|------|--------|
| 单策略 | `actor(obs).action()` → `PolicyController(robot, target=)` |
| 多策略、同一观测 | `policy_bank(inputs={key: obs})` 低层写法 |
| 多策略、观测不同 | `policy_bank(sources=..., fields=...)` 高层写法 |
| encoder→actor 流水线 | policy 的 `pipeline=[{...}, ...]` |
| MJCF 自带 position actuator | `PolicyController(robot, control=目标)`（PD 在 MJCF 里） |
| 平台 PD（preset kp/kd） | `PolicyController(robot, target=目标)` |
| 速度/力矩控制 | `robot.velocity_pd` / `robot.effort_control` + `control=` |
| 静止/调试工程 | `PositionController` |
| 网页仿真与 HIL 共用场景计分、射门辅助 | [浏览器场景回调](./project-setup.md#浏览器场景回调)，控制图独立运行 |
| 多名球员共用球场、独立输出动作 | [多机器人控制图](./project-setup.md#多机器人控制图)，每台机器人一个控制器，场景事件用 `sim.emit_scene(event)` |

## 判断法：这行代码该落在哪一层

对每一行 Python 问一个问题——**「它的结果每帧都变，还是整个运行期定一次？」**

- **定一次** → 普通 Python 随便写（`for` 生成 7 个 Model、字典推导转移表、numpy 算增益），
  只要末端落在 Signal 表达式上。
- **每帧变且是数据变换** → 上表选节点。
- **每帧变且是分支/循环** → 控制流组件（state_machine / mode_select / where / phase_clock）。
- **需要逐拍 Python 运算并部署到网页 HIL** → 用 `compute` 声明输入和输出，保留控制图与模型调度。
  它需要 Python 运行时，不能导出为纯静态控制计划。
- **要自行接管整个控制步** → 自定义控制器，适用于编辑器或本地运行。OMO 不支持以下两种回调。

## 逃生口与限制（CLI 语境）

| 逃生口 | 能力 | `botlab run` | `botlab run --native` | `botlab build` |
|--------|------|--------------|----------------------|----------------|
| `Signal.action(modify=fn)` | 每帧一个任意 Python 回调（fn 可 async） | ✅ 浏览器内 Pyodide 运行 | ✅ 本地 CPython 运行 | ✅ 项目包照常产出、导入编辑器运行；出不了 `release.zip`，`--site` 拒绝并提示 |
| 自定义 `Controller.step()` | 整控制器走 Python | ✅ 同上（Pyodide 形态） | ✅ 同上 | ✅ 同上 |

两种逃生口都**没有 compiledController**。发布不依赖编译：`modify=fn` 和自定义 `Controller`
的工程照样产出 `project.botlab.zip` 项目包（与编辑器「保存项目」「发布」同形，编辑器
「导入工作区」读的就是它）。项目包本来就只有源码与资产、不带编译计划；`compiled.json`
只进站点自己的 `release.zip`（项目包 + 根级 `compiled.json`），embed 运行时和静态站点读的
是它——没有计划的工程拼不出它，`--site` 明确拒绝。两者都只能在编辑器或原生运行里
跑：浏览器内 Pyodide 加载 Python stdlib（首次多几秒、内存多几十 MB），每控制步一次回调
边界；或本地原生运行。
发布给大众的 demo 优先降级成图节点；逃生口留给开发期和确实无法声明式表达的逻辑。

优先级永远是：**能用图节点就不用逃生口**。

## 常见错误模式（写之前看一眼）

- 一个 plan 写了两个 `Signal.action()` → 报错；只留一个
- `signal[0]`（单下标）→ 报错；用 `signal.at(0)` 返回标量 Signal
- `history` 不写 `layout` → 报错；训练用 IsaacGym 写 `by-frame`，IsaacLab 写 `by-term`
- `where` 两边宽度不同 → 编译期报错；先 `constant` 补齐
- 参数没写 `range` 却用 `bindings` → 启动报错；交互轴必须有 `range`
- `mode_select` 分支宽度不一 → 编译期报错
- 模型输出直接当 motor 目标（忘记 `motor_order` 重排和 `action_scale` 仿射）→ 不报错但
  行为诡异；输出段必须 `default_angles + action_scale * action[motor_order]`
