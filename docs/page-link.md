# 页面链路与控制器进程

本文说明配对服务如何把网页的连接交给控制器进程，以及为什么这样分。安装与日常操作见[使用帮助](omo-assistant.md)，协议字段见[网页 HIL](hil.md)。

## 问题

网页 HIL 的一拍是：网页发状态，板端算出指令，网页推进物理。此前指令和数据都要经过服务进程中转：WebSocket 在服务进程里读出、解码、校验，再经本机 socketpair（无 ROS）或七个 ROS 话题（有 ROS）交给控制器进程；控制器算完再原路回来。真机上这一来一回约占 1.4 ms，而且随每拍重复。

## 现在的分工

- **服务进程**（`omo serve --device`）只管设备：配对、部署、版本、启停、升级、运行记录。没有运行时，它也读网页：收到描述和状态，才能回答 `status`、判断场景是否就绪。
- **控制器进程**（`omo wire host`）在运行期间直接读写网页的连接：读 WebSocket 帧、解密、解 OMOB、校验、计算、编 OMOB、加密、写回。每拍不经过任何进程边界。
- 两个进程之间只有一条私有的 socketpair，上面走的是管理帧和交接记录，没有每拍数据。

板卡有没有 ROS 都一样：配对服务的 HIL 控制器不再使用 ROS 话题，也不再需要自己的 ROS 节点。服务进程仍保留 ROS 上下文，供真机阻尼、启停命令和检查使用。

## 一次交接

1. **`start`**。服务进程在管理线程里把页面链路交给控制器：处理线程在下一次读之前停下，在**帧边界**把 socket 交出，连同还没成帧的字节。
2. **交接记录**（第一个包）带着：记录层的两把密钥和两个方向的计数、页面链路的连接号、仿真端点的状态（描述、最近状态、代次偏移、会话与闸门的记录）、OMOB 解码器为这一代保留的传感器样本。控制器进程据此原地接上，网页察觉不到任何变化。
3. **运行中**。网页发来的管理请求由控制器转给服务进程（`MANAGE_REQUEST` 原样编码转发），服务进程的回答和事件反向转回网页。`status` 与 `reset` 由控制器进程里的仿真端点回答：端点的状态在它那里。
4. **运行结束**。控制器把计数和端点状态交回（最后一个包），服务进程恢复读 socket，`Keeper` 继续。网页仍然察觉不到。

`Keeper` 从头到尾只看到一个连接：`WireBus` 的流对象不变，只是流读的对象在「网页的记录」与「控制器的中继」之间切换。

## 实时模式

页面与项目协商为 `realtime` 时，页面按墙钟连续发状态，不再每拍等指令。控制器进程的 `DirectBus.spin` 先把已经到达的数据排空：服务通道的包、网页 socket 的字节、成帧缓冲、总线的待处理帧。每份状态只读固定头（`PendingState`）并核对头部与字符串引用；中间状态只保留最新一份，随它那一刻的传感器样本（写时复制）保存，不解码整帧。排空有上限，网页持续发送时也会返回，且优先服务通道，管理包、回执和普通消息不会被饿死。

排空结束后才交付最新状态：控制器只在下一个控制周期网格点取状态，内容校验（非有限值、维度、输入有效性等）也在交付时完成，出错则停止运行而不产生指令；交付时按网格差计数跳过的周期（`skipped`）。页面未要求 `realtime` 时仍按 lockstep 逐拍读取，`spin` 行为和 `RESET` 消息字节不变。

交接时端点连同实时时钟、元数据、网格原点、已发序号、已应用序号和跳拍数等一起交回。`PendingState` 不进入 pickle：交回前解码为状态，解不开就丢弃。服务侧恢复后可以继续按实时方式读取页面状态，下一次启动也能直接从交回的状态接上；交接前服务侧的端点同样能处理实时网页。暂停和心跳不要求指令应答，恢复后继续运行。

## 计数与安全

记录层（[直连协议](board-channel.md)）的 IV 是每个方向从 0 起的计数。交接时**密钥和计数随 socket 一起走**，不重新开始，所以同一连接、同一方向不会重复使用 IV，网页解密时计数连续。两端用同一份 golden 回放证明这一点：网页 `src/platform/hil/golden/omo-direct-link.json` 与 OMO `tests/fixtures/omo-direct-link.json` 逐字节相同，由 `tests/omo/test_wire_records.py` 与 BotLab 的 `boardChannel.test.ts` 各自回放。

密钥经子进程继承的 socketpair 传递，不出现在命令行、环境变量或日志里。

## 控制器进程异常退出

- **交接前**退出（进程刚起就被停止、启动失败）：什么都没变，服务进程按自己的计数继续读网页。
- **交接后**没有交回就退出（被 SIGKILL、段错误）：计数只有它知道，无法安全续读。服务进程关闭页面链路，而不是猜一个计数去解密。网页重连后从 `status` 读到这次运行的记录。
- 正常停止、完成、超时与 Ctrl-C/SIGTERM 都走交回路径，链路不断。

## 能力协商

`status.capabilities.direct_link = {"version": 1}`。网页要求它：没有声明的 OMO 不能从网页部署或启动，但保留在设备面板里，可以经同一条连接升级。没有旧的每拍中转路径。

## 代码

| 位置 | 内容 |
| --- | --- |
| [`omo/wire/ws.py`](../src/omo/wire/ws.py) | OMO 自己的 WebSocket 成帧（RFC 6455 子集）：握手、二进制/文本帧、ping/pong、关闭握手，`detach`/`attached` 交接 socket |
| [`omo/wire/records.py`](../src/omo/wire/records.py) | AES-256-GCM 记录层，`handover()` 导出密钥与计数 |
| [`omo/wire/page.py`](../src/omo/wire/page.py) | `PageLink`：总线眼里的页面连接字节流 |
| [`omo/local.py`](../src/omo/local.py) | `PageStream`、`Relay`、`LocalSimulation`（服务侧）与 `DirectBus`、`DirectSimulation`、`run_direct`（控制器侧），私有通道的包格式见模块文档 |
| [`omo/board_channel.py`](../src/omo/board_channel.py) | 私网监听与配对；记录层改为继承 `omo.wire.records.Records` |

`RosSimulation`（`omo/ros/managed.py`）与 `omo ros host --managed` 保留为 ROS 话题上的通用仿真节点实现，但配对服务不再选用它们。
