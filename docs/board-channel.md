# OMO 板端直连协议 v1

日常操作见[板卡连接指南](omo-assistant.md)。通过安装器部署的 OMO 只有一个控制器、一个设备 ID 和一个项目目录。在局域网或 USB 网络上，电脑和手机可以同时直连。两个连接中至少一个要支持双端协议。SSH 隧道只使用主连接，使用隧道时先连接电脑，再让手机直连。第三个连接或两个旧客户端中的后一个会收到 `1008 device busy`。

## 观测与控制

- 新客户端在加密的 HIL v2 `hello` 中发送 `multi_client: 1`。支持双端的板卡在 `status.capabilities` 和 `robot.alive` 回执中返回 `multi_client: 1`，另一端持有控制权时还会返回 `control_busy: true`。每端都有独立的连接、观测流、心跳和模型读取会话，运行期间旁观端的 `status.run` 为空。
- 空闲时任一端均可申请运行。板端在准备项目之前确定启动方，直到停机和恢复流程结束才释放控制权。冲突请求返回 `code: "control_busy"`，不会排队启动。旁观端可以看反馈、下载当前项目模型或关闭自己的观测，无法停止、重置、输入、变更部署或操作另一端的运行。系统软件升级只通过主连接进行。
- 启动方断线时，原有的真机心跳超时和停机保护仍然生效。旁观端无法续期或接管。控制权释放后需重新确认启动。两端都持有板端访问凭据，请只与可信客户端共享。

## 信任边界

- SSH 将本机端口转发至板端回环地址，终端通过内部凭据临时授权指定网页来源。终端退出会撤销相应授权。
- 直连只在活动的私有或链路本地 IPv4 地址上提供 `ws://<板端地址>:50060/device/<设备 ID>`，也可能包括 VPN 和虚拟网卡。网卡变化时自动更新监听。请限制防火墙的访问范围，避免将端口转发至公网。
- 浏览器可能分别要求用户允许网页访问本地网络（直连）和本机回环地址（SSH 隧道）。SSH 对网页来源的授权只在板端生效。
- 私网端口仅接受带有效浏览器来源的设备连接，不接受 HTTP Authorization、SSH 授权、代理注册或明文认证。网页用完整的直连令牌完成下述握手。只在可信且支持本协议的 BotLab 页面输入令牌。旧版网页可能明文发送令牌。
- 直连令牌相当于持久的板端访问权。持有者能部署和运行项目，项目代码与服务以同一系统用户运行。来源字段参与密钥派生，无法单独验证客户端身份。两种连接都保留控制权审批、观测和真机运动确认。切换连接后，上一会话的待确认操作会失效。
- 本协议在 WebSocket 消息层加密和认证 HIL 内容。它没有 WSS 证书验证，也没有前向保密。网络观察者能看到设备路径、来源、帧长度和时序。令牌泄漏后，录制的旧流量也可能被解密。
- 直连令牌保存在 `~/.omo/runtime/direct.token`（文件权限 0600）。首次安装不带 `--token` 时它是默认值 `botworld`，带上 `--token` 则是给定的令牌；更早的安装器写入的是 `omo1.` 加 43 位随机字符，仍然有效。令牌为 1–128 个 ASCII 字母、数字或 `.`、`_`、`+`、`-`，以字母或数字开头。默认值是公开的：同一网络上知道它的人都能连接板卡，板卡所在网络不可信时安装应带 `--token`。升级保留已有令牌，只有 `--token` 给出不同的值时才替换，且需先停止 `omo-hil.target`。在板卡运行 `omo token` 可查看当前令牌，不会启动服务。不要改动 `board.env`。如设备可能已被接管，先隔离并检查板端程序及账户，再带 `--token` 换一个令牌。

## 互操作约定

1. 客户端和板端依次各发送一条 32 字节的二进制随机消息，分别为 C 和 S。每次连接重新生成。板端等待 C 和首条加密消息的时限各为 5 秒。
2. 用 [HKDF-SHA256](https://www.rfc-editor.org/rfc/rfc5869) 派生 64 字节。输入密钥材料为令牌的完整 ASCII 文本（无换行），salt 为 C 与 S 依次拼接。info 为 ASCII 文本 `BotLab OMO direct v1`、设备 ID、网页的 `location.origin`，三段之间各插入一个零字节。前 32 字节用于网页发往板端，后 32 字节用于板端发往网页。
3. 每条后续二进制消息使用 AES-256-GCM，密文后附 16 字节认证标签，无附加认证数据。两个方向各自从 0 计数，以 12 字节大端编码作为 IV。省略线上计数值。消息按顺序处理，每把密钥最多使用 2³² 次。两端采用 [Web Crypto](https://developer.mozilla.org/en-US/docs/Web/API/AesGcmParams) 和 [cryptography](https://cryptography.io/en/latest/hazmat/primitives/aead/)。
4. 网页首先发送加密的 HIL v2 `hello`。板端验证首条消息后才分配连接，随后按现有 `pipe.open` 流程进入 OMO。认证失败、篡改或重放会关闭连接，不回退到明文。断开、撤销或移除网卡后，失效会话不能继续提交命令。

这两个监听上的 WebSocket 由 OMO 自己成帧（`omo.wire.ws`），不经过 `websockets` 库：运行期间服务进程把连接的 socket 交给控制器进程，**密钥和两个方向的计数随 socket 一起交接**，不重新计数，所以同一连接不会重复使用 IV（见[页面链路](page-link.md)）。`websockets` 仍用于独立中继网关。

## 跨仓测试向量

仅用于测试。令牌为 `omo1.` 加 43 个大写 A，设备 ID 为 `board`，来源为 `https://botlab.example`。C 为依次递增的字节 0 至 31，S 为 32 至 63。每次加密相同的四字节明文 `01 02 03 04`。下表将密文连同标签编码为 Base64，实际线上传二进制。

| 序号 | 网页发往板端 | 板端发往网页 |
| --- | --- | --- |
| 0 | `ONTxzDZotwt6Ar6SmO6WXS+Xm6g=` | `ue1DhyQV6xyQa/Jc8Tu8LLLsb/c=` |
| 1 | `TBDEQuXC3IsKjioDuUweJZDDf+A=` | `AjgK+YEKpqf3dNugsKEq17Cci0w=` |

回归测试见 OMO 的 `tests/omo/test_board_channel.py` 和 BotLab 的 `src/platform/boardChannel.test.ts`。

链路交接前后计数连续的向量在 `tests/fixtures/omo-direct-link.json`（与 BotLab 的 `src/domain/hil/golden/omo-direct-link.json` 逐字节相同）：同一配对下，每个方向 5 条记录，第 0–1 条由服务进程收发，第 2–3 条由控制器进程收发，第 4 条回到服务进程。`tests/omo/test_wire_records.py` 与 BotLab 的 `boardChannel.test.ts` 各自回放。
