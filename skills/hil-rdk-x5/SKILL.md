---
name: hil-rdk-x5
description: RDK X5（D-Robotics，Sunrise OS）的直连组网、Python 与 systemd 环境检查，以及旧版模型 Agent 的历史记录
metadata:
  hardware: D-Robotics RDK X5（RDK X5 / RDK X5 Module）
  os: Sunrise OS（Ubuntu 22.04 aarch64 基座）
  tested: 仅旧版 botlab-python 0.3.0（d9b3bc1），2026-10-25 首次部署，10-26 升级，11-05 复验
---

# RDK X5 板卡补充指南

当前 OMO 按[板卡安装与配对指南](../../docs/hil-assistant.md)操作。当前的依赖基线是固定提交的 `botlab-python 0.4.1`（`0249e887`），配对服务 `omo serve` 内置 OMO 自己的 Agent（带 byte pipe 的 `python -I -m omo.hil.agent`；botlab-python 自带的 `botlab-agent` 不带 `--pipe`）。下方现场记录来自旧版模型 Agent，尚未覆盖当前 OMO 在这块板卡上的安装和运行。

## 识别与组网

在已确认的板卡终端查看型号和系统。

```bash
cat /proc/device-tree/model
cat /etc/os-release
uname -m
```

- 直连实测的出厂地址为 `192.168.127.10`，用户名为 `sunrise`。电脑有线接口使用同网段且未占用的地址，例如 `192.168.127.100/24`。修改网络前先确认接口和原配置。
- 接入路由器时使用板卡实际获得的地址。安装前核对用户提供的 SSH 目标和主机指纹。安装器可以使用 SSH 密钥或交互式登录，首次使用应更换出厂密码。

## 安装前检查

旧镜像上曾遇到系统 Python 为 3.10、缺少 venv 支持和离线时钟偏差。在板卡的 SSH 登录账户下检查当前环境。

```bash
python3 -I -c 'import platform, sys, venv; print(platform.machine(), sys.version, platform.libc_ver())'
systemctl --user list-units --no-pager 'omo-hil*' 'botlab-*'
date -u
```

- 当前[安装器](../../scripts/install_board.py)使用板卡的 `python3`。标准 CPython 3.10 满足最低版本要求。若 `import venv` 失败，需为该解释器补齐 venv 支持。安装器会从电脑传入 pip wheel，板卡无需预装 pip。
- 若用户级 systemd 不可用，先核对该账户的登录环境。发现旧服务时，先查明用途、数据目录和迁移安排，见[升级与回退](../../docs/install-release.md#升级与回退)。
- 若日期明显偏离实际时间，请先与板卡管理员核对时钟设置，避免混淆日志时间。

## 历史实测环境

2026 年 10 月至 11 月的测试使用 [旧模型 Agent](../../docs/archive/model-service.md)，版本为 `botlab-python 0.3.0`（`d9b3bc1`）。当时以独立 CPython 3.12、`[target]` 依赖、websockets 17.3 和 ONNX Runtime 运行推理。虚拟环境与离线包分别在 `~/botlab-venv` 和 `~/botlab-pkgs`。网关和 Agent 分开运行，日志为 `~/botlab-gateway.log`、`~/botlab-agent.log`，重启后不会自动恢复。

这些路径仅用于辨认旧安装。当前 OMO 由 `omo-hil.target` 管理配对服务，执行两步指南的第 2 步即可按需启动并授权网页。
