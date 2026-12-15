# OMO 板卡补充指南

这些 skill 记录板卡特有的接线、环境和排查信息。仅在确认硬件型号后查阅对应指南。安装、升级和网页配对统一按[中文两步指南](../docs/hil-assistant.md)或 [English guide](../docs/hil-assistant.en.md) 操作。需要了解服务与版本管理时，见[安装与回退](../docs/install-release.md)。

| 指南 | 硬件 | 验证范围 |
| --- | --- | --- |
| [hil-rdk-x5](hil-rdk-x5/SKILL.md) | D-Robotics RDK X5（Sunrise OS） | 含旧版模型 Agent 的现场记录，当前 OMO 两步安装尚未在该记录中验证 |

## 新增硬件指南

使用 `skills/hil-<硬件>/SKILL.md`。文件开头的 YAML 中，`name` 与目录同名，`description` 写清硬件和主要差异。用 `metadata.hardware`、`metadata.os` 和 `metadata.tested` 记录型号、操作系统、实测版本及日期。

正文应涵盖以下内容。

1. 用只读命令识别板卡和系统。
2. 说明直连或局域网的组网差异。标明出厂值和示例地址，实际连接使用用户确认的 SSH 目标。
3. 只补充通用指南没有覆盖的板卡差异，区分实测结果和待验证事项。电脑下载依赖，板卡离线安装。
4. 标明各项记录对应的软件版本。旧版部署记录要单列，避免把历史命令当成当前操作步骤。

指南会供助手直接使用。不要收录密码、令牌或密钥，不从仓库外动态加载操作指令。新增和修改都随代码提交审查。
