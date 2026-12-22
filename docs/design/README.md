# 功能设计

这里保存待实施设计，与[已验证知识和当前操作](../README.md)分开。设计中的 API、schema、配置和目录示例只有实施并验证后才能成为现行契约。

| 设计 | 范围 | 状态 |
| --- | --- | --- |
| [Agent 具体实现、控制台测试台与 X2 视觉-IK 抓取 Skill 设计（HTML）](2026-12-18-system2-implementation-and-ik-skill.html) | Rust crate `crates/agent` 完整目录与异步代码、参考 `unitree_robotskills` 的 `skills/` 规范、`x2-ik-manipulation`（视觉 3D 定位 → 14-DOF IK → `control-core` 执行）以及 Console 控制台下方对话/语音与工具/手部/移动动作可视化测试台设计 | 详细实现设计稿；未实施 |
| [灵犀 X2 商超导购第一阶段：高级控制、全传感接入与控制台集成](2026-12-17-lingxi-x2-highlevel-retail-phase1.md) | 灵犀 X2 `Business` 模式高级接口（平地移动、上肢与 OmniPicker 夹爪、一键停止恢复站立）、5×RGB/Depth/LiDAR 全传感接入、`control-core` → `policy-runner`（`x2-passthrough` 直通模式，无 ONNX）→ `robot-runtime` 三进程链路与控制台集成 | 设计稿；未实施 |
| [Agent System 2 层架构设计（HTML）](2026-12-15-system2-agent-architecture.html) | 事件驱动异步 Agent Loop、Flash 快模型、Task Judger 与双队列、分层记忆与 SLAM 上下文、声明式 Skills SOP 及 `post-bemimic`（灵犀 X2）能力驱动 HTTP 接口 | 设计稿；未实施 |
| [Policy-Runner 多模型与多算法适配架构升级](2026-12-05-policy-runner-model-adapter-architecture.md) | 终端推理后端升级、统一算法适配层（BFM/SuperMimic/MorphMimic）、可复用 I/O 积木与配置驱动装配 | Phase 1-3 及 BFM/SuperMimic/MorphMimic 软件适配与单测已落地；真机模型包 golden、终端板基准与真机动作待验收 |
| [浏览器命令与机器人自主执行](browser-independent-control.md) | 移除浏览器独占操作权、心跳与生命周期停止 | 已部署，未使能推理与页面检查通过；真实动作待验收 |
| [BlinkMorph 7000 与连续站立控制](blinkmorph-7000-controller.md) | 新权重、半蹲起身、最终站姿和运行中切换参考 | 已实现并正常部署；未使能推理验证通过，真实动作待验收 |
| [BlinkMorph 双模型与控制台双模式](2026-11-15-blinkmorph-dual-model.md) | 模型拆分、页面流程、模式切换、服务装配与验收 | 设计稿；最小架构实现已接入，待现场验收 |
| [动作模型及配置说明](blinkmorph-motion-model.md) | 指定动作、跳舞、训练起身和站立参考 | 设计稿；已有本地独立图及兼容装配 |
| [PICO 模型及配置说明](blinkmorph-pico-model.md) | 五点 H1 人体跟随和遥操输入 | 设计稿；已有本地独立图及数值回归 |
| [PICO 遥操采集会话](blinkmorph-teleop-dataset.md) | PC 原始动捕、模型输入输出、SDK 目标、反馈和事件关联 | 设计稿；最小架构实现已接入，待现场验收 |

最小架构实现及与设计稿的差异见[双模型本地生成与装配](../deployment/blinkmorph-split.md)；本表保留原设计范围，不代表全部验收完成。
