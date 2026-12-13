# 功能设计

这里保存待实施设计，与[已验证知识和当前操作](../README.md)分开。设计中的 API、schema、配置和目录示例只有实施并验证后才能成为现行契约。

| 设计 | 范围 | 状态 |
| --- | --- | --- |
| [Policy-Runner 多模型与多算法适配架构升级](2026-12-05-policy-runner-model-adapter-architecture.md) | 终端推理后端升级、统一算法适配层（BFM/SuperMimic/MorphMimic）、可复用 I/O 积木与配置驱动装配 | Phase 1-3 及 BFM/SuperMimic/MorphMimic 软件适配与单测已落地；真机模型包 golden、终端板基准与真机动作待验收 |
| [浏览器命令与机器人自主执行](browser-independent-control.md) | 移除浏览器独占操作权、心跳与生命周期停止 | 已部署，未使能推理与页面检查通过；真实动作待验收 |
| [BlinkMorph 7000 与连续站立控制](blinkmorph-7000-controller.md) | 新权重、半蹲起身、最终站姿和运行中切换参考 | 已实现并正常部署；未使能推理验证通过，真实动作待验收 |
| [BlinkMorph 双模型与控制台双模式](2026-11-15-blinkmorph-dual-model.md) | 模型拆分、页面流程、模式切换、服务装配与验收 | 设计稿；最小架构实现已接入，待现场验收 |
| [动作模型及配置说明](blinkmorph-motion-model.md) | 指定动作、跳舞、训练起身和站立参考 | 设计稿；已有本地独立图及兼容装配 |
| [PICO 模型及配置说明](blinkmorph-pico-model.md) | 五点 H1 人体跟随和遥操输入 | 设计稿；已有本地独立图及数值回归 |
| [PICO 遥操采集会话](blinkmorph-teleop-dataset.md) | PC 原始动捕、模型输入输出、SDK 目标、反馈和事件关联 | 设计稿；最小架构实现已接入，待现场验收 |

最小架构实现及与设计稿的差异见[双模型本地生成与装配](../deployment/blinkmorph-split.md)；本表保留原设计范围，不代表全部验收完成。
