# 功能设计

这里保存待实施设计，与[已验证知识和当前操作](../README.md)分开。设计中的 API、schema、配置和目录示例只有实施并验证后才能成为现行契约。

| 设计 | 范围 | 状态 |
| --- | --- | --- |
| [4× RTX 4090 服务端开发与部署设计：`sglang-omni` 全双工前端 + `Qwen4-35B-A3B` 异步工具后端](2026-12-28-4090-full-duplex-server-architecture.md) | 面向三节点架构中的节点 3（4× RTX 4090 96 GB，`SM89`）：GPU 0 部署 `sglang-omni`（`MiniCPM-o 4.5` 原生全双工 `/v1/realtime`，含 24 GB 显存/FP16 Speech/滑窗调优与极简委派协议，预留平滑升级 `MiniCPM-o 5.5`）；GPU 1–2（`TP=2`）部署 `SGLang`（`Qwen4-35B-A3B-FP8` + 宿主机 RAM PLE 卸载 + `MambaRadixCache` + `NEXTN` MTP，规避 `SM89` 不支持的 FP8 indexer）；GPU 3 弹性预留；配套轻量鉴权/健康聚合网关 `server-gateway`、降级矩阵与 S0–S5 验收里程碑 | 设计稿；未实施 |
| [本地 `embodied_edge` 改造计划：跨机独立 `vln-runner`（`APXinf` + `LightNav-0.5`）与全双工 Agent 接入](2026-12-27-vln-runner-and-full-duplex-agent-plan.md) | 面向三节点分离部署（机器人本体板 ↔ LAN ↔ 独立 AGX Orin 64GB `vln-runner` ↔ LAN ↔ 4×4090 全双工服务器）：新增独立纯 Rust+CUDA 网络推理服务 `vln-runner`（HTTP 控制面 + 持久 WS 二进制帧流 + `APXinf`/`LightNav-0.5`），机器人板 `navi-core` 主动缩放推帧并承担回声时钟判鲜/断网刹车/避障安全盾；`crates/agent` 保留既有标准路线 (`classic`) 不替换，以独立使能模块并行新增全双工路线 (`full_duplex`: `sglang-omni` + `Qwen4-35B-A3B`，预留 `MiniCPM-o 5.5` 接口)，共享工具/记忆/急停并通过 `run_epoch` 仲裁防冲突 | 设计稿；未实施 |
| [灵犀 X2 建图、自主探索、导航与独立视觉推理架构设计（`navi-core` + `visual-runner` + `yolo-runner`）](2026-12-23-x2-navi-core-and-visual-runners-architecture.md) | 基于实机 `Business` 模式选装导航栈与全纯 Rust 底座（`x2-sdk-server` + 独立只读 `x2-media-server` 替代 `x2_media_bridge.py`），拆分独立 `navi-core`（建图/重定位/封闭空间双前沿自主探索/3D 语义物体建库/导航）、`visual-runner`（迁出双目 TRT 深度与 3D 反投影）与 `yolo-runner`（离线 TRT FP16 或远程异步 VLM 识物），明确 `robot-runtime` 多上游 `motion_owner` 仲裁与 16GB 内存预算 | 设计稿；未实施 |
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
