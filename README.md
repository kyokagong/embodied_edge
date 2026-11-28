# embodied_edge

以 Rust 为主的多本体控制平台。源码按功能模块组织：

- `crates/control-core`：控制 API、操作权和编排。
- `crates/policy-runner`：模型包、推理与策略调度。
- `crates/robot-runtime`：本体执行与保护，Q1 SDK 位于 `src/adapters/q1`。
- `crates/edge-core`：共享契约；`crates/edge-deploy`：离线配置工具。
- `console-web`：统一前端；`resources`、`config`：本体资源与装配配置。
- `toolchains/q1`：本地交叉环境；`artifacts/q1`：发布包、报告和日志。顶层旧 `q1` 已移除。
- `crates/q1-legacy`、`legacy/q1-python`：历史入口与对照实现。
- `crates/mocap-service`：Rust PICO 原生采集及独立接收、录制、检查与回放；PC 只读预览使用 `mocap-console`。

[开发指南与约束](AGENTS.md) · [已验证知识索引](docs/README.md) · [构建与部署](docs/deployment/build-and-deploy.md) · [实际服务职责](docs/architecture/services.md)

[Q1 控制台操作](docs/q1/operations.md) · [SDK与底层接线](docs/q1/sdk-and-lowlevel-integration.md) · [上一版已验证基线](docs/q1/verified-baseline.md) · [PICO PC接线](docs/teleoperation/pico-pc.md)

在根目录运行 `cargo test --workspace --locked`。策略测试需实际模型包及 ONNX Runtime，ROS/ARM64 构建需对应环境；详见使用说明。
