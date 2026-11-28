# Q1 开发入口

[控制台操作](operations.md) · [SDK与底层契约](sdk-and-lowlevel-integration.md) · [已验证基线](verified-baseline.md)

SDK适配属于`crates/robot-runtime/src/adapters/q1/`；通用调度和页面服务属于`control-core`；ONNX推理属于独立`policy-runner`。不再创建顶层`q1/`代码目录或每模型服务进程。
