# 实际服务与代码职责

| 服务 | 当前职责 | 代码 |
| --- | --- | --- |
| control-core | 统一HTTP页面、操作会话、请求去重/代际、后端状态与遥测聚合；不加载ONNX、不直接发布HAL | `crates/control-core` |
| policy-runner | 独立服务加载兼容模型包、构造观测/目标、ONNX推理、动作任务、原始action历史与推理日志 | `crates/policy-runner` |
| robot-runtime | Q1 SDK读写、唯一publisher、最终目标/PD处理、停止；Bumi SDK反馈与发送阻断 | `crates/robot-runtime/src/adapters/{q1,bumi}` |
| console-web | 统一静态页面，由本体上的control-core提供（Q1、Bumi）；浏览器可在PC打开 | `console-web` |
| mocap-service | mini-kyoka侧PICO原生采集、解析、标定草稿、预览与录制 | `crates/mocap-service` |

本体运行三个普通进程：`q1-sdk-server`、`policy-runner`和`control-core`，由项目内`processes.py`按SDK→策略→控制台顺序启动，逆序停止；PID、启动时间、程序路径共同识别进程，避免误杀复用PID。无systemd依赖，无开机自启或崩溃自动重启。同一兼容模型契约更换模型目录和配置，不创建模型专属进程。ONNX Runtime仅由policy-runner映射。

control-core与policy-runner经本机Unix socket通信；policy-runner与runtime经127.0.0.1:9733的认证v3通道通信。root部署记录、模型/配置摘要和本地SDK配置决定能力；网页标签或草稿不能授予SDK权限。

当前模型为`q1-blinkmorph-6000-16b375b0e98f3f80`。source manifest为`16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156`，ONNX为`d756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65`。旧5000是保留资源，不是当前加载模型。

SDK执行代际由robot-runtime在PrepareNext中原子分配，策略进程使用返回绑定；操作请求generation独立。详见[执行代际与共享设备](execution-epochs.md)。

当前SDK下发语义：robot-runtime持续采集反馈、校验许可与目标期限，但只对新policy目标序号下发一次。不因为SDK轮询再次发送同一绑定/序号。策略停更到期仍走停止；不延长旧目标。起身和站立保持均由训练policy产生新目标。

Bumi 的 `bumi-reference-v1` 接入同一个 `policy-runner`，通过私有 Unix socket 从 `bumi-sdk-server` 读取21关节反馈。Q1 与 Bumi 使用同一个 `ControlService`、`RemotePolicyBackend`、HTTP 命令及请求去重/代际；公共 DTO 位于 `edge-core/src/controller.rs`。`/v1/control/*` 与既有 `/v1/blinkmorph/*` 为同一处理器的兼容入口。Bumi 专有 HTTP 模块只提供遥测。

统一 Controller 读取后端模型、模式、动作和不可变配置目录；Prepare/SelectMotion/SwitchMode/Cancel 复用现有链路，Preview 推进不请求硬件权限的软件任务。Bumi 的参考适配负责570维特征与参考进度，SDK发布由runtime阻断。当前 motion 可预览，H1 明确因缺少兼容模型不可用。未使能不应隐藏软件任务能力；也不能把预览目标或参考完成称为机械动作。部署与验证见[Bumi操作](../bumi/operations.md)和[统一业务验收](../bumi/2026-11-21-unified-business.md)。
