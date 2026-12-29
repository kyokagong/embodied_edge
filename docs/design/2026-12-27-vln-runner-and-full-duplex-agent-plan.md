# 本地 `embodied_edge` 改造计划：跨机独立 `vln-runner`（`APXinf` + `LightNav-0.5`）与全双工 Agent 接入

> **状态**：设计稿 / 改造计划；未实施（文档中的 crate 结构、网络协议、IPC/HTTP schema、配置项与指标目标仅在实施并完成对应回归与真机验收后成为现行契约）
> **三节点物理部署拓扑（关键前提：计算分离、网络解耦）**：
> - **节点 1 — 机器人本体计算板**（如灵犀 X2 PC2 Jetson Orin NX 16GB 或 Q1 本体板）：运行既有 `embodied_edge` 本体全栈（`robot-runtime` / `x2-media-server` / `policy-runner` / `navi-core` / `visual-runner` / `yolo-runner` / `control-core` / `console-web` / `agent`）。**不部署 `vln-runner`**，保护本体板有限的 16GB 内存与 CPU 散热预算；
> - **节点 2 — 独立边缘算力机（本机 Jetson AGX Orin 64GB）**：**独立部署 `vln-runner`**（基于 `/home/kyoka/code/APXinf-robo/apxinf` 纯 Rust + CUDA 运行 `LightNav-0.5`，零 Python / vLLM 依赖），通过**局域网网络接口（HTTP 控制面 + 持久 WebSocket 二进制帧推理通道）**为机器人板上的 `navi-core` 提供流式 SE(2) 航点推理；
> - **节点 3 — 远端 4× RTX 4090 服务器（路线 A，接口已定）**：GPU 0 运行 `sglang-omni`（`MiniCPM-o 4.5` 原生全双工前端，`ws://<4090-server>:8000/v1/realtime`，预留平滑替换 `MiniCPM-o 5.5` 接口）；GPU 1–2（`TP=2`）运行 `SGLang`（`Qwen4-35B-A3B` FP8 + NEXTN MTP + `--ple-offload-embedding`，HTTP/SSE `/v1/chat/completions` 异步强工具调用后端）。
> **关联文档**：[实际服务职责与接口](../architecture/services.md) · [灵犀 X2 `navi-core` 与独立视觉推理架构](2026-12-23-x2-navi-core-and-visual-runners-architecture.md) · [控制台遥测规范](../console/telemetry.md) · [构建与部署](../deployment/build-and-deploy.md)

---

## 1. 改造目标与不可逾越的架构边界

本次改造聚焦于 `embodied_edge` 体系内的**机器人板侧**与**独立 `vln-runner` 算力节点侧**，解决两件事：
1. **构建可独立跨机部署的 `vln-runner` 网络推理服务**：基于 `APXinf`（纯 Rust + CUDA）在 AGX Orin 64GB 上运行 `LightNav-0.5`，对外提供标准化的局域网推理协议（同时保留可选本地 Unix Socket 供单机回环测试），让机器人板上的 `navi-core` 通过网络请求获取流式 SE(2) 航点；
2. **在机器人板上扩展 `navi-core`、`agent`、`control-core` 与 `edge-core`**：完成跨网络 VLN 双频闭环跟踪、断网/超时 Fail-Closed 保护，并在 **`crates/agent` 中保留既有标准对话/工具路线不做替换，以“并行第二路线 + 独立使能开关”的方式新增 4×4090 全双工路线**，两条路线共存并共享底层工具、记忆与安全门禁。

### 必须继承的仓库长期约束与跨机安全红线

- **既有 `agent` 标准路线零破坏、不替换**：现有的 Console 文本/语音对话（`/v1/agent/chat`、`/v1/agent/voice`、`AgentLoop`、`FlashLlmClient` 对接 `GeminiNative` / `OpenaiCompat` / `AmazonBedrock`）完整保留且作为默认路线；全双工路线作为独立增量模块按需使能，两条路线长期共存，通过统一 `run_epoch` 防止并发动作互踩。

- **唯一 SDK Writer 不可破坏**：`robot-runtime`（`x2-sdk-server` / `q1-sdk-server`）始终是硬件唯一写入进程与 50 Hz 保护门禁。**远端 `vln-runner` 与 `agent` 严禁直连机器人 HAL / ROS 2 / SDK**。
- **高带宽传感原图不出本体板**：`x2-media-server`（`127.0.0.1:9741`）的 80–90 MB/s 高清原始流与点云**只在本机消费**。**严禁 `vln-runner` 反向直连机器人媒体端口拉图**；必须由机器人板上的 `navi-core` 主动取帧、缩放到模型输入尺寸（如 `≤ 448px` JPEG，单帧 ~25–45 KB）后，连同时间戳与位姿 **Push** 给 `vln-runner`。
- **所有实时安全与急停逻辑必须留在机器人板本机**：前向雷达/深度避障安全盾（`ObstacleShield`）、推理超时归零（`VLN_STEP_STALE_MS`）、`robot-runtime` 300 ms 死人开关以及全局 `POST /v1/stop` **100% 在机器人板本机闭环生效**，绝不因跨机网络断连、抖动或 `vln-runner` 崩溃导致机器人失控盲走。
- **跨机时钟绝不混比**：禁止直接拿两台机器的 `CLOCK_MONOTONIC` 相减；所有延迟补偿与超时判鲜一律采用**请求方单调时钟回声（Echo Timestamp）**机制。
- **`policy-runner` 职责不污染 & 基础离线编译不退化**：`vln-runner` 是独立 crate，对 `APXinf` CUDA 依赖使用 feature 隔离（默认支持无 GPU `mock` 后端），确保无 CUDA 环境下 `cargo check --workspace --offline --locked` 保持通过。
- **普通进程管理（无 systemd）**：机器人板仍由 `deploy/x2/manage.py`（或 `deploy/q1/onboard/processes.py`）管理，独立算力机上的 `vln-runner` 由新增 `deploy/vln/manage.py` 单独管理；服务启动不自动执行真机动作；配置与文档严禁写入任何私钥或 Token。

---

## 2. 三节点服务拓扑与网络数据流

```mermaid
flowchart TB
  subgraph Node3["节点 3：远端 4× RTX 4090 服务器（路线 A，接口已定）"]
    Duplex["GPU 0: sglang-omni<br/>MiniCPM-o 4.5 原生全双工<br/>(预留替换 MiniCPM-o 5.5)<br/>ws://4090:8000/v1/realtime"]
    Qwen4["GPU 1-2 (TP=2): SGLang<br/>Qwen4-35B-A3B FP8 + MTP<br/>HTTP/SSE /v1/chat/completions"]
  end

  subgraph Node2["节点 2：独立边缘算力机（本机 Jetson AGX Orin 64GB）"]
    VLN["crates/vln-runner（新增，独立部署）<br/>基于 APXinf (纯Rust+CUDA)<br/>LightNav-0.5 + SlowFast + VitTubeletCache<br/>TCP :9750 (HTTP控制 + WS二进制流)<br/>(可选 --socket 本地回环)"]
  end

  subgraph Node1["节点 1：机器人本体计算板（如 X2 PC2 Orin NX 16GB / Q1 板）"]
    Audio["本机音频采集/播放<br/>(全双工使能时接入: 16kHz上行 / 24kHz下行 + AEC)"]

    subgraph AgentBox["crates/agent（双路线共存，共享底座）"]
      ClassicRoute["路线 1：既有标准路线 (Classic，默认保留)<br/>http_bridge (/v1/agent/chat,voice)<br/>AgentLoop + FlashLlmClient (Gemini/OpenAI/Bedrock)"]
      DuplexRoute["路线 2：新增全双工路线 (Full-Duplex，独立使能)<br/>duplex/client.rs (WS桥接 sglang-omni)<br/>duplex/streaming_qwen.rs (异步SSE调Qwen4)<br/>duplex/orchestrator.rs + task_watcher.rs"]
      SharedCore["共享底座 + 单点仲裁<br/>• TaskJudger (L0 <10ms急停) & DualQueueBus (run_epoch仲裁)<br/>• ActionExecutor (含既有工具 + 新增VLN工具)<br/>• ContextMemoryStore / SkillRegistry / AuditRecorder"]
      ClassicRoute --> SharedCore
      DuplexRoute --> SharedCore
    end

    CC["crates/control-core + console-web<br/>HTTP/SSE API · generation · 全局 /v1/stop · 遥测与路线切换"]

    PR["crates/policy-runner<br/>本体运控策略 (不变)"]
    NC["crates/navi-core（扩展 VLN 模式）<br/>• 既有: SLAM / Explore / PNC<br/>• 新增: VlnNavigating 推帧客户端 + 10-20Hz 本地跟踪与避障安全盾"]

    VR["visual-runner / yolo-runner<br/>(既有本机视觉推理)"]
    RR["robot-runtime (sdk-server)<br/>唯一SDK writer · MotionOwner仲裁 · 50Hz死人开关"]
    MS["x2-media-server / 相机源 (127.0.0.1:9741)<br/>高带宽只读传感仅限本机消费"]
  end

  Audio <-->|PCM16 + 已播 t_ms| DuplexRoute
  DuplexRoute <-->|"LAN WS /v1/realtime (音频+1-2Hz帧+answer_call)"| Duplex
  DuplexRoute <-->|"LAN HTTP/SSE (流式tool_call+前缀缓存)"| Qwen4

  SharedCore <-->|"127.0.0.1 HTTP /v1/skills/* & /v1/stop"| CC
  CC <-->|"policy.sock"| PR
  CC <-->|"navi.sock"| NC
  CC -.->|"本机急停并行广播"| RR
  CC <--|"127.0.0.1:9741 只读"| MS

  PR <-->|"runtime.sock (PolicyRunner)"| RR
  NC <-->|"runtime.sock (NaviCore)"| RR
  NC <-->|"visual.sock / yolo.sock"| VR
  NC <--|"127.0.0.1:9741 取帧并缩放JPEG"| MS
  DuplexRoute <--|"127.0.0.1:9741 1-2Hz抓帧"| MS

  NC <==>|"LAN TCP :9750<br/>WS /v1/vln/stream (2-5Hz 推缩放JPEG+位姿 → 收SE2航点)<br/>HTTP /v1/vln/{health,sessions,step}"| VLN
```

> **部署弹性说明**：`crates/agent` 默认部署在节点 1（与音频外设、`control-core` 零网络跳数，保证本机 L0 急停 `<10ms`）；若节点 1 算力紧张且音频外设接在节点 2（AGX Orin 64GB），也可将 `agent` 部署到节点 2，经 LAN 调用节点 1 的 `control-core` HTTP 接口，协议完全不变。

---

## 3. 跨机网络推理协议设计（`navi-core` ↔ `vln-runner`）

为兼顾**流式低延迟**、**易调试**、**防队列积压**与**跨机安全**，`vln-runner` 默认监听局域网 TCP（例如 `http://<agx-orin-ip>:9750`，禁止无鉴权绑定公网），提供“**HTTP 控制面 + WebSocket 二进制流主路径 + HTTP 单步兼容降级**”双通道：

### 3.1 端点定义

| 协议与端点 | 用途 | 说明 |
|---|---|---|
| `GET /health` | 远端健康与算力自检 | 返回 `VlnServiceStatus`（`model_loaded`, `backend`, `quant_mode`, `power_mode_warning`, `active_sessions`, `avg_fps`, `vram_used_mb`）；`navi-core` 以 1 Hz 轻量探测维护连通状态 |
| `POST /v1/vln/sessions` | 创建/重置 VLN 会话 | 传入 `session_id`, `generation`, `instruction`, `idle_ttl_s`（默认 60s）, `camera_spec`；服务端初始化 SlowFast 历史环与 `VitTubeletCache` 并返回会话租约 |
| `DELETE /v1/vln/sessions/{session_id}` | 显式销毁会话 | 导航结束或 `POST /v1/stop` 时异步尽力调用，立即释放 AGX Orin 显存缓存 |
| **`WS /v1/vln/stream`**（**推荐主路径**） | 持续 2–5 Hz 推理流 | 持久长连接，零握手开销；支持**二进制封装帧（Binary Frame）**免去 33% Base64 膨胀：`[4字节大端 JSON 头长度][UTF-8 JSON 元数据][原始缩放 JPEG 字节]`，下行返回紧凑 JSON `VlnStepResponse` |
| `POST /v1/vln/step`（兼容/调试路径） | 单步 HTTP 推理 | `multipart/form-data` 或 JSON+base64，便于 `curl` 调试、离线录包回放脚本与无 WS 场景降级 |
| 可选 `--socket <path>` | 同机 Unix Socket 兼容 | 保留 `read_frame`/`write_frame` 同构接口，供开发机单机回环测试 |

### 3.2 跨机传输的 5 项关键工程保障

1. **图像预处理与带宽控制（机器人板端 `navi-core` 完成）**：
   - 从 `x2-media-server` 取前视帧后，在机器人板端按 `LightNav-0.5` 目标分辨率缩放至 **`≤ 448×448`（或 `384×384`）JPEG（Q=80）**，单帧压至 **~25–45 KB**；
   - 5 Hz 推流仅占 **~1.0–1.8 Mbps** 局域网带宽，对 Wi-Fi / 有线网桥压力极低，网络单程传输 `< 5 ms`。
2. **单在途背压（`in_flight = 1`），杜绝网络队列积压**：
   - `navi-core` 推理循环采用“发一帧 → 等回包（或超时）→ 立即抓最新一帧发下一帧”的拉式节拍；
   - 服务端推理线程同样维持 `drop_oldest` 语义，保证模型永远在算**最新画面**而非排队消化 2 秒前的旧帧。
3. **回声时间戳（Echo Timestamp）解耦跨机时钟**：
   - `navi-core` 发每帧必带本机单调时钟 `client_frame_mono_ms`（相机采帧时刻）与 `client_send_mono_ms`（发包时刻）以及 `generation`、`step_index`；
   - `vln-runner` 原样回传这两个字段并附带本端 `vit_ms`、`llm_ms`、`server_infer_ms`；
   - `navi-core` 仅用**本机单调时钟**精确计算：
     - `frame_age_ms = local_now_ms - resp.client_frame_mono_ms`（用于 `VLN_STEP_STALE_MS` 判鲜与位姿延迟补偿）；
     - `net_rtt_ms = (local_now_ms - resp.client_send_mono_ms) - resp.server_infer_ms`（独立区分网络抖动 vs 模型推理耗时）。
4. **会话租约（`idle_ttl_s`）与乱序防污染**：
   - 机器人板断网后，`vln-runner` 超过 `idle_ttl_s`（默认 60s）自动回收该 `session_id` 的 GPU 缓存，避免孤儿会话泄漏显存；
   - 重连后若旧会话已过期，服务端明确返回 `error_code: "session_expired"`，`navi-core` 显式重建会话而非静默拼接错误历史；
   - `navi-core` 丢弃任何 `generation != current_generation` 或 `step_index <= last_applied_step` 的迟到回包。
5. **轻量安全接入**：
   - 支持可选 `Authorization: Bearer <token>`（通过环境变量或 `0600` 配置文件加载，日志脱敏）；
   - 服务端强制校验单帧载荷上限（默认 `≤ 512 KB`）、最大并发会话数（默认 `max_sessions = 2`）与单步推理看门狗超时。

---

## 4. 分模块详细改造计划

### 模块一：`crates/edge-core` — 共享跨机 VLN 契约与 DTO

新增 `crates/edge-core/src/vln.rs` 并在 `crates/edge-core/src/lib.rs` 导出（纯编译期共享库）：

1. **常量与安全默认阈值**：
   - `VLN_CONFIG_SCHEMA = "embodied.vln_runner/v1"`
   - `VLN_CLIENT_DEFAULT_TIMEOUT_MS = 1200`
   - `VLN_STEP_STALE_MS = 1800`（跨网场景留出网络 RTT 余量；超限即归零刹车）
   - `VLN_MAX_IMAGE_BYTES = 524_288`（512 KB 单帧上限）
2. **核心强类型 DTO（`#[serde(deny_unknown_fields)]`）**：
   - `VlnState`：`Idle | Connecting | Starting | Navigating | Arrived | Blocked | StaleBraking | Fault`
   - `VlnWaypointSE2 { x_m: f64, y_m: f64, yaw_rad: f64 }`（强制 `is_finite()` 与物理单步幅值校验）
   - `VlnSessionCreateRequest { request_id, session_id, generation, instruction, idle_ttl_s, camera_id }`
   - `VlnStepMeta { session_id, generation, step_index, client_frame_mono_ms, client_send_mono_ms, odom_pose: Option<MapWorldPose>, image_width, image_height }`（WS 二进制帧 JSON 头）
   - `VlnStepResponse { ok, session_id, generation, step_index, client_frame_mono_ms, client_send_mono_ms, waypoints_local: Vec<VlnWaypointSE2>, should_stop: bool, stop_confidence: f64, raw_tokens: Option<String>, vit_ms: f64, llm_ms: f64, server_infer_ms: f64, cache_hit_frames: u32, error_code: Option<String>, error: Option<String> }`
   - `VlnServiceStatus`：`endpoint`, `transport`（`"ws"` | `"http"` | `"unix"`）, `connected`, `backend`（`"apxinf_cuda"` | `"mock"`）, `model_id`, `quant_mode`, `model_loaded`, `power_mode_warning`, `active_session_id`, `step_count`, `avg_fps`, `last_server_infer_ms`, `last_net_rtt_ms`, `last_frame_age_ms`, `dropped_frames`, `vram_used_mb`, `last_error`。
3. **扩展 `crates/edge-core/src/x2_nav.rs`（并预留多本体速度出口）**：
   - `X2NavState` 新增 `VlnNavigating`；
   - `X2NaviSnapshot` 新增 `vln_service: VlnServiceStatus` 与 `vln_progress: Option<VlnNavigationProgress>`；
   - 为 Q1/X2 复用预留速度指令适配：X2 走 `X2Command::Locomotion`，Q1 走 `ControlCommand::SetVelocity`。

---

### 模块二：`crates/vln-runner`（新增独立 Crate，部署在节点 2 AGX Orin 64GB）

独立 workspace 成员 `crates/vln-runner/`（生成二进制 `vln-runner`），**零机器人 SDK/ROS 2 依赖、零本体媒体端口依赖**。

#### 2.1 目录结构

```text
crates/vln-runner/
├── Cargo.toml                  # default=[] (mock可编), feature: apxinf-cuda (连 APXinf CUDA)
├── src/
│   ├── main.rs                 # CLI (--config/--listen/--socket/--log-dir), axum HTTP+WS 服务与优雅停机
│   ├── lib.rs                  # VlnRunnerConfig (listen_addr, auth_token_env, max_sessions, idle_ttl_s, model_dir, quant)
│   ├── server.rs               # axum 路由: /health, /v1/vln/sessions, /v1/vln/step, WS /v1/vln/stream (Binary帧编解码)
│   ├── session_mgr.rs          # 多会话生命周期、idle_ttl_s 定时清理、generation 防乱序
│   ├── slowfast.rs             # LightNav-0.5 SlowFast 5 档时间历史帧选择 + VitTubeletCache 管理
│   ├── waypoint.rs             # 9~10 输出 token → 10 个 SE(2) 航点 & stop 解析 + 物理限幅校验
│   ├── engine/
│   │   ├── mod.rs              # VlnEngine trait (create_session / infer_step / drop_session / health)
│   │   ├── mock.rs             # 离线软件回归与网络延迟/断连故障注入 Mock 引擎
│   │   └── apxinf_lightnav.rs  # 基于 APXinf 的 LightNav-0.5 纯 Rust+CUDA 封装（独占推理线程）
│   └── diagnostics.rs          # Jetson 功耗模式探测 (nvpmodel) / 显存统计 / 独立推理日志 vln_infer.jsonl
```

#### 2.2 基于 `/home/kyoka/code/APXinf-robo/apxinf` 的 5 项核心引擎改造

| 序号 | 改造项 | 位置 | 具体内容与原因 |
|---|---|---|---|
| **1** | **修复/规避 `causal_gqa_bf16` 慢回退** | `apxinf-cuda` (`attention.rs`) | 移除 `1 < q_len < key_tokens` 时的 FP32 慢回退与 86MB `TEMP-DIAG` 同步回读；确保 `LightNav-0.5` 每步 SlowFast 整序列 prefill（`q_len == key_tokens`）走纯 FA2 `head_dim=256` 快路径 |
| **2** | **实现 `VitTubeletCache` 与 SlowFast 5 档历史** | `vln-runner/src/slowfast.rs` + `apxinf-model` | 按 `session_id` 独立维护历史帧 tubelet embedding 缓存环，仅对新到达帧跑 ViT，每步动态组装 ~1,200 token SlowFast 输入序列送入 LLM |
| **3** | **适配 `LightNav-0.5` 权重与 W8A8 / BF16 路径** | `apxinf-model` (`lightnav` / `qwen_drive`) | 加载 `LightNav-0.5`（4.56B `Qwen3_5ForConditionalGeneration`）；AGX Orin 64GB 显存极其充裕，**既支持无损 BF16（~11.5–13.5 GiB）用于精度基准对齐，也支持 `sm_87` CUTLASS W8A8（~7.8–9.5 GiB）用于更高帧率**，配置一键切换 |
| **4** | **独占推理线程 + 最新帧优先** | `vln-runner/src/engine/apxinf_lightnav.rs` | 单专用线程持有 CUDA Context 与权重，网络收包线程经有界通道投递；单会话仅保留最新待算帧，旧帧自动丢弃 |
| **5** | **航点校验与独立推理日志** | `vln-runner/src/waypoint.rs` + `diagnostics.rs` | 严格校验解码航点合法性；独立落盘 `vln_infer.jsonl`（记录 `session_id`、`client_frame_mono_ms`、输入帧哈希、原始 token、解码航点、`vit_ms`/`llm_ms`） |

---

### 模块三：`crates/navi-core`（节点 1 机器人板）— 远端 VLN 客户端与本机双频安全闭环

在 `crates/navi-core/src/lib.rs` 的 `NaviCoreConfig` 中增加可选配置 `vln: Option<VlnClientConfig>`（包含 `endpoint`, `auth_token_env`, `image_camera_id`, `image_max_width`, `image_jpeg_quality`, `request_timeout_ms`, `step_stale_ms`, `target_hz`, `use_websocket`），并新增两个子模块：

1. **`crates/navi-core/src/vln_client.rs`（抽象网络/本地客户端）**：
   - 定义 `VlnClient` trait，提供 `RemoteWsHttpVlnClient`（主用，支持自动指数退避重连、WS 二进制帧推送、HTTP 降级、1 Hz `/health` 探测）与 `LocalUnixVlnClient`（单机测试）；
   - 负责从本机 `media_url`（`127.0.0.1:9741`）抓帧并在本机缩放到目标尺寸（`≤ 448px` JPEG）后推送，**绝不把高清原图推上网络**。
2. **`crates/navi-core/src/vln_tracker.rs`（本机双频安全跟踪环）**：
   - **状态机互斥**：从 `NavIdle` 或 `Localized` 进入 `VlnNavigating`（不强依赖预建图），与 `AutoExploring` / `Navigating(PNC)` / `ManualMapping` 互斥，申请并持有 `MotionOwner::NaviCore`；
   - **网络推理线程（Slow Loop，2–5 Hz，`in_flight = 1`）**：
     - 抓帧记录本机 `client_frame_mono_ms` + 当前里程计位姿 → 经 WS 发送给 AGX Orin `vln-runner`；
     - 收到回包后校验 `generation` 与 `step_index`，用本机时钟计算 `frame_age_ms` 与 `net_rtt_ms`，写入原子轨迹槽；
     - 若网络超时 / WS 断连 / `session_expired`：立刻标记 `network_degraded`，按配置决定短暂安全停步重连或直接中止上报 `Fault`。
   - **本机控制与安全盾线程（Fast Loop，10–20 Hz，零网络依赖）**：
     - **断网/超时硬刹车**：`local_now_ms - last_valid_frame_mono_ms > step_stale_ms` 或 WS 断开 → 立即下发零速并切 `StaleBraking`；
     - **到达收敛**：连续 2 帧 `should_stop == true`（达到置信度阈值）或局部目标距离 `< arrival_tolerance_m` → 平滑停车切 `Arrived`；
     - **延迟补偿跟踪**：用推理耗时期间的里程计增量将航点变换到当前 `base_link`，复用 `explorer.rs` 的 `turn_then_walk_command`（保守限速 `vx <= max_speed_m_s`，`wz <= 0.35 rad/s`）；
     - **本机前向安全盾（`ObstacleShield`）**：消费本机 E1R 雷达 / 深度，前方 `< 0.55 m` 强制归零刹车；连续受阻 `> 5s` 切 `Blocked` 通知上层 `agent`；
     - **`dry_run` 只读预览模式**：跑完跨网推帧、远端推理与本机安全盾计算，**不向 `robot-runtime` 发速度指令**。

---

### 模块四：`crates/agent` — 双路线共存架构（保留既有标准路线 + 并行新增全双工使能路线）

**核心原则：不替换既有 `agent` 能力，不改动现有默认行为。**在 `crates/agent/` 内通过清晰模块划分，让**路线 1（既有标准路线 `classic`）**与**路线 2（新增全双工路线 `full_duplex`）**长期共存，按配置或运行时开关显式使能。

#### 4.1 两条路线的职责切分与共享边界

| 维度 | 路线 1：既有标准路线 (`classic`，默认) | 路线 2：新增全双工路线 (`full_duplex`，按需使能) |
|---|---|---|
| **代码位置** | 原样保留既有 `http_bridge.rs`、`runtime/agent_loop.rs`、`runtime/llm_flash.rs`、`perception/listener_asr.rs` | 独立新增目录 `crates/agent/src/duplex/{mod,client,streaming_qwen,orchestrator,task_watcher}.rs`，零入侵既有链路 |
| **模型与接口** | 既有 `ModelProfile`（`GeminiNative` / `OpenaiCompat` / `AmazonBedrock`），Console `/v1/agent/chat` & `/v1/agent/voice` | 对接节点 3：`sglang-omni`（`WS /v1/realtime`, `MiniCPM-o 4.5` / 预留 `5.5`）+ `Qwen4-35B-A3B`（原生 `hyper`+`tokio` 异步 SSE） |
| **默认开关** | 默认激活，老配置 `config/agent/x2.example.yaml` 零修改直接兼容 | `duplex.enabled = false`（默认关闭，不建 WS 连接、不占音频外设、零后台开销）；配置或 API 显式使能 |
| **共享底座** | **共同复用**同一套 `ActionExecutor`（同时具备既有工具 + 新增 `vln_navigate_*` 工具）、`ControlCoreClient`、`TaskJudger`（L0 `<10ms` 确定性急停）、`ContextMemoryStore`（SQLite 记忆）、`SkillRegistry`（`skills/`）、`AuditRecorder`（按 `route: "classic" \| "full_duplex"` 标记来源）与 `UiEvent` SSE | 同左 |

#### 4.2 双路线防冲突仲裁与热切换机制

1. **显式交互路线模式（`AgentInteractionMode`）**：
   - `classic`（默认）：仅运行既有 `AgentLoop`；全双工模块处于停用态。
   - `full_duplex`：启用全双工 `DuplexOrchestrator` 接管实时语音/画面与异步工具编排；Console 界面保留只读观测、日志、急停与手动切回 `classic`。
   - `hybrid`（可选进阶模式）：全双工链路常驻监听/旁听，同时允许 Console `/v1/agent/chat` 触发单次标准指令；**任意时刻动作执行权仍由统一的 `DualQueueBus` + `run_epoch` 独占串行仲裁**，新抢占自动递增 `run_epoch` 并中止另一条路线的在途 LLM/工具输出，绝不允许两条路线并发向 `control-core` 下发冲突指令。
2. **安全切换语义（新增端点 `GET/POST /v1/agent/mode` 或 `POST /v1/agent/duplex/{enable,disable}`）**：
   - 切换路线前先检查/中止在途动作并递增 `run_epoch`；
   - 关闭全双工时有序发送 `session.close`、释放音频设备与后台 `TaskWatcher`，立即平滑回到 `classic` 路线；
   - 本机 L0 `<10ms` 确定性急停（`safety_keywords.yaml`、碰撞信号、`/v1/agent/interrupt`、`POST /v1/stop`）对两条路线**无条件最高优先级生效**，完全不经过节点 2 或节点 3。

#### 4.3 新增全双工模块 `crates/agent/src/duplex/` 设计要点

1. **`duplex/client.rs`（对接节点 3 `sglang-omni` WS）**：
   - 定义前端无关的 `DuplexSessionClient` trait，封装 `input_audio_buffer.append`、`sglang.input_image.append`（1–2 Hz 缩放帧）、`conversation.item.create`（`answer_call` 异步结果回注）、`response.cancel` + `conversation.item.truncate(audio_end_ms)`；
   - 下行统一抽象 `DelegateIntent`（`MiniCPM-o 4.5`）与 `NativeToolCall`（**预留给 `MiniCPM-o 5.5` 无缝切换**）。
2. **`duplex/streaming_qwen.rs`（对接节点 3 `Qwen4-35B-A3B`，不改坏既有 `llm_flash.rs`）**：
   - 使用 crate 已有依赖 `hyper` + `tokio` 实现原生异步 HTTP/SSE 客户端：固定 `[System + Tools]` 前缀保 `MambaRadixCache` 命中、默认 `reasoning_effort="off"`（常规工具 `0.35s – 0.65s` 返回）、SSE 流式早发首个 `<tool_call>`、抢占即刻中止并通知 SGLang `/abort_request`。
3. **`duplex/orchestrator.rs` & `duplex/task_watcher.rs`（异步长任务与进度回注）**：
   - 复用共享 `ActionExecutor` 下发动作；对 `vln_navigate_start`、`x2_navigate_to_pose`、`x2_ik_run_grasp` 等长任务采用“立即返回 `Accepted { task_id, generation }` + 后台 `TaskWatcher` 轮询 `control-core` 遥测”，在关键里程碑（开始移动、障碍受阻、断网停步、到达目标）经 `answer_call` 回注全双工前端主动播报，同时写入共享 `ContextMemoryStore`。
4. **共享 `ActionExecutor` 新增 VLN 工具（两条路线同时可用）**：
   - 注册 `vln_navigate_start` / `vln_navigate_stop` / `vln_get_status`（经 `control-core` `/v1/skills/vln/*`）并同步补充 `skills/` 声明，**既有 `classic` 路线也能直接调用本地 VLN 导航**！

---

### 模块五：`crates/control-core` 与 `console-web` — 接口、急停与跨机遥测

1. **`crates/control-core` 新增路由**（只读模式一律返回 `403`）：
   - `POST /v1/skills/vln/start`、`POST /v1/skills/vln/stop`、`GET /v1/vln/status`（聚合进 `/v1/x2/telemetry`）；
   - 既有的 `/v1/agent/{*path}` 透传自动涵盖新增的 `/v1/agent/mode` 与 `/v1/agent/duplex/{enable,disable,status}`；
   - 全局 `POST /v1/stop` 并行覆盖 `navi-core` 的 `VlnNavigating`（本机立即停车，异步通知远端 `vln-runner` 销毁会话）。
2. **`console-web` 跨机诊断、双路线切换与固定布局遥测**（遵循 [控制台遥测规范](../console/telemetry.md)）：
   - 既有 Console 对话/语音/模型切换/工具测试台**完整保留**；新增 **交互路线切换开关（`标准模式 Classic` / `全双工模式 Full-Duplex`）** 与来源标签，关闭全双工时体验与既有版本完全一致；
   - 状态栏新增独立分列：`VLN-Runner`（展示远端 `endpoint`、WS 连通态、**`net_rtt_ms` 与 `server_infer_ms` 分开展示**、`frame_age_ms`、`dropped_frames`、`model_loaded`、远端 `power_mode_warning`、故障原文）、`Agent Route`（`classic` / `full_duplex` / `hybrid`）、`Full-Duplex WS`（未使能时明确标 `disabled`）、`Backend Qwen4`；
   - VLN 调试面板：支持输入指令执行 **`dry_run` 只读预览** 或可写导航，固定区域绘制最新 10 个 SE(2) 航点与网络/推理延迟拆分曲线，绝不用初始化文案掩盖断连或超时。

---

### 模块六：分离部署编排与双端资源预算

#### 6.1 独立进程管理（无 systemd）

- **节点 1（机器人板）**：沿用 `deploy/x2/manage.py`（或 `deploy/q1/onboard/processes.py`），**不拉起本地 `vln-runner`**，仅在 `navi-core` 配置中指定 `vln.endpoint = "http://<agx-orin-ip>:9750"`（缺省/未配置时 `navi-core` 保持既有功能正常运行，不阻断启动）。
- **节点 2（本机 AGX Orin 64GB）**：新增独立普通进程管理脚本 `deploy/vln/manage.py`（`start` / `stop` / `restart` / `status`，PID + `start_ticks` + `exe` 三元组防误杀）与配置示例 `config/runtime/vln-runner.example.json`（含 `listen_addr`、`model_dir`、`quant_mode`、`idle_ttl_s`、`auth_token_env`）。
- **节点 3（4×4090）**：在既有 `config/agent/x2.example.yaml` 中保留 `duplex.enabled: false` 向后兼容，另新增独立的 `config/agent/duplex.example.yaml` 作为启用全双工路线的配置模板（零密钥）。

#### 6.2 分离部署后的双端资源预算

| 节点 | 新增/承载负载 | 内存增量 / 占用 | 关键约束 |
|---|---|---|---|
| **节点 1：机器人板**（如 X2 PC2 16GB） | `navi-core` VLN 客户端 + 图像缩放推流 + 跟踪器；`agent` 全双工 WS 桥接 | **新增仅 ~20–40 MB**（整机维持既有 ~7.2–9.7 GB 基线） | 推流帧 `≤ 448px` JPEG，5 Hz 带宽 `< 2 Mbps`，CPU 增量 `< 5%` |
| **节点 2：AGX Orin 64GB** | 独立 `vln-runner`（`APXinf` + `LightNav-0.5`） | **W8A8 ~7.8–9.5 GiB** 或 **无损 BF16 ~11.5–13.5 GiB**（61 GiB 可用，余量 > 45 GiB） | **运行前须切至 `MAXN`（`nvpmodel -m 0 && jetson_clocks`）**，避免当前 `MODE_30W` 性能砍半 |
| **节点 3：4× RTX 4090 (96 GB)** | GPU 0 `sglang-omni` (`MiniCPM-o 4.5`)；GPU 1–2 `SGLang` (`Qwen4-35B-A3B` FP8 `TP=2`) | GPU 0 ~18–20 GB；GPU 1–2 ~18.5 GB/卡（PLE 卸载 CPU） | 局域网 RTT 建议 `< 10 ms` |

---

## 5. 编码前待确认项与风险点

| 序号 | 风险 / 待确认项 | 应对策略 |
|---|---|---|
| 1 | 机器人板 ↔ AGX Orin 64GB 的实际物理网络形态（千兆有线 vs Wi-Fi 6 / 5GHz AP）与典型丢包/RTT | M1 联调先在真实无线/有线链路压测 5 Hz × 40 KB 二进制 WS 帧的 P95/P99 RTT 与抖动，再标定 `VLN_STEP_STALE_MS` 与 `target_hz` |
| 2 | `APXinf` 的 Rust 依赖集成方式（可选 path feature vs 子模块） | 推荐 `crates/vln-runner/Cargo.toml` 使用可选 `apxinf-cuda` feature，保障无 CUDA 主机 `cargo check --workspace --offline --locked` 绿灯 |
| 3 | `LightNav-0.5` 相机视角/外参与本体前视相机差异 | M1 用本体实采图像在 AGX Orin 上离线核对 SE(2) 航点方向与尺度，必要时在机器人板缩放阶段做视角裁剪对齐 |
| 4 | 全双工音频外设所在节点与硬件回声消除（AEC） | 明确麦克风/扬声器接在节点 1 还是节点 2，以及是否自带硬件 AEC 或需预留软件 AEC3 |

---

## 6. 分阶段实施与验收里程碑

严格区分**软件回归**、**跨网纯推理基准**、**只读真机观测**与**真机动作验收**：

| 阶段 | 涉及节点与模块 | 核心交付 | 验证与验收门槛（不跳步） |
|---|---|---|---|
| **M0：环境与网络基线** | 节点 2 (AGX Orin) & 节点 1 | AGX Orin 切 `MAXN`；确认 `APXinf` `sm_87` 构建与 `LightNav-0.5` 权重；实测节点 1↔节点 2 局域网带宽与 RTT | 本机 `cargo check --workspace --offline --locked` 基线全绿；确认节点间网络端口互通 |
| **M1：`edge-core` + `vln-runner` 网络推理服务落地** | 节点 2：`crates/edge-core/src/vln.rs`、`crates/vln-runner/`、`APXinf` 补丁 | 完成 `vln-runner` HTTP+WS 二进制帧服务、租约清理、Mock 引擎、`APXinf` `LightNav-0.5` 适配（修 `causal_gqa_bf16` + `VitTubeletCache` + SlowFast + BF16/W8A8） | ① Mock 自动化测试（含断连/过期会话/大包拒收/echo 时间戳）；② AGX Orin `MAXN` 跑离线样本与官方 Python 输出数值对齐，实测 BF16 vs W8A8 的 FPS、ViT/LLM 耗时与显存 |
| **M2：机器人板 `navi-core` 跨网闭环 + `control-core` / 前端** | 节点 1：`crates/navi-core/`、`crates/control-core/`、`console-web/` | 完成 `RemoteWsHttpVlnClient`、本机缩放推帧、回声时钟补偿、10–20 Hz 本地跟踪与 `ObstacleShield`、断网超时刹车、`POST /v1/stop` 抢占与跨机遥测面板 | ① 注入网络延迟/丢包/断连/超时的仿真单测，验证 100% Fail-Closed 归零；② 跨真实局域网连节点 2 跑 `dry_run` 只读压测，核对 `net_rtt_ms` / `server_infer_ms` / `frame_age_ms` |
| **M3：`crates/agent` 双路线共存与全双工增量使能** | 节点 1（或节点 2）：`crates/agent/`、`config/agent/`、`skills/` | 保持既有 `classic` 路线零改动并接入共享 VLN 工具；新增 `crates/agent/src/duplex/` 独立模块（`DuplexSessionClient` + `streaming_qwen.rs` + `orchestrator.rs` + `task_watcher.rs`）、路线切换与 `run_epoch` 互斥仲裁 | ① 既有 `classic` 路线回归测试全部通过（零破坏）；② Mock WS + Mock SGLang 自动化测试（含 `classic`↔`full_duplex` 切换、L0 `<10ms` 急停、冲突抢占）；③ 联调 4×4090 实测 `Qwen4-35B-A3B` 工具延迟（常规 `< 1s`）与中途打断 |
| **M4：分离部署脚本与回归** | 节点 2：`deploy/vln/manage.py`<br>节点 1：`config/` 与 `deploy/` | 独立发布/启停脚本、配置示例（零密钥）与部署回归单测 | `python3 -m unittest discover -s tests -p 'test_*.py'` 通过；节点 2 重启 `vln-runner` 不影响节点 1 运控且机器人板安全刹车 |
| **M5：真机分级验收（需显式动作授权）** | 三节点联合 | ① **只读真机观测**：机器人板连真机相机推帧给 AGX Orin `vln-runner`，`dry_run` 观测航点与延迟；② **平地低速实走**：短距 VLN 跟随 + 拔网线/停 `vln-runner`/人工急停测试；③ **全双工联动**：边走边口头改目标与打断 | 逐级留存三端日志（`vln_infer.jsonl`、导航跟踪日志、`robot-runtime` 审计日志），前一级通过后再进下一级 |
