# 4× RTX 4090 服务端开发与部署设计：原生全双工前端（`sglang-omni`）+ 异步强工具后端（`Qwen4-35B-A3B`）

> **状态**：设计稿；未实施（本文档中的卡位配额、启动参数、WS/HTTP 协议、网关配置与性能预期仅在 4×4090 实机部署并完成对应基准回归后成为现行契约）
> **目标硬件**：4× NVIDIA RTX 4090 24 GB 服务器（总显存 96 GB，Ada Lovelace `SM89`，原生 FP8 Tensor Core；建议宿主机物理内存 ≥ 64 GB RAM 以承载 Qwen4 19 GiB FP8 PLE 卸载表）
> **系统定位（三节点架构中的节点 3）**：
> - **节点 1（机器人本体板）**：`embodied_edge` 控制/运控/导航/双路线 `crates/agent`（`classic` 标准路线保留，`full_duplex` 路线对接本服务端）；
> - **节点 2（独立 AGX Orin 64GB）**：独立 `vln-runner`（`APXinf` + `LightNav-0.5`）；
> - **节点 3（本服务端，4× RTX 4090）**：为节点 1 的 `crates/agent` 全双工路线提供 **原生全双工音视频交互前端** 与 **亚秒~2 秒级异步强工具调用/多步规划后端**，并预留平滑升级至 **`MiniCPM-o 5.5`（35B-A3B 原生全双工 Agent）** 的接口。
> **关联文档**：[本地 `embodied_edge` 跨机改造计划](2026-12-27-vln-runner-and-full-duplex-agent-plan.md) · [实际服务职责与接口](../architecture/services.md) · [控制台遥测规范](../console/telemetry.md)

---

## 1. 架构目标与核心边界

服务端围绕**路线 A（前端原生全双工交互 + 后端异步强工具大脑）**设计，目标是在 4× RTX 4090（96 GB VRAM）上同时达成：
1. **真正的引擎级全双工交互**：借助 `sgl-project/sglang-omni` 的常驻 `Streaming Session`、Prefill CUDA Graph、原地 KV 截断（`truncate`）与空闲单元结果回注（`answer_call`），让模型持续同时看机器人画面、听人声、开口回应并支持自然打断；
2. **强工具调用与 2 秒内常规返回**：利用 `SGLang` 部署 `Qwen/Qwen4-35B-A3B-FP8`（`TP=2` + `MambaRadixCache` + `NEXTN` MTP），常规工具调用（`reasoning_effort="off"`）目标 **0.35s – 0.65s** 返回，轻量规划（`low`）目标 **1.0s – 1.6s** 返回；
3. **平滑演进到单模型原生全双工 Agent**：所有对外事件与机器人端 `crates/agent/src/duplex/` 通过统一契约解耦，未来 `MiniCPM-o 5.5`（35B-A3B `OmniAgent-Flow`）开源权重发布后可直接替换前端而不改机器人端协议。

### 严格边界约束

- **服务端零硬件控制权**：4×4090 服务端只输出语音、文本、任务委派意图与工具调用建议，**绝不直接连接机器人 ROS 2 / SDK / HAL**，也不直接请求节点 2 `vln-runner`；一切实体动作必须经节点 1 的 `crates/agent` → `control-core` → `robot-runtime` 门禁。
- **不把网关做成“假全双工”**：服务端门户层（`server-gateway`）仅负责鉴权、路由、健康聚合与连接保护，**不做 VAD 切句或轮次式 ASR+LLM+TTS 拼接**；实时全双工调度全部交由 `sglang-omni` 原生执行。
- **安全与密钥规范**：服务端不暴露无鉴权端口至公网；Bearer Token 与模型下载凭据仅经环境变量或 `0600` 配置文件注入，严禁写入代码、镜像、文档或日志。

---

## 2. 总体拓扑与 4× RTX 4090 卡位规划

### 2.1 服务拓扑图

```mermaid
flowchart TB
  subgraph Client["节点 1：机器人板 crates/agent（全双工路线使能时接入）"]
    AgentDuplex["duplex/client.rs + duplex/streaming_qwen.rs<br/>(本机 L0 <10ms 急停不经本服务端)"]
    CC["control-core / console-web<br/>(只读遥测健康聚合)"]
  end

  subgraph Server4090["节点 3：4× RTX 4090 服务器 (96 GB VRAM, SM89)"]
    GW["server-gateway (:8080 统一入口)<br/>Bearer 鉴权 · 局域网白名单 · WS 零缓冲透传<br/>/healthz 聚合(含GPU/缓存指标) · 断连清理 /abort_request"]

    subgraph GPU0["GPU 0 (24 GB)：原生全双工前端"]
      Omni["sglang-omni (:8000, --variant session --enable-realtime)<br/>MiniCPM-o 4.5 (9B 端到端 TDM 全双工)<br/>• perception (SigLIP2+Whisper, 0.12)<br/>• thinker (Qwen3-8B AR + Prefill Graph, 0.52)<br/>• talker (CosyVoice2 LM, 0.15)<br/>• speech (Flow FP16 + HiFT Graph, 0.15)"]
      PromptHook["前端系统提示 & 极简委派协议<br/>(闲聊直答 / 实体任务发 delegate / 读 answer_call 播报)"]
      Omni --- PromptHook
    end

    subgraph GPU12["GPU 1 + GPU 2 (48 GB, TP=2)：异步强工具后端"]
      Qwen["SGLang (:8001, lmsysorg/sglang:qwen4)<br/>Qwen/Qwen4-35B-A3B-FP8<br/>• 30 GDN + 10 QSA (2 KV heads → TP=2 整除)<br/>• 19 GiB FP8 PLE 表卸载至宿主机 RAM<br/>• MambaRadixCache + NEXTN MTP + tool-call-parser qwen4"]
      HostRAM["宿主机物理内存 (≥ 64 GB RAM)<br/>承载 ~19 GiB FP8 PLE N-gram 查表 (O(1), ~4KB/tok)"]
      Qwen <-->|PCIe 4.0| HostRAM
    end

    subgraph GPU3["GPU 3 (24 GB)：弹性预留槽位"]
      Spare["阶段一：可选承载远程 VLM 识物 (对接节点 1 yolo-runner)<br/>或第二路 MiniCPM-o 并发 / 压测验证<br/>阶段二：未来与 GPU 0-2 合并部署 MiniCPM-o 5.5 (35B-A3B)"]
    end

    Obs["可观测性与审计落盘<br/>GPU Exporter · 延迟分位统计 · JSONL 请求/中断审计"]
  end

  AgentDuplex <==>|"LAN WSS/WS /v1/realtime<br/>(16kHz PCM + 1-2Hz JPEG + answer_call + truncate)"| GW
  AgentDuplex <==>|"LAN HTTP/SSE /v1/chat/completions & /abort_request"| GW
  CC -.->|"GET /healthz (只读遥测)"| GW

  GW <-->|"127.0.0.1:8000"| Omni
  GW <-->|"127.0.0.1:8001"| Qwen
  Omni -.-> Obs
  Qwen -.-> Obs
  GW -.-> Obs
```

### 2.2 4× RTX 4090 卡位与资源配额核算

| GPU 槽位 | 承载服务 | 模型与精度 | 显存 / 内存估算 | 关键分配依据 |
|---|---|---|---|---|
| **GPU 0** (24 GB) | `sglang-omni` 原生全双工前端（`:8000`） | `openbmb/MiniCPM-o-4_5`（Thinker/Talker BF16 + Speech **FP16**） | **~18 – 21 GB VRAM**（单会话 `--max_sessions 1`） | 核对 `sglang_omni/models/minicpm_o/native_config.py` 默认四阶段占比总和 `0.12 + 0.52 + 0.15 + 0.15 = 0.94`，单卡 24 GB 需开启 `--speech.dtype float16` 与 `--max_sessions 1` 保显存安全余量 |
| **GPU 1 + GPU 2** (48 GB) | `SGLang` 异步强工具后端（`:8001`） | `Qwen/Qwen4-35B-A3B-FP8`（`TP=2` + PLE 卸载宿主机 RAM） | **~18.5 GB/卡权重 + ~4.5 GB/卡 KV 与 CUDA Graph**；宿主机 RAM **~19 GiB** | 核对 `Qwen4-35B-A3B/config.json`：`num_attention_heads=16`、**`num_key_value_heads=2`**，**`TP=2` 完美整除，`TP=3` 无法整除**；总 FP8 权重 ~56 GiB，卸载 ~19 GiB PLE 表后 GPU 权重约 ~37 GiB |
| **GPU 3** (24 GB) | 预留 / 弹性加速槽位 | ① 远程 VLM（供节点 1 `yolo-runner` `remote_vlm_async`）；② 未来 `MiniCPM-o 5.5` 扩容 | 独立 24 GB 余量 | 避免和实时交互前端抢显存，且为后续 35B 原生全双工单模型预留连续多卡空间 |

### 2.3 RTX 4090（`SM89`）专项硬件避坑清单（实机部署必查）

1. **禁止启用 `--qsa-indexer-dtype fp8_e4m3`**：根据 SGLang 官方 `Qwen4-35B-A3B` Cookbook，该参数仅支持 `SM90 / SM100 / SM12x`（H100/H200/Blackwell），**RTX 4090 为 `SM89`，必须保持默认 BF16 QSA indexer**。
2. **不盲套 Blackwell NVFP4 配方**：`nvidia/Qwen4-35B-A3B-NVFP4` 面向 Blackwell 原生 FP4 Tensor Core；RTX 4090 原生硬件加速精度为 **FP8**，优先使用官方 **`Qwen/Qwen4-35B-A3B-FP8`**。
3. **PCIe 拓扑绑核（`TP=2` 必检）**：部署前先跑 `nvidia-smi topo -m`，务必选择挂在**同一颗 CPU Socket / 同一 PCIe Switch 下**的两张 4090 作为 `GPU 1` 和 `GPU 2`（尽量拿 `PIX` / `PXB` / `PHB`，避开 `SYS` 跨 NUMA 通信），可将每 token AllReduce 通信压低至 ~0.8–1.2 ms。
4. **宿主机内存与 Swap 检查**：PLE FP8 表常驻宿主机内存约 19 GiB，叠加多进程运行态建议宿主机物理内存 **≥ 64 GB** 且禁用高频 Swap 换出，防止 N-gram 查表触发磁盘缺页抖动。

---

## 3. 服务一开发与部署设计：`sglang-omni` 全双工前端（GPU 0）

### 3.1 运行环境与启动基线

- **上游仓库与固定版本**：使用 `sgl-project/sglang-omni`（安装 `minicpm-o` extra + FFmpeg 系统库），生产部署锁定经过验证的 Git Commit 或镜像 digest，不追滚动 `main`。
- **单机器人最低延迟启动基线（GPU 0）**：

```bash
CUDA_VISIBLE_DEVICES=0 \
python -m sglang_omni.cli serve \
  --model-path openbmb/MiniCPM-o-4_5 \
  --variant session \
  --enable-realtime \
  --host 127.0.0.1 \
  --port 8000 \
  --max_sessions 1 \
  --mps off \
  --speech.dtype float16 \
  --speech.n_timesteps 5 \
  --speech.enable_chunk_cuda_graph true \
  --window.sliding_window_mode basic \
  --window.basic_window_high_tokens 8000 \
  --window.basic_window_low_tokens 6000 \
  --vision.max_frames_per_unit 2 \
  --vision.stack_frames_limit 1
```

- **参数选型依据（已核对 `sglang-omni` 源码与官方文档）**：
  - `--mps off`：单机器人会话下官方实测比 `--mps auto` 每时间片快 **~10 ms**；若未来扩展至 2+ 并发机器人会话，再切回 `--mps auto` 并把 `--max_sessions` 调至 2。
  - `--speech.dtype float16`：官方实测在中文 CER 不变前提下降低语音阶段峰值显存约 **1.7 GiB**，并缩短首字音频延迟 **12%–18%**。
  - `--window.sliding_window_mode basic`（`8000 / 6000`）：机器人长时陪伴/家务场景必然持续输入音频与相机帧，必须开启滑窗淘汰最老单元，避免撞到 Thinker 8192 上下文上限导致强行断会。
  - `--vision.max_frames_per_unit 2 --vision.stack_frames_limit 1`：控制单 1s 单元内的视觉 token 消耗，确保 Thinker 增量 prefill 落在 ≤ 512 token 的 `breakable` Prefill CUDA Graph 覆盖范围内。
  - 就绪探针：`GET http://127.0.0.1:8000/v1/realtime/capabilities` 返回 `HTTP 200` 且 `"native_full_duplex": true`。

### 3.2 对外 WebSocket 协议契约（与节点 1 `crates/agent/src/duplex/` 严格对齐）

通过 `server-gateway` 暴露 `ws://<4090-ip>:8080/v1/realtime`：

| 方向 | 事件名 | 载荷与语义 |
|---|---|---|
| **上行（机器人 → 服务端）** | `session.update` | 初始化角色 Prompt、参考音色（`reference_audio`）、图像格式与委派/工具声明 |
| | `input_audio_buffer.append` | 持续 16 kHz mono PCM16 音频切片（静音照常发送，保持连续时间轴） |
| | `sglang.input_image.append` | 1–2 Hz 缩放 JPEG 帧（≤ 512 KB），对齐当前音频时间单元 |
| | `conversation.item.create` | **异步结果回注**：节点 1 `TaskWatcher` 将 `Qwen4` / `embodied_edge` / `vln-runner` 的阶段进度或结果注入（`sglang-omni` 经 `answer_call` 投递，Thinker 在下一空闲单元自然播报，不打断当前话语） |
| | `response.cancel` + `conversation.item.truncate` | 用户触发 L0 急停或中途打断时携带扬声器真实已播毫秒数 `audio_end_ms`，引擎原地回滚未听见单元的 KV（`cut_reply`） |
| **下行（服务端 → 机器人）** | `session.created` / `session.updated` | 会话就绪与生效参数确认 |
| | `response.output_audio.delta` | 24 kHz PCM 流式音频块（支持子单元 `deliver_partial_audio` 流式输出） |
| | `response.output_text.delta` / `response.output_audio_transcript.delta` | 实时同步文本，供机器人端 L0 关键字审计、Console 字幕展示与委派解析 |
| | `sglang.unit.done` / `response.done` | 1s 单元完成边界与回合完成事件 |
| | `delegate` / `response.function_call_arguments.done` | 委派后台任务意图（`MiniCPM-o 4.5`）或原生工具调用（**预留给 `MiniCPM-o 5.5`**） |

### 3.3 面向机器人的前端交互与委派开发（`MiniCPM-o 4.5` → `5.5` 平滑过渡）

`MiniCPM-o 4.5` 原生擅长持续看、听、说和打断，但复杂 20+ 机器人工具 Schema 推理能力弱于 `Qwen4-35B-A3B`。服务端需开发并固化两项轻量化配套能力（放在 `server/duplex_profile/` 目录）：

1. **具身全双工前端 System Prompt 与极简委派协议**：
   - 明确划界：纯问答、视觉描述、寒暄、情绪安抚 → 前端直接口语回答，不触发后台；
   - 涉及**移动、导航、抓取、家务多步执行、查地图/物体库、查询精确关节状态** → 前端立即说一句极简自然确认（如“好，我这就安排它过去”），同时在文本轨输出结构化极简委派块（如 `<delegate>{"goal":"去厨房茶几找水杯","urgency":"normal"}</delegate>`，由 `server-gateway` 或节点 1 `duplex/client.rs` 解析并剥离，避免把标签读出声）；
   - 收到 `answer_call` 回注的系统状态 JSON 时，要求模型用 1–2 句简洁口语汇报，不念字段名或坐标数组。
2. **可选的 `sglang-omni` Session Hook 适配层**：
   - 将上述 `<delegate>` 解析与 `sglang-omni` 既有的 `delegates` 通道（`session_adapters.py`）对齐，使客户端统一只消费标准化的 `DelegateIntent` / `NativeToolCall` 事件；
   - **升级 `MiniCPM-o 5.5` 预案**：一旦 OpenBMB 释放 `MiniCPM-o 5.5`（35B-A3B `OmniAgent-Flow`）开源权重，只需把 GPU 0–2 切换为 `sglang-omni (MiniCPM-o 5.5)` 并开启原生 `tools` 声明，常规工具直接下发 `NativeToolCall`，机器人端 `crates/agent/src/duplex/` **零协议改动**。

---

## 4. 服务二开发与部署设计：`SGLang` `Qwen4-35B-A3B` 异步工具后端（GPU 1–2）

### 4.1 镜像与启动基线

- **镜像基线**：固定 `lmsysorg/sglang:qwen4`（指定具体镜像 digest），确保完整支持 `Qwen4MoeForConditionalGeneration`、GDN + QSA、`MambaRadixCache`、PLE 卸载与 `NEXTN` MTP。
- **2× RTX 4090（`TP=2`）生产启动基线（GPU 1 + GPU 2）**：

```bash
CUDA_VISIBLE_DEVICES=1,2 \
python3 -m sglang.launch_server \
  --model-path Qwen/Qwen4-35B-A3B-FP8 \
  --tp-size 2 \
  --host 127.0.0.1 \
  --port 8001 \
  --mamba-ssm-dtype bfloat16 \
  --mem-fraction-static 0.82 \
  --context-length 65536 \
  --max-running-requests 8 \
  --tool-call-parser qwen4 \
  --reasoning-parser auto \
  --speculative-algorithm NEXTN \
  --speculative-num-steps 3 \
  --speculative-eagle-topk 1 \
  --speculative-num-draft-tokens 4
```

> **部署核验提醒（S1 阶段必做）**：
> 1. 启动前运行 `python3 -m sglang.launch_server --help | grep -i ple` 确认当前镜像中 PLE 卸载开关默认已开启还是需显式传 `--ple-offload-embedding`（严禁加 `--no-ple-offload-embedding`，否则 56 GiB 权重会塞爆 48 GB 显存）；
> 2. **严禁**添加 `--disable-radix-cache`，必须保留 `MambaRadixCache` 以命中固定工具 Schema 前缀；
> 3. **严禁**在 RTX 4090（`SM89`）上添加 `--qsa-indexer-dtype fp8_e4m3`；
> 4. 若后续实测 `RadixArk/Qwen4-35B-A3B-Dflash2` 在 4090 上对 JSON 工具调用吞吐高于 `NEXTN`，可在 S1 对比基准后通过配置项切换。

### 4.2 保障“常规工具 < 1s、轻量规划 < 2s”的 4 项服务端调用规范

| 规范项 | 具体约定 | 实测/预期收益 |
|---|---|---|
| **1. `reasoning_effort` 动态分档** | 客户端请求体默认传 `chat_template_kwargs: {"reasoning_effort": "off"}`（等价 `enable_thinking=False`）；仅当任务含多步复合约束或上次工具失败重试时自动升档为 `"low"`；异常深度诊断才用 `"high"` | `off` 档常规工具输出 40–80 tok，总延迟 **0.35s – 0.65s**；`low` 档 **1.0s – 1.6s** |
| **2. 采样参数分档对齐官方基线** | `off`（工具调用）：`temperature=0.2`（或 `0.7` 以内的稳定值，S1 实测 JSON 合规率后定格）、`top_p=0.80`、`top_k=20`、`presence_penalty=1.0~1.5`；`low/high`（思考模式）：`temperature=1.0`、`top_p=0.95`、`top_k=20`、`presence_penalty=0.0` | 避免重复循环与语言混杂，同时保证 JSON 参数确定性 |
| **3. 字节级前缀稳定规范** | 约定所有发往 `:8001` 的请求严格按 `[Immutable System Prompt + 排序固定的 Tool Schemas]` → `[会话摘要]` → `[当前帧 + 实时遥测 + 新意图]` 排布 | 确保 `MambaRadixCache` 稳定命中，增量 TTFT 从 ~500 ms 压至 **~60 – 250 ms** |
| **4. 抢占取消与截断异常处理** | 支持流式 `stream=true` 并解析 SGLang 原生 `tool_calls` 增量；遇到 `incomplete_tool_call` 错误（Qwen4 parser 截断保护）由客户端带增大 `max_tokens` 重试一次；发生用户打断或急停时立即调用 `POST /abort_request` 携带 `rid` 释放 4090 计算槽位 | 避免无效长生成阻塞下一条用户指令 |

---

## 5. 服务三开发设计：轻量服务端门户 `server-gateway`（`:8080`）

不把 `8000` 和 `8001` 直接裸露给整个局域网，在 4×4090 上配套开发一个极薄的无状态网关进程 `server-gateway`（推荐 **Rust `axum` + `tokio-tungstenite`** 或轻量 **Python `FastAPI/uvicorn`**；单进程 `< 50 MB` 内存，延迟增量 `< 1 ms`）。

### 5.1 核心职责清单

| 功能模块 | 路由 / 能力 | 设计要求 |
|---|---|---|
| **统一鉴权与访问控制** | 所有外部请求（含 WS 握手） | 校验 `Authorization: Bearer <token>`（密钥仅从环境变量或 `0600` 文件加载）+ 可选局域网 CIDR 白名单（默认仅放行机器人网段） |
| **全双工 WS 零缓冲透传** | `WS /v1/realtime` → `127.0.0.1:8000/v1/realtime` | 严禁缓冲音频/图像帧；记录会话连接/断开与 `unit_done` 统计；支持对下游 `<delegate>` 做可选事件规范化，同时保留透传开关以便无缝升级 `MiniCPM-o 5.5` |
| **后端 LLM 代理与中止关联** | `POST /v1/chat/completions` → `:8001`<br>`POST /v1/llm/abort` → `:8001/abort_request` | 为每个推理请求强制注入可追踪 `rid`（来自机器人 `request_id`/`run_epoch`）；**客户端 SSE 异常断连时，网关自动向 `:8001/abort_request` 补发一次中止**，防止机器人断网后 4090 空跑长思考 |
| **统一聚合健康与遥测** | `GET /healthz`（对外只读）<br>`GET /metrics`（Prometheus 可选） | 每 2s 内部轮询 `:8000/v1/realtime/capabilities`、`:8001/health` 与 `nvidia-smi`（NVML），输出结构化 JSON 供机器人端 `control-core` / `console-web` 状态栏直接展示（含每卡显存/温度/利用率、全双工在线数、Qwen4 队列深度与最近 TTFT/报错原文） |
| **（可选）GPU 3 远程 VLM 代理** | `POST /v1/vision/detect` → `:8002` | 当 GPU 3 启用远程 VLM 识物服务时，供节点 1 `yolo-runner`（`remote_vlm_async`）复用同一套鉴权与监控入口 |

### 5.2 `/healthz` 返回 Schema 约定（供机器人端 `console-web` 消费）

```json
{
  "schema": "embodied.server4090.health/v1",
  "ok": true,
  "timestamp_ms": 1798428600000,
  "duplex_frontend": {
    "ready": true,
    "engine": "sglang-omni",
    "model": "openbmb/MiniCPM-o-4_5",
    "native_full_duplex": true,
    "active_sessions": 1,
    "max_sessions": 1,
    "last_error": null
  },
  "backend_llm": {
    "ready": true,
    "engine": "sglang",
    "model": "Qwen/Qwen4-35B-A3B-FP8",
    "tp_size": 2,
    "speculative": "NEXTN",
    "in_flight_requests": 0,
    "last_ttft_ms": 142.5,
    "last_error": null
  },
  "gpus": [
    {"index": 0, "role": "duplex_frontend", "mem_used_mb": 19420, "mem_total_mb": 24564, "util_pct": 18, "temp_c": 54},
    {"index": 1, "role": "backend_llm_tp0", "mem_used_mb": 21800, "mem_total_mb": 24564, "util_pct": 0, "temp_c": 46},
    {"index": 2, "role": "backend_llm_tp1", "mem_used_mb": 21780, "mem_total_mb": 24564, "util_pct": 0, "temp_c": 47},
    {"index": 3, "role": "spare", "mem_used_mb": 12, "mem_total_mb": 24564, "util_pct": 0, "temp_c": 38}
  ],
  "host_ram": {"used_gb": 28.4, "total_gb": 128.0}
}
```

---

## 6. 服务端目录规划、运维编排与故障降级

### 6.1 推荐代码与部署目录结构

```text
deploy/server-4090/
├── README.md                       # 4×4090 环境要求、PCIe 拓扑核验、启停与排障手册
├── manage.py                       # 统一启停/健康检查脚本 (start/stop/status/logs/restart-{duplex,llm,gateway})
├── docker-compose.example.yaml     # 容器化部署参考（双容器 sglang-omni + sglang:qwen4 + gateway）
├── config/
│   ├── gateway.example.yaml        # 监听地址、上游端口、白名单 CIDR、token 环境变量名（零密钥）
│   ├── minicpm_o_4090.yaml         # GPU 0 sglang-omni 4090 24GB 专用配置
│   └── duplex_system_prompt.md     # 具身全双工前端角色与极简委派协议提示词
└── scripts/
    ├── check_hardware.sh           # 一键检查 4×4090 驱动/CUDA/PCIe 拓扑/宿主机 RAM/显存
    ├── bench_qwen4_tools.py        # 模拟机器人 20 个工具 Schema + 1 帧图，压测 off/low 延迟与缓存命中率
    └── bench_duplex_ws.py          # 模拟 16kHz PCM + 1Hz 图像 + 中途打断/answer_call 回注端到端压测
```

### 6.2 故障隔离与优雅降级矩阵

| 故障场景 | 服务端行为 | 机器人端（节点 1）期望反应 |
|---|---|---|
| **GPU 0 `sglang-omni` 崩溃或重启** | `server-gateway` 返回 `503` 并更新 `/healthz` 中 `duplex_frontend.ready=false`；不影响 GPU 1–2 | 机器人端 `crates/agent` 全双工 WS 断开并告警，**不影响 `classic` 标准路线继续工作**；在途 VLN/运控若无新指令按既有超时/安全盾处理，本机急停 100% 有效 |
| **GPU 1–2 `Qwen4-35B-A3B` OOM 或超时** | `server-gateway` 返回明确错误码并中止在途 `rid`；不影响 GPU 0 持续语音交互 | 全双工前端收到 `answer_call` 失败回注后口语告知用户“后台规划暂时不可用”，机器人不乱发动作 |
| **机器人端 Wi-Fi 瞬间断连** | `server-gateway` 检测到 SSE/WS 断开后自动向 `:8001/abort_request` 清理残留计算、释放 `:8000` 会话显存 | 机器人板本机 `navi-core` 与 `robot-runtime` 独立保底停稳；网络恢复后 `crates/agent` 自动重连 WS 并携带记忆摘要恢复上下文 |
| **宿主机内存逼近阈值** | `/healthz` 显式上报 `host_ram` 告警，不静默触发系统 OOM Killer 杀进程 | 控制台状态栏红标告警，运维及时核查 PLE 与进程占用 |

### 6.3 日志与可观测性

- 三个子服务日志独立落盘至 `/var/log/embodied_edge_server/`（或配置目录），按日轮转：
  - `duplex_sessions.jsonl`：会话起止、`unit_lag_ms`、`first_audio_ms`、`truncate` 次数、`answer_call` 延迟；
  - `qwen4_requests.jsonl`：`rid`、`reasoning_effort`、输入/输出 token 数、是否命中前缀缓存、TTFT、总耗时、`tool_calls` 名称列表、是否被 `/abort_request` 中止；
  - `gateway_access.jsonl`：鉴权结果、客户端 IP、错误码与原始报错（**严禁记录 Bearer Token、音频明文或未脱敏敏感载荷**）。

---

## 7. 实机部署前待确认项（S0 核验清单）

1. **4×4090 服务器物理环境**：CUDA 驱动版本、Docker / `nvidia-container-toolkit` 版本、宿主机物理内存大小（确认 ≥ 64 GB）、`nvidia-smi topo -m` PCIe 互联拓扑（确认哪两张卡做 `TP=2` 最优）。
2. **网络条件**：机器人本体板到 4×4090 服务器的局域网物理链路（有线/Wi-Fi 6）、实测往返 RTT 与端口防火墙策略（放行 `:8080`）。
3. **模型权重准备**：本地高速盘（NVMe）预下载 `openbmb/MiniCPM-o-4_5`（~18 GB）与 `Qwen/Qwen4-35B-A3B-FP8`（~56 GB），核算预留磁盘空间 ≥ 150 GB（含镜像与未来 `MiniCPM-o 5.5`）。
4. **`Qwen4-35B-A3B-FP8` 在 2×4090 上精确显存阈值与投机算法对比**：实测 `--mem-fraction-static`（从 `0.78` 到 `0.85` 摸底）及 `NEXTN` vs `DFlash2` 在机器人工具 JSON 场景下的真实 TTFT、Decode TPS 与接受率。

---

## 8. 分阶段实施与验收里程碑（S0 → S5）

严格区分**硬件摸底**、**单服务基准**、**跨机联调**与**长稳压测**，不以估算替代实测：

| 阶段 | 核心交付 | 验收门槛（实测证据） |
|---|---|---|
| **S0：4×4090 硬件与环境体检** | 运行 `check_hardware.sh`；选定 `TP=2` 最佳双卡槽位；拉齐 `lmsysorg/sglang:qwen4` 与 `sglang-omni` 环境；完成权重离线落盘 | 记录完整 `nvidia-smi topo -m`、RAM、驱动版本与权重 SHA256 清单 |
| **S1：GPU 1–2 `Qwen4-35B-A3B-FP8` 部署与压测** | 跑通 `TP=2` + PLE 卸载 + `MambaRadixCache` + `NEXTN` MTP + `tool-call-parser qwen4`；执行 `bench_qwen4_tools.py`（固定 20 个机器人工具 Schema + 1 帧 640×480 图） | 实测并记录：① 稳态显存与宿主机 RAM；② `reasoning_effort="off"` P50/P95 延迟（目标 `< 1.0s`）与 JSON 工具调用准确率；③ `low` 档 P50/P95（目标 `< 2.0s`）；④ `POST /abort_request` 抢占生效耗时 |
| **S2：GPU 0 `sglang-omni` `MiniCPM-o 4.5` 全双工部署** | 按 24 GB 4090 配方跑通 `--variant session --enable-realtime`；执行 `bench_duplex_ws.py` 压测持续 10 分钟音视频流 | 实测并记录：① `first_audio_ms` 与 `unit_lag_ms` P50/P95；② 10 分钟滑窗（8000/6000）显存曲线无泄漏；③ `truncate(audio_end_ms)` 打断回滚与 `answer_call` 空闲播报无乱序 |
| **S3：`server-gateway` 与委派 Prompt 落地** | 实现 `:8080` 鉴权、WS 零缓冲透传、断连自动 `/abort_request`、`/healthz` 聚合与 `duplex_system_prompt.md` 联调；落地 `deploy/server-4090/manage.py` | ① 无 Token 请求返回 `401`；② 客户端强杀后 1 秒内验证后端 `rid` 被中止；③ 常见 30 条机器人语音指令中，闲聊直答与任务委派分类准确、不读出内部标签 |
| **S4：三节点联调（4×4090 + AGX Orin + 机器人板）** | 对接节点 1 `crates/agent/src/duplex/`（全双工路线）与节点 2 `vln-runner`（`dry_run` 只读模式） | 端到端实测语音下达导航/查询任务 → 前端即时口语响应 → 后台 `Qwen4` 2 秒内出工具 → 进度经 `answer_call` 播报 → 喊停 L0 `<10ms` 抢占并回滚前端播报 |
| **S5：长稳压测与 `MiniCPM-o 5.5` 升级预演** | 连续 2 小时高交互强度稳定性压测（含网络拔插模拟）；编写 `MiniCPM-o 5.5` 权重接入替换检查单 | 无 OOM、无孤儿会话泄漏、GPU 温度受控、断网恢复后全链路自动回正 |
