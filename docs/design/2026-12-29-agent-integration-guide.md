# EmbodiedDive 4× RTX 4090 服务端 Agent 对接开发文档（v1）

> **适用对象**：节点 1 机器人端 `crates/agent`（Rust）、具身仿真/测试客户端（Python）及控制台前端开发者  
> **对齐版本**：`video-agent-gateway v0.1.0`（纯 Rust，已落地并实机验证） + `SGLang 1.0.1` + `Qwen/Qwen4-35B-A3B-FP8`（`TP=4`）  
> **关联文档与源码**：
> - 架构主设计：[2026-12-28-4090-streaming-video-agent-server-design.md](2026-12-28-4090-streaming-video-agent-server-design.md)
> - 协议定义源码：[services/video-agent-gateway/src/protocol.rs](../../services/video-agent-gateway/src/protocol.rs) · [lib.rs](../../services/video-agent-gateway/src/lib.rs) · [prefill_scheduler.rs](../../services/video-agent-gateway/src/prefill_scheduler.rs)
> - 机器可读 Schema：[robot-tools.v1.json](../../contracts/schemas/robot-tools.v1.json) · [video-session-events.v1.schema.json](../../contracts/schemas/video-session-events.v1.schema.json) · [healthz.v1.schema.json](../../contracts/schemas/healthz.v1.schema.json)
> - 现成参考客户端：[tools/video_agent_sim_cli.py](../../tools/video_agent_sim_cli.py) · [tools/mac_2048_client/](../../tools/mac_2048_client/)

---

## 1. 系统边界、接入地址与安全鉴权

### 1.1 职责边界红线
- **服务端零硬件控制权**：4× RTX 4090 服务端只消费视频帧流、文字任务/纠偏与执行回执，只产出结构化 `tool.call` / `watch.alert` / `task.completed` 建议；**所有物理动作必须经由节点 1 本机安全门禁（L0 `<10 ms` 急停 / `control-core` / `navi-core`）校验后执行**。
- **单向内部隔离**：底层 SGLang `:8001` 仅存在于 Docker 内网 `embodied-net`，**严禁也不可能直连**；一切 Agent 流量统一接入 `video-agent-gateway`。

### 1.2 服务端接入端点

| 环境 | 基础地址 | 核心 WS 端点 | 兼容 HTTP / 遥测端点 |
|---|---|---|---|
| **公网（当前已部署，frpc 映射）** | `http://1.94.0.106:31234` | `ws://1.94.0.106:31234/v1/video-agent/session` | `/healthz` · `/v1/chat/completions` · `/v1/llm/abort` |
| **局域网（同网段机器人推荐）** | `http://192.168.3.239:31234` | `ws://192.168.3.239:31234/v1/video-agent/session` | `/healthz` · `/v1/chat/completions` · `/v1/llm/abort` |
| **宿主机本机** | `http://127.0.0.1:31234` | `ws://127.0.0.1:31234/v1/video-agent/session` | `/healthz` · `/v1/chat/completions` · `/v1/llm/abort` |

### 1.3 鉴权与网络白名单（对应 `src/auth.rs`）
1. **CIDR 白名单**：网关对每个连接提取来源 IP（IPv4-mapped IPv6 会自动归一化为 IPv4），未命中 `auth.allowed_cidrs` 直接返回 **`403 Forbidden`**（JSON `{"error":{"code":"FORBIDDEN","message":"..."}}`）。
2. **Bearer Token（常量时间比对）**：除 `GET /healthz`（默认 `healthz_require_auth: false`）外，所有 HTTP 与 WebSocket 握手请求**必须**携带请求头：
   ```http
   Authorization: Bearer <GATEWAY_BEARER_TOKEN>
   ```
   大小写兼容 `Bearer ` / `bearer `；缺失或错误返回 **`401 Unauthorized`**。Token 保存在服务端 `0600` 权限文件 [deploy/server-4090/.env](../../deploy/server-4090/.env) 中，严禁硬编码到客户端代码或日志中。
3. **浏览器前端注意**：浏览器原生 `new WebSocket(url)` 无法附加自定义 `Authorization` 请求头；Web 控制台接入请使用本地/后端轻量代理注入该请求头（参见 [tools/mac_2048_client/app.py](../../tools/mac_2048_client/app.py)）。

---

## 2. 核心协议：`WS /v1/video-agent/session`

同一条 WebSocket 连接上多路复用 **Binary Frame（实时视频帧流）** 与 **Text JSON Frame（控制、工具调用与指标）**。

### 2.1 完整交互时序

```mermaid
sequenceDiagram
  autonumber
  participant Agent as "Agent 客户端 (节点 1 / 仿真端)"
  participant GW as "video-agent-gateway (:31234)"
  participant SGL as "SGLang Qwen4 TP=4 (内网 :8001)"

  Agent->>GW: WS Upgrade (Authorization: Bearer <token>)
  Agent->>GW: Text JSON: task.start (session_id, robot_id, goal, tools?)
  GW-->>Agent: Text JSON: session.ready (epoch_id=1, 水位参数, tools_count)

  Note over Agent,SGL: 首步推帧并触发首次决策
  Agent->>GW: Binary Frame: 32B EDVF Header (flags=0x03) + JPEG
  Agent->>GW: Text JSON: tool.result (call_id="", ok=true, request_decision=true)
  GW->>SGL: POST /generate (stream=true)
  SGL-->>GW: 流式输出工具调用 (JSON / XML / Pythonic)
  GW-->>Agent: Text JSON: tool.call #1 (call_id, name, arguments, metrics)

  Note over Agent,SGL: 动作执行期：边动边推流，后台异步 Prefill-Warm
  loop 2-5 Hz 摄像头采集
    Agent->>GW: Binary Frame: 32B EDVF Header + JPEG
    GW->>GW: 灰度 MSE 帧差 + 位姿去重 + SIMD 缩放写 /dev/shm
    GW->>SGL: 满2帧或350ms -> POST /generate (max_new_tokens=0)
  end

  Note over Agent,SGL: 动作完成：发尾帧 + tool.result -> 亚秒决策
  Agent->>GW: Binary Frame: 尾帧 (flags=0x02 ACTION_END) + JPEG
  Agent->>GW: Text JSON: tool.result (call_id=#1, ok=true, result, telemetry)
  opt 触达 Epoch 水位 (20k tok / 25步 / 50帧)
    GW->>SGL: 生成 150-250 字摘要 + 清理旧 /dev/shm 帧
    GW-->>Agent: Text JSON: epoch.rolled
  end
  GW->>SGL: POST /generate (严格前缀延续, MambaRadixCache 命中 80-97%)
  GW-->>Agent: Text JSON: tool.call #2 (或 task.completed)

  Note over Agent,SGL: 随时文字纠偏或 L0 急停
  Agent->>GW: Text JSON: task.steer (preempt=true) 或 session.abort
  GW->>SGL: POST /abort_request (~20ms 释放 4090 计算槽位)
```

---

### 2.2 上行 Binary Frame：固定 32 字节小端 `EDVF` 视频帧头

每帧 Binary WebSocket 消息必须由 **32 字节小端序定长帧头** 紧接 **原始 JPEG 字节流（以 `0xFF 0xD8` 开头）** 构成（最小合法包长度 34 字节；违反将收到 `INVALID_FRAME_HEADER` 错误事件）。

| 偏移 (Byte) | 长度 | 小端类型 | 字段名 | 约束与语义（对应 `protocol.rs`） |
|---:|---:|---|---|---|
| `0..4` | 4 | `[u8; 4]` | `magic` | 固定魔数 `b"EDVF"`（`0x45 0x44 0x56 0x46`） |
| `4` | 1 | `u8` | `version` | 协议版本，当前必须为 `1` |
| `5` | 1 | `u8` | `profile` | 目标缩放档位：`0`=`384×288`（108 tok，极速巡航）、`1`=`512×384`（192 tok，默认通用）、`2`=`640×480`（300 tok，特写 ROI） |
| `6..8` | 2 | `u16` | `cam_id` | 摄像头编号（如 `0`=头摄，`1`=腕摄） |
| `8..16` | 8 | `u64` | `ts_ms` | 帧采集毫秒时间戳 |
| `16..20` | 4 | `f32` | `pose_x` | 机器人当前里程计 X（米） |
| `20..24` | 4 | `f32` | `pose_y` | 机器人当前里程计 Y（米） |
| `24..28` | 4 | `f32` | `pose_yaw` | 航向角 Yaw（度，按 `±180°` 环形差计算） |
| `28..32` | 4 | `u32` | `flags` | 位掩码：`0x01`=`FLAG_FORCE_KEYFRAME`（强制保留，跳过静止去重）；`0x02`=`FLAG_ACTION_END_FRAME`（动作尾帧，跳过静止去重并立即封包微批） |
| `32..` | N | `[u8]` | `jpeg_bytes` | 原始 JPEG 数据（若与 `profile` 尺寸一致，服务端跳过重编码直接零拷贝写入 `/dev/shm`） |

#### 服务端帧去重与微批触发规则（客户端调优参考）
- **静止去重**（`microbatch.rs`）：未置位 `0x01`/`0x02` 时，若与上一保留帧的 64×48 灰度 MSE `< 12.0` **且** 平面位移 `< 0.03 m` **且** 航向角变化 `< 2.0°`，网关静默丢弃该冗余帧（不污染上下文、不触发无效预热）。
- **微批异步预热触发（三选一）**：① 累积关键帧满 `2` 帧；② 首帧缓冲满 `350 ms`；③ 收到 `FLAG_ACTION_END_FRAME (0x02)` 帧。
- **最佳实践**：
  - 机器人移动期间按 `2–5 Hz` 持续发送普通帧（`flags=0`），并填写真实里程计 `pose_x/y/yaw`；
  - 动作刚结束或画面发生关键交互变化时，紧接 `tool.result` 前发送一帧带 `flags = 0x01 | 0x02` 的关键尾帧。

#### Rust 打包示例（可直接复用 `protocol.rs` 布局）
```rust
pub const FRAME_MAGIC: [u8; 4] = *b"EDVF";
pub const FLAG_FORCE_KEYFRAME: u32 = 0x01;
pub const FLAG_ACTION_END_FRAME: u32 = 0x02;

pub fn pack_edvf(
    profile: u8, // 0=384x288, 1=512x384, 2=640x480
    cam_id: u16,
    ts_ms: u64,
    pose_x: f32,
    pose_y: f32,
    pose_yaw_deg: f32,
    flags: u32,
    jpeg_bytes: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(32 + jpeg_bytes.len());
    out.extend_from_slice(&FRAME_MAGIC);
    out.push(1u8); // version
    out.push(profile);
    out.extend_from_slice(&cam_id.to_le_bytes());
    out.extend_from_slice(&ts_ms.to_le_bytes());
    out.extend_from_slice(&pose_x.to_le_bytes());
    out.extend_from_slice(&pose_y.to_le_bytes());
    out.extend_from_slice(&pose_yaw_deg.to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(jpeg_bytes);
    out
}
```

#### Python 打包示例
```python
import struct, time

def pack_edvf(jpeg_bytes: bytes, profile: int = 1, cam_id: int = 0,
              pose_x: float = 0.0, pose_y: float = 0.0, pose_yaw: float = 0.0,
              flags: int = 0) -> bytes:
    header = struct.pack(
        "<4sBBHQfffI",
        b"EDVF", 1, profile, cam_id, int(time.time() * 1000),
        pose_x, pose_y, pose_yaw, flags,
    )
    return header + jpeg_bytes
```

---

### 2.3 上行 Text JSON 事件（客户端 → 服务端，`ClientEvent`）

所有控制事件按 `"type"` 字段分发（对应 `src/protocol.rs`）：

#### 1. `task.start`（建连后必须首先发送）
```json
{
  "type": "task.start",
  "session_id": "robot01-20261229-001",
  "robot_id": "robot-01",
  "goal": "请先环视客厅定位茶几上的蓝色水杯，抓取并放到厨房操作台后返回待命点。",
  "tools": null,
  "watch_while_acting": false,
  "evict_previous": true,
  "reasoning_effort": "off",
  "resolution_profile": "default"
}
```
| 字段 | 必填 | 默认值 | 说明 |
|---|---:|---|---|
| `session_id` | 是 | — | 全局唯一会话 ID（同时作为 `/dev/shm/embodied_dive/<session_id>` 目录名，非字母数字字符会被替换为 `_`） |
| `robot_id` | 否 | `"default-robot"` | 机器人标识，用于单机独占锁 |
| `goal` | 是 | — | 自然语言任务目标 |
| `tools` | 否 | 服务端默认 20 工具 | OpenAI `function` 工具数组；省略或为空数组时自动使用 [robot-tools.v1.json](../../contracts/schemas/robot-tools.v1.json)；服务端会自动按 `function.name` 字典序排序 |
| `watch_while_acting` | 否 | `false` | 开启后，长动作期间每 `900 ms` 自动对最新预热帧做一次轻量安全巡检（`max_new_tokens=64`），遇风险推送 `watch.alert` |
| `evict_previous` | 否 | `true` | 为 `true` 时，同一 `robot_id` 发起新会话将自动抢占旧连接（向旧连接发 `SESSION_EVICTED` 并中止在途推理）；为 `false` 时新连接将被拒 |
| `reasoning_effort` | 否 | `"off"` | 会话默认思考档位：`"off"` / `"low"` / `"high"` / `"xhigh"` |
| `resolution_profile` | 否 | `"default"` | 默认画面档位：`"cruise"` (`384×288`) / `"default"` (`512×384`) / `"roi_hd"` (`640×480`) |

#### 2. `tool.result`（回报工具执行结果 / 触发下一轮决策）
```json
{
  "type": "tool.result",
  "call_id": "call_e1_s001",
  "ok": true,
  "result": { "detections": [{ "object_id": "blue_cup_01", "dist_m": 2.1 }] },
  "telemetry": { "pose": [1.1, 0.3, -12.0], "holding": null },
  "request_decision": true,
  "reasoning_effort": "off"
}
```
- **首步启动技巧**：收到 `session.ready` 并发送完初始帧后，发送一次 `call_id: ""`, `ok: true`, `result: {}`, `request_decision: true` 即可触发第 1 步 `tool.call`（当 `call_id` 为空或 `step == 0` 时，网关不会插入孤立的 `tool` 角色消息）。
- **自动失败升级**：若连续 `2` 次收到 `ok: false` 且未显式指定 `reasoning_effort`，网关会自动临时切换至 `reasoning_effort: "low"` 辅助重规划。
- **`request_decision: false`**：仅将工具结果写入轨迹，暂不发起推理（适用于多工具批量回执场景）。

#### 3. `task.steer`（用户随时文字纠偏 / 抢占重规划）
```json
{
  "type": "task.steer",
  "text": "别拿蓝色杯子了，改拿旁边红色那个",
  "preempt": true,
  "reasoning_effort": "off"
}
```
- `preempt` 默认 `true`：若有在途决策或预热请求，立即在 ~20 ms 内向 SGLang 发 `/abort_request` 掐断旧推理，将纠偏文本以最高优先级追加到当前轨迹并立刻重新决策。

#### 4. `session.abort`（急停 / L0 安全中断）
```json
{
  "type": "session.abort",
  "reason": "l0_estop"
}
```
- 立即向 SGLang 发送 `/abort_request` 中止全部在途推理与预热，清空待发微批缓冲并将当前会话置为暂停（停止 Watch-While-Acting 巡检），回发 `{"type":"error","code":"ABORTED","recoverable":true}`。后续收到新的 `tool.result` 或 `task.steer` 会自动解除暂停。

#### 5. `ping`（应用层保活）
```json
{ "type": "ping", "ts_ms": 1798524598000 }
```
服务端立即回复 `{"type":"pong","ts_ms":1798524598000}`。

---

### 2.4 下行 Text JSON 事件（服务端 → 客户端，`ServerEvent`）

#### 1. `session.ready`
```json
{
  "type": "session.ready",
  "session_id": "robot01-20261229-001",
  "epoch_id": 1,
  "resolution_profile": "default",
  "epoch_token_watermark": 20000,
  "epoch_step_watermark": 25,
  "epoch_frame_watermark": 50,
  "watch_while_acting": false,
  "tools_count": 20
}
```

#### 2. `tool.call`（核心动作指令）
```json
{
  "type": "tool.call",
  "call_id": "call_e1_s002",
  "step": 2,
  "name": "approach_object",
  "arguments": { "object_id": "blue_cup_01", "standoff_m": 0.42 },
  "reasoning_effort": "off",
  "syntax": "pythonic",
  "metrics": {
    "warm_ms": 265.4,
    "ttft_ms": 281.7,
    "total_ms": 402.1,
    "prompt_tokens": 2859,
    "cached_tokens": 2304,
    "completion_tokens": 14,
    "cache_hit_pct": 80.6
  }
}
```
- `syntax` 表示本次模型原始输出命中了三语法安全解析器的哪一分支（`json_tag` / `xml_function` / `pythonic`），`arguments` 已标准化为 JSON Object 并通过 `required` 必填参数校验。
- `metrics.warm_ms`：本次决策前最近一次异步预热耗时（若本步前未触发独立预热则为 `null`）。

#### 3. `watch.alert`（Watch-While-Acting 过程抢占/预警）
```json
{
  "type": "watch.alert",
  "step": 5,
  "action": "preempt_tool",
  "call_id": "watch_e1_s005",
  "name": "stop_motion",
  "arguments": { "reason": "前方走廊左侧出现移动障碍物" },
  "message": "Watch-While-Acting triggered corrective tool call",
  "metrics": { "...": "..." }
}
```
- `action == "preempt_tool"` 时携带已校验的 `name`/`arguments`（通常为 `stop_motion` 或 `avoid_obstacle`），节点 1 应立即评估并打断当前长动作；`action == "advisory"` 时仅作为非工具提示信息展示。

#### 4. `task.completed`（任务完结）
当模型调用工具名 `finish_task` 时，网关自动将其转换为标准完结事件而非普通 `tool.call`：
```json
{
  "type": "task.completed",
  "session_id": "robot01-20261229-001",
  "step": 12,
  "call_id": "call_e1_s012",
  "summary": "已将茶几上的蓝色水杯稳妥放置到厨房操作台并返回待命点。",
  "metrics": { "...": "..." }
}
```

#### 5. `epoch.rolled`（超长程上下文自动滚动压缩）
当上下文达到任一水位（`last_prompt_tokens >= 20000`、`steps_in_epoch >= 25` 或 `frames_in_epoch >= 50`）且处于动作间隙时自动触发，**客户端无需额外干预**，仅记录日志/UI 提示即可：
```json
{
  "type": "epoch.rolled",
  "session_id": "robot01-20261229-001",
  "old_epoch_id": 1,
  "new_epoch_id": 2,
  "summary": "已完成客厅定位与抓取蓝色水杯，当前位于走廊中段，下一步前往厨房操作台。",
  "cleaned_frames": 49
}
```
> 滚动后服务端会保留最新 1 帧关键帧并立即释放旧 Epoch 的 `/dev/shm` 帧文件。

#### 6. `error`（结构化错误码与客户端应对矩阵）
```json
{ "type": "error", "code": "TOOL_PARSE_FAILED", "message": "...", "recoverable": true }
```

| `code` | `recoverable` | 含义 | Agent 推荐处理 |
|---|---:|---|---|
| `BAD_REQUEST` | `true` | JSON 控制帧格式非法 | 检查客户端序列化格式 |
| `INVALID_FRAME_HEADER` | `true` | 32B `EDVF` 帧头校验失败或非合法 JPEG | 检查小端序、`magic`、`version=1` 与 JPEG 编码 |
| `SESSION_NOT_STARTED` | `true` | 未发 `task.start` 就发了视频帧或 `tool.result` | 先发 `task.start` 并等待 `session.ready` |
| `SESSION_EVICTED` | `false` | 同一 `robot_id` 被新连接抢占（或 `evict_previous=false` 冲突） | 停止旧连接，不要盲目死循环重连 |
| `UPSTREAM_UNAVAILABLE` | `true` | SGLang 推理后端暂时不可达或重启中 | 机器人保持安全静止，轮询 `/healthz` 待恢复后重试 |
| `TOOL_PARSE_FAILED` | `true` | 模型连续两次（含服务端自动格式纠偏重试）输出未通过工具 Schema 校验 | 携带 `reasoning_effort: "low"` 重发 `tool.result` 或转人工接管 |
| `ABORTED` | `true` | 响应 `session.abort` 确认中止成功 | 本机 L0 安全停稳后按需发送新指令恢复 |
| `INTERNAL_ERROR` | `true` | 网关内部异常（如 `/dev/shm` 写入失败） | 记录告警并检查 `/healthz` 状态 |

---

## 3. 兼容 HTTP 接口与只读遥测

### 3.1 `GET /healthz`（`embodied.server4090.health/v1`）
- **特点**：后台每 2 秒无锁采样（`nvml-wrapper` 直读 `libnvidia-ml.so.1` + `/proc/meminfo` + `statvfs(/dev/shm)` + `:8001/health`），读取响应 `< 0.2 ms`。
- **HTTP 状态码**：`backend_llm.healthy == true` 返回 `200 OK`；上游不可用返回 `503 Service Unavailable`（同样附带完整 JSON 体）。
- **核心判断字段**：
  - `status`：`"ok"` | `"degraded"` | `"unhealthy"`
  - `backend_llm.healthy`：推理引擎是否就绪
  - `gpus[]`：4 张 RTX 4090 的 `memory_used_mib` / `memory_total_mib` / `utilization_gpu_pct` / `temperature_c` / `power_w`
  - `warnings`：`shm_warning`（`/dev/shm` 接近 8 GiB 配额）、`upstream_unavailable`、`nvml_unavailable`

### 3.2 `POST /v1/chat/completions`（OpenAI 兼容透传代理）
- 需带 `Authorization: Bearer <token>`，请求体与响应体完全兼容 OpenAI Chat Completions（支持 `stream: true` SSE 与非流式）。
- 网关会自动注入唯一 `rid` 并在响应头返回 `x-embodied-rid`；**若客户端在 SSE 期间提前断开连接，网关通过 RAII `InFlightGuard` 自动在 ~20 ms 内向 SGLang 补发 `/abort_request`**，杜绝 GPU 孤儿槽位泄漏。

### 3.3 `POST /v1/llm/abort`（显式中止在途推理）
```bash
curl -X POST http://1.94.0.106:31234/v1/llm/abort \
  -H "Authorization: Bearer ${GATEWAY_BEARER_TOKEN}" \
  -H "Content-Type: application/json" \
  -d '{"rid": "chat_xxx"}'
```

---

## 4. 工具集与推理档位集成最佳实践

### 4.1 标准 20 具身机器人工具集（默认）
当 `task.start` 省略 `tools` 时，服务端自动加载 [contracts/schemas/robot-tools.v1.json](../../contracts/schemas/robot-tools.v1.json)（已严格按名称排序）：
- **移动与导航**：`navigate_to`、`move_relative`、`set_speed_limit`、`avoid_obstacle`、`open_door`、`stop_motion`
- **视觉与地图**：`rotate_head`、`detect_objects`、`inspect_roi`、`query_semantic_map`、`check_surface_clearance`
- **操作与状态**：`approach_object`、`pick_object`、`verify_grasp`、`retract_arm`、`place_object`、`get_robot_pose`、`get_battery_status`
- **协同与完结**：`request_human_help`、`finish_task`

### 4.2 自定义工具集接入规范（如 2048、机械臂专用场景）
1. 传给 `task.start.tools` 的工具 Schema 遵循标准 OpenAI `{"type":"function","function":{"name","description","parameters"}}` 格式；网关会自动按 `function.name` 字典序排序并构造不可变 KV 前缀。
2. 服务端会严格校验 `parameters.required` 必填项（不允许缺失或为 `null`）；如允许缺省的参数请勿放入 `required`。
3. 若希望服务端自动产出 `task.completed` 事件，请在自定义工具集中包含 `finish_task(summary: string)`。

### 4.3 分辨率与思考档位建议

| 场景 | 推荐 `resolution_profile` | 推荐 `reasoning_effort` | 典型稳态延迟 |
|---|---|---|---|
| 走廊巡航 / 高频避障 / 实时小游戏 | `"cruise"` (`384×288`, 108 tok/帧) | `"off"` | ~350 – 500 ms |
| 常规桌面定位 / 抓放 / 通用任务（默认） | `"default"` (`512×384`, 192 tok/帧) | `"off"` | ~410 – 650 ms |
| 复杂多目标拆解 / 连续失败恢复 | `"default"` | `"low"` | ~1.0 – 1.8 s |
| 精细读字 / 抓取点微调（单步按需） | `"roi_hd"` (`640×480`, 300 tok/帧) | `"off"` / `"low"` | 单步按需 |

---

## 5. 最小可运行对接代码模板

### 5.1 Rust 节点 1（`crates/agent`）对接骨架
```rust
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio_tungstenite::tungstenite::{client::IntoClientRequest, http::header, Message};

pub async fn run_video_agent(ws_url: &str, token: &str, goal: &str) -> anyhow::Result<()> {
    let mut req = ws_url.into_client_request()?;
    req.headers_mut()
        .insert(header::AUTHORIZATION, format!("Bearer {token}").parse()?);

    let (mut ws, _) = tokio_tungstenite::connect_async(req).await?;

    // 1. 发送 task.start（省略 tools 即使用默认 20 机器人工具集）
    ws.send(Message::Text(
        json!({
            "type": "task.start",
            "session_id": format!("robot01-{}", chrono::Utc::now().timestamp()),
            "robot_id": "robot-01",
            "goal": goal,
            "watch_while_acting": true,
            "evict_previous": true,
            "reasoning_effort": "off",
            "resolution_profile": "default"
        })
        .to_string()
        .into(),
    ))
    .await?;

    // 2. 等待 session.ready
    if let Some(Ok(Message::Text(txt))) = ws.next().await {
        let ready: Value = serde_json::from_str(&txt)?;
        anyhow::ensure!(ready["type"] == "session.ready", "unexpected: {ready}");
    }

    // 3. 发送初始关键帧 (flags = 0x01 | 0x02) 并触发首次决策
    // let pkt = pack_edvf(1, 0, ts_ms, x, y, yaw, 0x03, &initial_jpeg);
    // ws.send(Message::Binary(pkt.into())).await?;
    ws.send(Message::Text(
        json!({
            "type": "tool.result",
            "call_id": "",
            "ok": true,
            "result": {},
            "telemetry": { "pose": [0.0, 0.0, 0.0], "holding": null },
            "request_decision": true
        })
        .to_string()
        .into(),
    ))
    .await?;

    // 4. 主闭环：处理 tool.call / watch.alert / epoch.rolled / task.completed
    while let Some(Ok(Message::Text(txt))) = ws.next().await {
        let evt: Value = serde_json::from_str(&txt)?;
        match evt["type"].as_str().unwrap_or("") {
            "tool.call" => {
                let call_id = evt["call_id"].as_str().unwrap_or("");
                let name = evt["name"].as_str().unwrap_or("");
                let args = &evt["arguments"];
                // 在节点 1 安全门禁下执行动作；执行期间后台协程以 2-5Hz 持续发送 EDVF Binary 帧！
                let (ok, exec_res, tel) = execute_tool_with_safety_guard(name, args).await;
                // 动作结束前发一帧尾帧 (flags = 0x02)，再发 tool.result 触发下一步
                ws.send(Message::Text(
                    json!({
                        "type": "tool.result",
                        "call_id": call_id,
                        "ok": ok,
                        "result": exec_res,
                        "telemetry": tel,
                        "request_decision": true
                    })
                    .to_string()
                    .into(),
                ))
                .await?;
            }
            "watch.alert" => {
                if evt["action"] == "preempt_tool" {
                    // 立即触发本机安全抢占（如 stop_motion / avoid_obstacle）
                }
            }
            "task.completed" => break,
            "epoch.rolled" => { /* 服务端已自动摘要压缩与清理帧，客户端无需处理 */ }
            "error" => {
                if evt["recoverable"] == false {
                    break;
                }
            }
            _ => {}
        }
    }
    Ok(())
}
```

### 5.2 Python 异步客户端最小模板
可直接使用仓库内的两个完整参考实现：
- 机器人模拟与终端交互：[tools/video_agent_sim_cli.py](../../tools/video_agent_sim_cli.py)
- 自定义工具（2048）实时画面闭环：[tools/mac_2048_client/smoke_test_2048.py](../../tools/mac_2048_client/smoke_test_2048.py)

---

## 6. 断网自愈与联调验收清单

### 6.1 断网 / 急停自愈规范
1. **Wi-Fi 瞬间断连**：客户端发现 WS 断开时，机器人本机应立即通过 `navi-core`/`robot-runtime` 安全停稳；服务端检测到断连后会在 ~20 ms 内自动向 SGLang 发送 `/abort_request`，并按 TTL 清理 `/dev/shm` 临时帧。
2. **重连恢复**：客户端指数退避重连后，重新发送 `task.start`（可携带更新后的任务进度与 `evict_previous: true`）+ 当前最新画面帧，即可无状态恢复执行。
3. **本机 L0 急停联动**：节点 1 触发本机 `<10 ms` 急停的同时，异步发送 `{"type":"session.abort","reason":"l0_estop"}` 释放 4090 计算资源。

### 6.2 对接联调验收 Checklist

| # | 验收项 | 验收方法 / 工具 | 预期结果 |
|---|---|---|---|
| 1 | 健康探针与 4 卡状态 | `GET http://<host>:31234/healthz` | `HTTP 200`，`status == "ok"`，`gpus.len() == 4`，`warnings` 全为 `false` |
| 2 | 鉴权防线校验 | 无 Token 请求 `/v1/llm/abort` 与 WS 握手 | 严格返回 `HTTP 401` |
| 3 | 二进制帧头与静止去重 | 连续发 2 帧相同画面（`flags=0`）+ 1 帧新画面 | 冗余帧被过滤，新帧触发 `max_new_tokens=0` 预热 |
| 4 | 工具闭环与延迟 | 跑 [benchmarks/bench_epoch_rollover.py](../../benchmarks/bench_epoch_rollover.py) 或 [tools/mac_2048_client/](../../tools/mac_2048_client/) | 常规步稳态延迟 `< 1s`，`cache_hit_pct` 稳定 `80% – 97%` |
| 5 | 随时纠偏与 20 ms 急停 | 推理中发送 `task.steer(preempt=true)` / `session.abort` | 旧推理立即中止并切入新指令 / 返回 `ABORTED` |
| 6 | 无 GPU 离线联调 | 本地启动 [tests/mocks/mock_sglang_qwen4.py](../../tests/mocks/mock_sglang_qwen4.py) 对接网关 | 无需 4090 即可跑通完整 WS 协议与 Epoch Rollover |
