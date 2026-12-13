# Policy-Runner 多模型与多算法适配架构升级设计

日期：2026-12-05。状态：架构设计稿（未实施）。本轮仅输出架构设计文档，不修改运行代码、不调整现网配置、不部署、不触发真机动作。文档中的 Trait、配置 Schema、目录结构和示例在实施并完成验证前不作为现行契约。

## 1. 背景、目标与架构边界

### 1.1 升级目标

当前 `embodied_edge` 已在 `policy-runner` 底层引入了面向终端硬件的统一推理后端（`crates/policy-runner/src/backend/`，支持 `onnx_cpu`、`onnx_cuda`、`rknn`）。本次架构升级聚焦于**推理后端之上的算法与模型适配层**，目标为：

1. **配置驱动对接多模型**：通过修改部署配置和模型包清单，即可在同一个 `policy-runner` 进程中对接不同模型、不同算法和不同终端板，避免每次换模型都改动服务入口或复制控制循环。
2. **聚焦解决 I/O 差异**：将不同算法家族（**BFM 系列**、**SuperMimic**、**MorphMimic**、现有 **BlinkMorph / Mimic Compact / Bumi** 等）的核心差异——观测构造、历史窗口、目标/条件编码、隐状态管理、动作解码与关节映射——标准化并模块化。
3. **三层解耦**：
   - 底层（**终端推理后端层**）只关心硬件板卡与执行引擎（CPU / CUDA / RKNN / 未来 TensorRT 等）；
   - 中层（**算法与模型适配层**）只关心模型结构与输入输出语义；
   - 顶层（**统一运行时与编排层**）只关心控制循环、RPC 协议、状态机、SDK 通信与审计日志。

### 1.2 必须保持的仓库与安全边界

本次升级不改变现行平台架构（见 [实际服务职责与接口](../architecture/services.md)）和核心约束：

- **单一 `policy-runner` 进程**：不按模型或算法新建独立服务进程。
- **职责隔离**：`control-core` 仍只经由本地 Unix socket 与 `policy-runner` 通信，不加载 ONNX/RKNN，不直接写 HAL；本体 SDK 差异、唯一 publisher 锁、机械目标限位、过期拒绝与停止语义继续归属 `robot-runtime`。
- **Fail-Closed 原则**：指定的 CUDA / RKNN 后端不可用时直接失败，绝不静默回退到 CPU；模型声明的必需输入源（如里程计、PICO、参考库、latent 库）缺失或张量 ABI 不匹配时直接拒绝启动或拒绝切模式，绝不伪造输入。
- **语义分离**：严格区分原始模型输出（`raw_action`）、策略请求目标（`target_q`）、SDK 实际发布目标和关节真实反馈；加载成功或推理预览不等于真机动作验收。
- **完整性校验**：所有模型文件、元数据、参考库与配置文件均经过路径受限检查（`integrity::contained`）与 SHA256 校验。

## 2. 现状盘点与核心痛点

以下基于当前仓库源码核对，整理 `crates/policy-runner/src/` 中已有的后端与模型适配现状：

| 模块 | 当前源码位置 | 推理后端接入方式 | 输入 / 输出签名 | 当前耦合点 |
| --- | --- | --- | --- | --- |
| 终端推理后端 | `backend/{mod,onnx,rknn}.rs` | `InferenceGraph`（CPU / CUDA / RKNN） | 仅支持 `1×N f32` 多输入、**单输出** | 无 `dtype`（`bool`/`i64`/`f16`）、无多维 shape、不支持多输出 |
| BlinkMorph 原图 / 拆分图 | `adapters/blinkmorph/{model,split}.rs` | 直接调用 `ort::Session` | 16 输入（含 `bool` 掩码与常量）或拆分双图 → `[1, 29]` | 绕过 `backend::InferenceGraph`，仅限 CPU |
| Mimic Compact（Q1） | `adapters/blinkmorph/compact.rs` | 接入 `backend::load_graph` | `obs_history(930)` + `goal_motion(670)`/`goal_human(2160)+heading(60)` + `ref_feedback(160)` → `[1, 29]` | 硬编码 `SOURCE_MANIFEST` 常量与 Q1 29→22 映射 |
| Bumi 40000 策略 | `adapters/bumi.rs` | 直接调用 `backend::onnx::build_session` | `obs_history(930)` + `goal_motion(670)` + `ref_feedback(160)` → `[1, 29]` | 独立复制了整套 RPC、状态机、Unix socket 客户端与日志（980 行） |
| BlinkMimic（历史） | `adapters/blinkmimic/model.rs` | 直接调用 `ort::Session` | `obs_history[1,10,78]` + `goal[1,594]` → `actions[1,22]` | 未接入统一 `service_rpc` 分发 |
| Legacy SuperMimic | `legacy/supermimic/model.rs` | 直接调用 `ort::Session` | `obs[1,1376]` → `actions[1,22]` | 独立静态契约，硬编码 iteration 与 SHA256 |

由此暴露出 4 个核心架构痛点：

1. **服务分发硬编码**：`service_rpc.rs` 通过 `if value["model_contract"] == bumi::CONTRACT` 和 `["blinkmorph-v1", "mimic-compact-ref-feedback/v1"]` 硬编码路由，无法通过配置扩展新算法。
2. **控制循环与模型 I/O 深度耦合**：`adapters/blinkmorph/service.rs`（约 4800 行）同时承担了配置校验、RPC 处理、状态机、SDK v3 客户端、起身流程、参考动作调度、PICO/RPent 逻辑、日志审计以及 BlinkMorph 专属特征拼装；`adapters/bumi.rs` 只能再复制一份。
3. **底层 `InferenceGraph` 表达能力不足**：无法承载 3D 时序张量（如 `[1, 10, 78]`）、布尔/整型输入（掩码、技能 ID）以及多输出张量（如 RNN/LSTM 隐状态 `h_out/c_out`、BFM 辅助头或双分支输出）。
4. **I/O 逻辑碎片化、不可配置**：关节重排（`perm/sign/offset`）、历史缓冲（长度、排序、展平方式）、动作缩放与限幅分散在各适配器中，换一个维度或关节顺序就必须改代码。

## 3. 目标分层架构

升级后的 `policy-runner` 内部划分为清晰的三层，每层只依赖下一层的稳定抽象：

```mermaid
flowchart TB
  subgraph L3["Layer 3: 统一运行时与编排层（与模型和硬件无关）"]
    CFG["Config Loader (v2 / v1 兼容)"]
    RPC["service_rpc (Unix Socket RPC)"]
    CORE["PolicyRuntime Core (状态机 / 控制循环 / 预热 / 审计日志)"]
    RT["RuntimeTransport (Q1 v3 / Bumi Socket / Offline Mock)"]
    INSRC["External Input Sources (Odometry / PICO / Reference / Skill)"]
  end

  subgraph L2["Layer 2: 算法与模型适配层（本次核心升级）"]
    REG["PolicyRegistry (按 family/contract 配置路由)"]
    subgraph ADAPTERS["Algorithm Adapters (实现 PolicyAdapter)"]
      A_BM["BlinkMorph / Compact"]
      A_SM["SuperMimic"]
      A_MM["MorphMimic"]
      A_BFM["BFM (Latent / FB / Zero-Shot)"]
    end
    subgraph IO["可复用 I/O 积木库 (io/)"]
      IO_OBS["JointMapper / HistoryBuffer / FrameMath"]
      IO_GOAL["MotionWindow / RefFeedback / GaitClock / Teleop / LatentZ"]
      IO_STATE["RecurrentStateStore (GRU/LSTM h,c)"]
      IO_ACT["ActionDecoder (Relative / Delta / SlotToNative)"]
    end
  end

  subgraph L1["Layer 1: 终端推理后端层（面向硬件板卡）"]
    GRAPH["InferenceGraph Trait (多输入/多输出/多 Dtype/多维 Shape)"]
    B_CPU["OnnxCpu (x86_64 / ARM64)"]
    B_CUDA["OnnxCuda (Jetson / PC GPU)"]
    B_RKNN["Rknn (RK3576 / RK3588 NPU)"]
    B_EXT["Future Backends (TensorRT / Ascend 等)"]
  end

  RPC --> CORE
  CFG --> REG
  CFG --> B_CPU
  CORE --> RT
  CORE --> INSRC
  CORE --> REG
  REG --> A_BM & A_SM & A_MM & A_BFM
  A_BM & A_SM & A_MM & A_BFM --> IO_OBS & IO_GOAL & IO_STATE & IO_ACT
  A_BM & A_SM & A_MM & A_BFM --> GRAPH
  GRAPH --> B_CPU & B_CUDA & B_RKNN & B_EXT
```

三层职责划分：

| 层级 | 变化原因 | 不变量 / 隔离原则 |
| --- | --- | --- |
| Layer 1 终端推理后端层 | 换硬件终端板（RK / CUDA / CPU / TensorRT） | 不感知关节、坐标系、动作模式、历史窗口或任何算法语义 |
| Layer 2 算法与模型适配层 | 换算法家族或模型 I/O 结构（BFM / SuperMimic / MorphMimic / BlinkMorph） | 不感知 Unix socket、HTTP、SDK 认证协议、日志落盘或具体 NPU/GPU API |
| Layer 3 统一运行时与编排层 | 换部署环境、本体通信通道、控制台命令或日志策略 | 不包含任何具体模型的张量维度、特征公式或 `if model == ...` 分支 |

## 4. Layer 1 升级：终端推理后端层（`backend/`）

现有 `crates/policy-runner/src/backend/` 已奠定 `EngineKind` + `InferenceGraph` + `load_graph` 的正确方向，但需要补齐以下能力以支撑各类算法结构：

### 4.1 通用张量契约升级

将当前仅表达 `1×N f32` 单输出的 `GraphSpec` 扩展为通用张量图契约：

```rust
pub enum TensorDtype {
    F32,
    F16,
    I64,
    Bool,
}

pub struct TensorSpec {
    pub name: String,
    pub dtype: TensorDtype,
    /// 支持多维静态 shape；-1 仅允许出现在 batch 维且加载校验时固定按 batch=1 绑定
    pub shape: Vec<i64>,
}

pub struct GraphSpec {
    pub role: String,               // 如 "actor" / "motion" / "human_h10" / "task_encoder"
    pub artifact_path: PathBuf,
    pub inputs: Vec<TensorSpec>,
    pub outputs: Vec<TensorSpec>,   // 支持多输出（如 action + h_out + c_out）
}
```

运行接口支持命名多输入与命名多输出，并在热路径支持预分配缓冲区：

```rust
pub enum TensorView<'a> {
    F32(&'a [f32]),
    I64(&'a [i64]),
    Bool(&'a [bool]),
}

pub enum TensorBuf {
    F32(Vec<f32>),
    I64(Vec<i64>),
    Bool(Vec<bool>),
}

pub trait InferenceGraph: Send {
    fn engine(&self) -> EngineKind;
    fn spec(&self) -> &GraphSpec;
    fn run(&mut self, inputs: &[(&str, TensorView<'_>)]) -> Result<Vec<(String, TensorBuf)>, String>;
}
```

### 4.2 终端板适配约束与统一收口

- **统一收口**：所有模型适配器（含现有 `blinkmorph`、`split`、`compact`、`bumi`、`blinkmimic`、`supermimic`）必须统一通过 `backend::load_graph` 加载图，彻底消除绕过 `backend` 直接操作 `ort::Session` 的路径。
- **RKNN 专项约束**：
  - RKNN 仅支持静态 shape，加载时须校验 `n_elems` 与 `TensorSpec` 元素总数一致；
  - 对于含 `bool` 掩码或动态分支的图，需在离线导出阶段转换为静态 `f32`/`i64` 签名或由适配器在 Rust 侧显式校验（延续 `compact.rs` 中“不依赖 NPU 硬件 NaN 传播”的原则）；
  - 多输出场景按 `io_num.n_output` 查询并按名称绑定 `output_index`，`outputs_get` 一次取回全部输出并做有限值（`is_finite`）校验。
- **CUDA 专项约束**：
  - 维持 fail-closed：请求 `onnx_cuda` 但 CUDA EP 不可用时立即返回错误，不回退 CPU；
  - 后续若高频推理存在 H2D/D2H 拷贝瓶颈，可在 `OnnxGraph` 内部通过 ORT IO Binding 优化，不影响上层 `InferenceGraph` 接口。
- **未来后端扩展**：接入 TensorRT / Ascend CANN / CoreML 时，仅需扩展 `EngineKind` 并在 `backend/` 下实现 `InferenceGraph`。

## 5. Layer 2 核心设计：算法与模型适配层

算法之间最核心的差异集中在**输入如何从运行时状态构造**、**内部状态如何跨步维护**、**多图如何协作**以及**输出如何解码为本体目标**。本层通过“标准化边界 + `PolicyAdapter` Trait + 可复用 I/O 积木”吸收全部差异。

### 5.1 标准化运行时边界契约

Layer 3 统一运行时与 Layer 2 适配器之间只交换与具体算法无关的标准结构：

```rust
/// 每一步控制周期传入 PolicyAdapter 的标准上下文
pub struct PolicyStepContext<'a> {
    pub step_index: u64,
    pub timestamp_ns: u64,
    pub dt_s: f32,
    pub mode: ControlMode,               // Motion / Teleop / Velocity / Skill / Standing 等
    pub robot: &'a RobotObservation,     // 本体原生关节 q, qd, IMU, base_quat, ang_vel, lin_vel, world_pose
    pub task: &'a TaskInput,             // 当前模式对应的任务输入（参考动作帧 / 速度指令 / PICO五点 / 技能ID或目标）
    pub aux: &'a AuxFeedback,            // 可选辅助输入（如 4 末端世界系误差、足端接触等）
}

/// PolicyAdapter 每一步返回给 Layer 3 的标准输出
pub struct PolicyStepOutput {
    pub raw_action: Vec<f32>,            // 原始模型输出（审计与算法自身历史用，绝不混同于限位后目标）
    pub target_q: Vec<f32>,              // 映射到本体原生关节顺序的期望位置（长度 = native_dof）
    pub kp_override: Option<Vec<f32>>,   // 可选 PD 刚度覆盖（默认 None，沿用 runtime 配置）
    pub kd_override: Option<Vec<f32>>,   // 可选 PD 阻尼覆盖
    pub aux_outputs: BTreeMap<String, Vec<f32>>, // 可选辅助输出（如 value / latent / stop_prob）
    pub inference_ms: f64,
    pub audit: InferenceAuditRecord,     // 完整输入/输出张量与元数据快照（供非阻塞 journal 记录）
}
```

### 5.2 `PolicyAdapter` 与 `PolicyRegistry`

```rust
/// 适配器向 Layer 3 声明自身运行前提，驱动启动校验与控制台能力展示
pub struct PolicyCapabilities {
    pub model_id: String,
    pub family: String,                  // "blinkmorph" / "supermimic" / "morphmimic" / "bfm"
    pub contract: String,                // 具体契约版本
    pub control_hz: u32,
    pub native_joint_names: Vec<String>,
    pub supported_modes: Vec<ControlMode>,
    pub requirements: InputRequirements, // 是否要求 world_odometry / pico / reference_catalog / latent_bank
}

pub trait PolicyAdapter: Send {
    fn capabilities(&self) -> &PolicyCapabilities;
    fn identity(&self) -> serde_json::Value;

    /// 加载后预热，并可按配置执行包内 golden 数值校验（不发任何硬件指令）
    fn warmup(&mut self) -> Result<WarmupReport, String>;

    /// 切模式、新 episode、恢复待命或失联重置时调用：清空历史窗、RNN 隐状态、episode 锚点
    fn reset(&mut self, ctx: &ResetContext) -> Result<(), String>;

    /// 可选：低频任务/目标切换（例如 BFM 切换 skill 或重算任务隐变量 z）
    fn on_task_event(&mut self, _event: &TaskEvent) -> Result<(), String> {
        Ok(())
    }

    /// 50Hz（或模型声明频率）热路径单步推理：Encode -> Infer -> Decode -> UpdateState
    fn step(&mut self, ctx: &PolicyStepContext<'_>) -> Result<PolicyStepOutput, String>;
}
```

**注册表（`PolicyRegistry`）**：

- 每个算法家族提供一个实现 `PolicyFactory` 的工厂，按 `(family, contract)` 注册到全局 `PolicyRegistry`。
- `service_rpc` 启动时不再写死 `if/else`，而是根据配置中的 `policy.family` / `policy.contract` 从 `PolicyRegistry` 查表构建 `Box<dyn PolicyAdapter>`。

### 5.3 可复用 I/O 积木库（`crates/policy-runner/src/io/`）

尽管不同算法的顶层结构不同，但 70%～80% 的输入输出变换是共性的。将其抽离为配置可组合的纯 Rust 算子（带独立单元测试）：

| 积木模块 | 核心职责 | 配置化参数示例 |
| --- | --- | --- |
| `JointMapper` | 本体原生关节（21/22/N 轴）↔ 模型槽位（如 29 轴或 N 轴）双向映射 | `native_joint_names`, `perm`, `sign`, `offset`, `default_joint_pos`, `missing_mask` |
| `HistoryBuffer` | 多帧观测滑动窗口管理与布局输出 | `length` (如 10), `order` (`oldest_first` / `newest_first`), `layout` (`flat_2d` / `seq_3d`), `init_fill` (`repeat_first` / `zeros`) |
| `FrameMath` | 四元数/6D 旋转、projected gravity、pelvis/anchor 局部系对齐、SMPL 5 点/24 点归一化 | `quat_order` (`wxyz` / `xyzw`), `imu_body`, `anchor_body` |
| `GoalEncoders` | 各类任务目标向量构造 | `motion_window`（前瞻帧偏移）、`ref_feedback`（末端列表与偏移 ms）、`velocity_clock`（`vx/vy/vyaw` + `gait_hz`）、`human_keypoints`（H1/H10）、`latent_z`（静态/编码器） |
| `RecurrentStateStore` | 统一管理 GRU/LSTM/Transformer KV 隐状态张量，自动完成 `out -> next_in` 回填与 `reset()` 清零 | `state_bindings: [{ in_name, out_name, shape, dtype }]` |
| `ActionDecoder` | 原始动作到本体目标角的解码与有限值检查 | `mode` (`relative_default` / `delta_current` / `absolute`), `action_scale`（标量或逐关节向量）, `raw_clip`, `slot_to_native` |
| `Normalizer` | 可选观测均值/方差归一化与裁剪 | `mean`, `std`, `clip_range` |

> **关键约束**：`raw_action` 在进入 `ActionDecoder` 之前（或仅按训练语义 clip 之后）即回填给算法自己的 `last_action` 历史，绝不使用经 `robot-runtime` 机械限位后的 `motor_safe_q` 反推覆盖训练语义（继承 `legacy/supermimic/action.rs` 与 `blinkmorph` 已验证基线）。

### 5.4 多算法家族适配设计

不同算法家族在 `PolicyAdapter` 上的映射关系如下：

| 维度 | BlinkMorph / Mimic Compact | SuperMimic | MorphMimic | BFM 系列（如 FB / Zero-Shot） |
| --- | --- | --- | --- | --- |
| 图拓扑 | 双图按模式路由（`motion` / `human_h1` 或 `human_h10`），或单图双头 | 单图（历史旧版单输入；新版可多输入） | 单图或多图（按模式/形态路由） | **两阶段图**：低频 `task_encoder`（可选）+ 高频 `actor(obs, z)`；支持 Recurrent |
| 核心输入 | `obs_history(930)` + `goal_motion(670)` / `goal_human(2160)+heading(60)` + `ref_feedback(160)` | `obs(1376)`（含历史+参考+gait clock）或 `obs_history` + `goal` | 形态/本体特征 + 槽位化观测历史 + 多模态目标（motion / 5-pt / vel）+ 关节有效掩码 | 本体观测（单帧或历史）+ 任务隐变量 `z [1, D_z]` + 可选 `h_in/c_in` |
| 内部状态 | 10 帧观测历史、原始 29 维 action 历史、episode 锚点 | 观测历史、gait phase、22 维 raw action 历史 | 观测历史、形态掩码、episode 锚点、可选隐状态 | 当前激活的 `z` 向量、可选 `RecurrentStateStore`（`h/c`）、观测历史 |
| 核心输出 | `action_motion` / `action_human` `[1, 29]` → `JointMapper` → 22/21 轴 | `actions [1, 22]`（或 N 轴）→ `home + scale * clip(raw)` | 统一槽位动作 `[1, S]` → 按本体掩码与 `JointMapper` 映射回 N 轴 | `action [1, N]` + 可选 `h_out/c_out` / 辅助诊断头 |
| 必需输入源 | Compact 版强制要求 `world_odometry`；Teleop 模式要求 `pico_state` | `reference_catalog`（Motion 模式）或 `velocity_cmd` | `robot_profile`（形态描述）+ 对应模式任务源 | `latent_bank`（预设技能库）或在线 `task_goal` 编码输入 |

针对本次重点扩展的三个算法家族，说明关键架构细节：

#### (1) BFM 系列（Behavioral Foundation Models）适配

BFM（如 Forward-Backward / Zero-Shot Latent-Conditioned RL）与传统 Mimic 策略的核心差异在于**任务条件以连续隐变量 `z` 表达**，且推理可分为两阶段：

```mermaid
flowchart LR
  subgraph LOW["低频 / 事件触发（不阻塞 50Hz 主循环）"]
    EVT["TaskEvent: SelectSkill / SetGoal / GoalObs"]
    BANK["Static Latent Bank (JSON/NPZ)"]
    ENC["Optional Task Encoder Graph (InferenceGraph)"]
    Z["Active Latent z [1, D_z] (L2-norm / 校验)"]
    EVT --> BANK --> Z
    EVT --> ENC --> Z
  end
  subgraph HIGH["高频控制环（例如 50Hz）"]
    OBS["RobotObservation -> ObsEncoder"]
    STATE["RecurrentStateStore (h_in, c_in)"]
    ACTOR["Actor Graph (InferenceGraph: CPU/CUDA/RKNN)"]
    ACT["ActionDecoder -> target_q"]
    OBS --> ACTOR
    Z --> ACTOR
    STATE --> ACTOR
    ACTOR --> ACT
    ACTOR -->|"h_out, c_out"| STATE
  end
```

- **两级 `z` 来源（配置切换）**：
  - `static_bank`：从模型包内经过 SHA256 校验的技能表加载预计算 `z`（如 `stand`、`walk_fwd`、`turn_left`、`crouch` 等），切换任务仅做查表与可选插值（如 spherical/linear blending），零额外推理开销。
  - `online_encoder`：加载独立的 `task_encoder` `InferenceGraph`，在收到目标更新事件（或低频周期）时计算新 `z`，并做维度、有限值及范数归一化检查后原子替换活动 `z`。
- **隐状态支持**：若 Actor 为 GRU/LSTM，利用 `RecurrentStateStore` 自动绑定 `h_in/c_in` 与 `h_out/c_out`，`reset()` 时按配置清零。
- **终端板友好**：高频主循环仅执行轻量 `actor` 图，便于在 RKNN NPU 或 Jetson CUDA 上稳定保持 50Hz。

#### (2) SuperMimic 系列适配

- 将 `crates/policy-runner/src/legacy/supermimic/` 中的核心逻辑（观测拼装、`gait_frequency_hz` 相位步进、`home + scale * clip(raw)` 动作解码、golden 校验）抽离为标准的 `SuperMimicAdapter`。
- 去除源码中硬编码的 `iteration == 22100`、`source_jit_sha256`、`scale == 0.25`、`INPUT == 1376` 等固定常量，全部改为从模型包 `deployment_contract.json` + 运行配置读取并在加载时严格校验。
- 支持通过 `backend::InferenceGraph` 在 CPU / CUDA / RKNN 上执行。

#### (3) MorphMimic 系列适配

- 面向跨形态（多本体：Q1 22-DOF、Bumi 21-DOF、G1 29-DOF 等）统一模型结构，核心差异在于**统一槽位表示与形态条件输入**：
  - 通过 `JointMapper` 将不同本体的原生关节双向映射到模型统一的 `slot_dim`（如 29 槽位），并自动生成 `joint_mask`（缺失关节置 0 且解码时强制屏蔽）。
  - 支持从 `robot_profile` 加载静态/半静态形态描述张量（如连杆尺寸、关节限位、形态 embedding），在加载阶段完成一次校验与缓存，不每帧重复解析 JSON。
  - 支持单图或多图路由（如 `motion` 与 `teleop_5pt` 共享同一套 `MorphMimicAdapter`，由配置中的 `graph_bindings` 决定各模式绑定的计算图与目标编码器）。

## 6. 配置驱动机制与 Schema 设计

### 6.1 两级扩展能力边界

为了避免过度设计成复杂的 DSL 解释器，同时确保日常模型迭代无需改代码，明确两级扩展边界：

- **Level A（纯改配置即可对接，零 Rust 代码改动）**：
  - 在已支持算法家族（`blinkmorph_compact`、`supermimic`、`morphmimic`、`bfm`）内替换权重、迭代版本或本体；
  - 切换终端推理后端（`onnx_cpu` ↔ `onnx_cuda` ↔ `rknn`）及线程数、GPU 卡号、RKNN core mask；
  - 调整张量名、维度、历史长度与排序、关节重排 `perm/sign/offset`、`default_joint_pos`、`action_scale`、`raw_clip`、归一化参数、参考动作目录与技能 `latent_bank`。
- **Level B（新增全新算法家族）**：
  - 仅当出现新的数学观测构造或全新控制范式（例如新模态传感器融合、全新多阶段图拓扑）时，新增一个实现 `PolicyAdapter` 的模块并注册到 `PolicyRegistry`，**无需改动 `backend/`、`service_rpc`、通用 `Runtime Core`、`control-core` 或 `robot-runtime`**。

### 6.2 统一配置 Schema 草案（`embodied.policy.runner/v2`）

保留对现有 `embodied.policy.runner/v1` 配置的自动兼容转换（映射为 `v2` 内部结构），新部署统一使用 `v2`：

```json
{
  "schema": "embodied.policy.runner/v2",
  "backend": {
    "engine": "onnx_cuda",
    "threads": 2,
    "intra_op_spinning": false,
    "cuda_device_id": 0,
    "rknn_core_mask": 0
  },
  "policy": {
    "family": "bfm",
    "contract": "bfm-latent-actor/v1",
    "package": {
      "root": "/home/user/embodied_edge/models/q1-bfm-v1",
      "manifest": "package_manifest.json",
      "manifest_sha256": "<64-hex-sha256>"
    },
    "robot_profile": "robot_profile.json",
    "io_profile": {
      "control_hz": 50,
      "history": { "length": 1, "order": "oldest_first", "layout": "flat_2d" },
      "latent": {
        "dim": 64,
        "source": "static_bank",
        "bank_file": "skills/latent_bank.json",
        "normalize_l2": true
      },
      "recurrent": {
        "enabled": true,
        "states": [
          { "in_name": "h_in", "out_name": "h_out", "shape": [1, 1, 256], "dtype": "f32" }
        ]
      },
      "action": {
        "decode": "relative_default",
        "raw_clip": 10.0,
        "scale_source": "robot_profile"
      }
    },
    "graphs": {
      "actor": {
        "artifact": "model/actor",
        "inputs": [
          { "name": "obs", "dtype": "f32", "shape": [1, 78] },
          { "name": "z", "dtype": "f32", "shape": [1, 64] },
          { "name": "h_in", "dtype": "f32", "shape": [1, 1, 256] }
        ],
        "outputs": [
          { "name": "action", "dtype": "f32", "shape": [1, 22] },
          { "name": "h_out", "dtype": "f32", "shape": [1, 1, 256] }
        ]
      }
    }
  },
  "runtime": {
    "transport": "q1_v3",
    "endpoint": "127.0.0.1:9733",
    "key_file": "/home/user/embodied_edge/keys/runtime.key",
    "principal": "policy",
    "hardware_profile": "<sdk-profile-id>",
    "environment": "hardware"
  },
  "inputs": {
    "world_odometry": null,
    "pico_state": null
  },
  "logging": {
    "journal": "/robot/persist/log/embodied_edge/policy"
  }
}
```

关键设计点：

1. **模型产物后缀按终端板自动解析**：`graphs.<role>.artifact` 填逻辑前缀（如 `model/actor`），后端按 `EngineKind::artifact_extension()` 自动拼接 `.onnx` 或 `.rknn` 并走包内 SHA256 校验；因此从 CUDA 切到 RKNN 只需把 `backend.engine` 改为 `"rknn"`（前提是模型包内包含对应 `.rknn` 产物）。
2. **包内自描述、零源码硬编码**：通过模型包内 `package_manifest.json` + 外部配置锚定的 `manifest_sha256` 验证所有文件摘要，替代目前 `compact.rs` 在源码里写死单一 `SOURCE_MANIFEST` 的做法。
3. **同构切换其他家族示例**：
   - 切 **MorphMimic on RKNN**：仅需将 `backend.engine` 设为 `"rknn"`、`policy.family` 设为 `"morphmimic"`、`graphs` 指向 `motion` / `teleop` 图与 29 槽位张量签名、配置 `robot_profile` 的 `perm/sign/offset` 与 `inputs.world_odometry`。
   - 切 **SuperMimic on CPU**：仅需将 `backend.engine` 设为 `"onnx_cpu"`、`policy.family` 设为 `"supermimic"`、`graphs.actor` 声明 `obs [1, 1376] -> actions [1, 22]`、`io_profile.action` 指定 `scale`/`clip`/`home` 来源。

## 7. 统一运行时集成与上下游接口影响

### 7.1 `RuntimeTransport` 抽象

当前 Q1（`V3Client` over `127.0.0.1:9733`）与 Bumi（私有 Unix socket）各自在适配器里写了一套连接与收发逻辑。在 Layer 3 抽出 `RuntimeTransport` Trait：

- `poll_observation(&mut self) -> Result<RobotObservation, String>`
- `publish_target(&mut self, target: &RuntimeTarget) -> Result<PublishReceipt, String>`
- `prepare_epoch(...)` / `stop(...)` / `diagnostics()`

这样任意算法（BFM / SuperMimic / MorphMimic / BlinkMorph）都可以在 Q1、Bumi 或离线回放器上复用同一套 `PolicyAdapter`，实现**算法与本体正交解耦**。

### 7.2 对 `edge-core` 与 `control-core` 的影响评估

- **保持向后兼容**：`edge_core::policy_rpc::{Request, Response, ServiceInfo}` 与 `/v1/control/*`、`/v1/blinkmorph/*` 现有接口无需破坏性修改。
- **元数据扩展**：在 `ServiceInfo` 或 `BackendSnapshot` 中补充只读字段 `policy_family`、`backend_engine`、`supported_modes`、`missing_requirements`（用于控制台按能力动态展示，而非硬编码假设所有模型都有 `human_h1`）。
- **任务命令扩展**：现有 `SelectMotion` / `SwitchMode` / `StandUp` / `StopAndStand` / `Preview` 继续复用；针对 BFM / 速度控制，后续可在 `PolicyCommand` 中增量增加 `SelectSkill { skill_id }`、`SetVelocity { vx, vy, vyaw }` 等标准命令，未实现的适配器默认显式拒绝（fail-closed）。

## 8. 分阶段实施与验证路线

为确保现网 Q1 与 Bumi 部署零回归，建议按 4 个独立可验证的阶段推进：

| 阶段 | 核心交付 | 验证门槛（完成标准） |
| --- | --- | --- |
| **Phase 1：后端层升级与收口** | 升级 `backend::InferenceGraph`（多 dtype、多维 shape、多输出）；将 `bumi`、`split`、`blinkmimic` 统一收口到 `backend::load_graph` | `cargo test -p policy-runner` 全通过；现有 BlinkMorph / Compact / Bumi 离线数值误差与升级前一致（`<= 1e-5`） |
| **Phase 2：I/O 积木与 `PolicyAdapter` 骨架** | 新建 `io/` 积木库、`PolicyAdapter`、`PolicyRegistry`、`RunnerConfig v2`（含 `v1` 兼容解析） | 各 `io/` 算子单测通过；`v1` 现有配置文件全部无损解析 |
| **Phase 3：通用运行时重构** | 抽出 `RuntimeTransport` 与 `PolicyRuntime Core`，将 `blinkmorph/compact` 与 `bumi` 迁入新体系，拆解大文件 `service.rs` | Q1 与 Bumi 现有前端检查、部署工具单测、离线回放与未使能预览全部通过 |
| **Phase 4：新算法家族落地** | 按真实模型包逐个实现并注册 `SuperMimicAdapter`、`MorphMimicAdapter`、`BfmAdapter` | 每个家族分别完成：① 包内 golden 离线数值对齐；② 目标终端板（CPU/CUDA/RKNN）延迟与抖动基准；③ 未使能只读预览；④ 独立授权的真机动作验收 |

## 9. 待与算法侧确认事项

在进入 Phase 4 编写具体 `MorphMimic` 与 `BFM` 适配器前，需结合实际导出的模型包确认以下契约细节（未确认前不凭空假设）：

1. **BFM 模型导出形态**：确定具体采用静态 `latent_bank`、在线 `task_encoder` 还是二者并存；确认 `z` 的维度、归一化方式（是否 L2-norm 或乘 $\sqrt{d}$）以及是否含 GRU/LSTM 隐状态输出。
2. **MorphMimic 形态条件与关节契约**：确认统一槽位数量、缺失关节掩码位置、形态特征向量格式，以及动作解码方式是 `relative_default` 还是 `delta_current`。
3. **RKNN 量化与算子兼容性**：对于需部署到 RK 板的模型，确认导出的 `.rknn` 精度模式（FP16 / W8A8）与离线 ONNX 输出最大误差阈值，并避免在图中保留 NPU 不支持的动态控制流或 `bool` 掩码分支。
4. **控制频率与起步/停止过渡**：确认各新算法是否均为 50Hz，以及起身、站立保持、停止回中立是否由同一策略完成还是仍复用独立站立/安全停止状态机。
