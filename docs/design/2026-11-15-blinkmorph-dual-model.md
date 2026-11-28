# BlinkMorph 双模型与控制台双模式设计

日期：2026-11-15。状态：功能设计稿，未实施。本轮只编写文档，不拆分发布模型、不改运行代码、不部署、不运行本体动作。

## 1. 需求与设计决定

将 BlinkMorph 6000 的两个接口拆成两个独立 ONNX 模型，各自具有模型说明、输入输出契约、固定参数说明、功能清单和不可变发布摘要。控制页面提供两个明确的业务模式，由后端将模式映射到对应模型及配置。

| 页面模式 | 内部模式 | 对应模型 | 用户完成的事情 |
| --- | --- | --- | --- |
| 模式 1：动作跟随 | `motion` | `q1-blinkmorph-motion` | 选择并完成指定参考动作，包括舞蹈、训练起身和站立保持等已有流程 |
| 模式 2：PICO 遥操采集 | `human_h1` | `q1-blinkmorph-pico-h1` | 用有效的 PICO 五点输入遥操 Q1，并保存同一会话的人体、机器人、模型和执行数据 |

模型名为拟定的逻辑标识，实际版本由内容摘要区分。模式 1 的“跟随”指机器人跟随指定参考动作，不依赖实时人体输入。模式 2 的“采集”包括机器人侧执行数据，不能以一份 PICO 原始录制文件代替。

详细说明：[动作模型](blinkmorph-motion-model.md)、[PICO 模型](blinkmorph-pico-model.md)、[采集会话](blinkmorph-teleop-dataset.md)。

## 2. 当前依据与待实施差异

| 当前依据 | 对设计的影响 |
| --- | --- |
| `policy-runner` 只装配一个 `Config.package`；模型加载器检查 16 输入、2 输出 | 两个单分支图需要显式的新模型资源契约、双模型装配和对应加载适配，不能直接覆盖现行 ONNX |
| 控制 API 已有 `motion`、`human_h1`、会话、请求去重和 generation | 复用这些模式和命令链，增加模式与模型能力匹配、切换状态和采集命令 |
| 当前动作 Controller 使用训练 policy 起身、播放和停止回中立 | 拆分后继续使用动作模型生成目标，继承准备、历史、停止和 SDK 语义 |
| PICO 的预览、原始录制和 v2 来源校验分别存在 | 接入到同一个采集订阅者；原始预览不能自动获得 HumanH1 控制资格 |
| 本地动作优化图已做 ONNX 数值与性能对照 | 可以作为动作模型派生起点；PICO 独立图需单独生成、比对和测时 |

源代码入口为 `crates/policy-runner/src/adapters/blinkmorph/{model,package,release,service,features}.rs`、`crates/control-core/src/{blinkmorph,policy_remote,pico_setup}.rs`、`console-web/src/components/blinkmorph.js` 和 `crates/mocap-service/src/{preview,record,v2,verified}.rs`。

现行架构见[服务职责](../architecture/services.md)，动作语义见[Controller 直接操作记录](../plans/2026-11-15-controller-direct-actions.md)，PICO 证据边界见[PC 接线](../teleoperation/pico-pc.md)。这些文档中的历史动作或部署授权不构成本设计的部署、动作授权。

## 3. 服务和执行边界

```mermaid
flowchart LR
  UI[统一控制页面：两个业务模式] --> CC[control-core：会话、模式编排、采集协调]
  CC --> PR[唯一 policy-runner 服务]
  PR --> MM[动作 ONNX 会话]
  PR --> HM[PICO H1 ONNX 会话]
  PR --> RT[robot-runtime：唯一 SDK writer]
  PC[PC mocap-service：唯一 PICO SDK 订阅] --> PR
  PC --> RAW[PC 原始录制]
  PR --> LOG[策略输入输出日志]
  RT --> SDKLOG[SDK 目标与反馈日志]
  CC --> DATA[采集会话索引与最终摘要]
```

两个模型由同一个 `policy-runner` 管理。可以预加载、分别预热两个 ORT session，但任一时刻只有一个执行任务、一个活动模型和一条 SDK 目标流；非活动模型不做周期性预览推理，不并行启动模型专属进程。若设备资源不足，后续可在已停止状态下按需加载；不能在活动推理线程中加载或预热另一个模型。

`control-core` 不加载 ONNX、不构造 HAL 指令。PICO 采集仍位于 PC；采集数据先分别写在拥有数据的服务所在主机，会话索引关联文件，不让完整张量经浏览器轮询转存。

选择模型、启动服务、切换模式与开始运动是不同操作。SDK 实际权限、执行期限、机械限位、反馈过期与停止语义沿用现有契约，本设计不修改厂商服务或引入新的全局控制限制。

## 4. 页面功能

页面顶部使用两个固定模式选项。切换模式后自动选择该模式的后端配置模型；主流程不要求用户再组合一个可能不匹配的模型下拉框。模型版本、功能说明和配置摘要放在模型信息区，只读展示。受支持的其他版本可以在高级配置区选择，后端仍需验证其能力与模式相符。

| 区域 | 动作跟随 | PICO 遥操采集 |
| --- | --- | --- |
| 任务输入 | 可用动作目录、片段名称和时长、当前进度 | PICO 连接、四点与 SDK 骨盆来源、标定、五点有效性、输入年龄 |
| 模型信息 | 动作模型版本、已加载/预热、数值验证和 ARM 性能证据 | PICO 模型版本、H1 契约、已加载/预热、输入资格与性能证据 |
| 业务操作 | 站起来、播放动作、停止并回中立、失能 | 填写任务名称、开始遥操并采集、停止遥操并结束采集 |
| 公共操作 | 停止/失能、查看实时遥测 | 站起来、停止并回中立、失能、打开 PICO 接入与原始预览 |
| 数据状态 | 现有策略/SDK 日志；不增加必填的采集任务 | 会话 ID、时长、各流帧数、写入状态、缺失原因和完成状态 |

公共“站起来”“停止并回中立”始终使用动作模型。即使页面当前选择 PICO 模式，这两个显式请求也先结束/停止遥操，再以新的执行代际串行运行动作模型；页面同时显示“选择的业务模式”和“当前执行任务/模型”，避免隐藏模型切换。动作准备结束后不自动开始 PICO 遥操。仅切换页面模式不触发起身或回中立。

保留一键 Controller 流程，不重新暴露使能、准备、选择片段、开始等内部步骤作为必经按钮。现有操作者许可、失焦/失联停止由后端和 runtime 继续执行；如 PICO 有有效的原生许可输入，必须通过现有受信来源契约接入，不因“采集”跳过许可。

状态区分别显示 HTTP、策略服务、SDK、操作者、活动模型、PICO 来源、采集状态和原始故障。保留固定布局、独立过期清空和滚动状态。SDK 发布收据显示为软件发布证据，动作播放进度到尾不单独标为机械动作已完成。

## 5. 模式切换与取消

建议的切换状态机为：

```mermaid
stateDiagram-v2
  [*] --> idle
  idle --> switching: 选择另一模式
  running --> stopping: 选择另一模式/停止
  stopping --> switching: 当前执行停止已确认
  switching --> idle: 模型、配置及新绑定可用
  switching --> switch_failed: 加载、资格或绑定失败
  stopping --> switch_failed: 停止未确认
  switch_failed --> idle: 显式重试成功
  idle --> running: 用户开始当前模式任务
```

1. 切换请求携带现有会话、`request_id`、`expected_generation` 和目标模式。后端生成操作 ID，绑定请求、模式和目标资源。
2. 如有活动任务，先撤销旧操作者许可和运行许可，按原停止路径等待 runtime 的停止状态；PICO 采集同步结束或标记为中断。只收到 HTTP 接受或 SDK 发布收据不算完成停止。
3. 停止未确认时不得开始新任务。请求新旧模式的晚到 Start、预测和目标均因 operation/generation/binding 不符被拒绝。
4. 校验目标模型、功能、配置摘要及数值验证记录，完成只读加载/预热。失败保留已停止状态和明确错误，不恢复旧运动、不自动换回旧模型。
5. 切换提交时推进请求 generation 和 `model_generation`；下一次任务使用 runtime 分配的新执行绑定，保留 `task_generation`、runtime session 和 source binding 的一致性检查。
6. 切换/新 episode 重置观测历史、上一动作历史、片段游标和人体来源缓存；按各自模型契约用首个新鲜观测初始化。运行中的原始 action 历史及成功发布后提交语义继续继承。
7. 返回目标模式待命。用户再点击业务操作；切换模式本身不会产生新 SDK 目标。

停止和失能在切换中始终可用。取消后即使模型加载、录制创建或网络响应晚到，也不能继续 Start；未开始的采集会话应按无有效样本/已取消封存。

## 6. 双模型配置与发布设计

以下字段和 schema 为拟议契约，当前程序不接受，不应把示例直接写入现行部署配置。

`embodied.policy.runner/v2` 拟保持公共 SDK/PICO 连接配置，并增加 `models` 与 `mode_bindings`。每个模型分别绑定不可变发布资源；接口总标识拟为 `blinkmorph-split-v1`。`mode_bindings` 必须完整、无歧义；页面不得以文件路径动态加载任意 ONNX。

```json
{
  "schema": "embodied.policy.runner/v2",
  "engine": "onnx",
  "model_contract": "blinkmorph-split-v1",
  "default_mode": "motion",
  "models": {
    "motion": {
      "release": "<动作模型不可变发布目录>",
      "release_sha256": "<实际生成的发布清单摘要>",
      "runtime_config": "<动作模型运行配置文件>"
    },
    "pico_h1": {
      "release": "<PICO模型不可变发布目录>",
      "release_sha256": "<实际生成的发布清单摘要>",
      "runtime_config": "<PICO模型运行配置文件>"
    }
  },
  "mode_bindings": {"motion": "motion", "human_h1": "pico_h1"}
}
```

示例省略公共连接、凭据路径和日志装配字段；这些仍由本地部署提供，不把秘密写入模型包。目标模型尚未正式发布，因此不填写假的派生摘要或硬件资格。

每个模型包拟包含 `release.json`、`model.json`、`policy.onnx`、原始 `source/q1.json`、验证样本/结果及 `README.md`。`release.json` 使用新的 `embodied.policy.release/v2`，记录模型角色、所有文件摘要、原 ONNX/源包/元数据摘要、转换步骤和工具版本。`model.json` 记录下文两份模型说明定义的 ABI、功能和固定输入。保留原始源包，不在原目录覆盖图或改写 `q1.json`。

原始配套 JSON 中的 PD、映射、action scale 和原始常量继续保留出处；模型内冻结常量不意味着 SDK 参数可以由图重新授权。模型运行配置与 robot-runtime 写入配置独立。

## 7. API 与状态扩展

复用 `/v1/blinkmorph/state`、`/v1/blinkmorph/commands`、操作会话和现有去重机制。以下为待实现的语义，不表示已有字段：

| 项目 | 拟定内容 |
| --- | --- |
| 模式切换 | 扩展 `switch_mode`，由后端解析模式对应的模型/配置，不接受任意路径 |
| 开始采集 | 新增 `start_teleop_collection`，包含任务名称、采集配置 ID，后端生成 collection/episode ID |
| 结束采集 | 新增 `stop_teleop_collection`，立即停止遥操，异步结束各流并形成摘要 |
| 模型列表 | 每项含 `role`、能力、版本、配置 ID、loaded/warmup 状态、不可用原因、验证证据范围 |
| 选择状态 | `requested_mode`、`selected_mode`、`selected_model`、`active_task`、`active_model`、`model_generation` |
| 操作状态 | `operation_id`、阶段、停止/切换进度、取消状态、原始错误 |
| 采集状态 | collection/episode ID、recording/finalizing 状态、各流写入统计、完整性与时钟对齐质量 |

控制面 `model_id`、策略快照 `model_id` 和 runtime binding 中的模型包 ID 必须指向当前实际执行的模型；不能继续用原双分支模型名覆盖两个派生模型。模式切换回包只确认软件状态迁移。

PC 录制控制必须扩展为可关联 collection ID 的服务端接口，拥有会话和幂等操作语义；现有仅传 `action:start/stop` 的短时录制接口不能直接当成跨服务事务。浏览器不负责拼接两台主机的文件。

## 8. 实施顺序与验收

本节只是后续工作划分，本轮不执行。

1. 生成两个独立模型与模型说明。动作图以已验证派生图为起点；PICO 图从原模型 `action_human` 提取，独立数值对照。保留原始 ONNX 作为 oracle。
2. 实现新模型发布/描述契约及双模型装配；更新 loader、trust/hash 校验、快照与 RPC。两个模式共用唯一策略 worker 和唯一 SDK writer。
3. 实现串行模式切换、代际和取消；保留现有动作 Controller 流程。模式选择与开始动作分开。
4. 补足 PICO native 来源、时间、质量、标定和许可链路，再实现完整采集会话。预览可用不代替遥操资格。
5. 修改页面两个业务模式、对应操作和数据状态；同步遥测投影及状态测试。
6. 在本地和 ARM64 上分别验证两模型数值、算子执行与完整周期；随后另行进行经授权的现场功能验收。

| 验收层 | 必须能证明 |
| --- | --- |
| 模型 | 动作模型无人体分支计算；PICO 模型无动作 encoder 计算；各自输出与原对应分支满足明确误差标准 |
| 性能 | 同机同配置记录两个模型的 P50/P95/P99、最大值、超过 20ms 次数及完整控制周期；N95 结果不替代 ARM64 |
| 模式 | 默认待命；只运行选定任务；停止未确认不能启动另一模型；并发请求、取消、过时代际和重启不恢复旧动作 |
| 动作回归 | 训练起身、站立参考、指定动作、停止回中立、失能，以及原始 action 历史和新目标单次下发语义继承 |
| PICO | 四点+SDK估算骨盆、五点 H1、时间和标定状态正确；过期、失联、来源不符时不继续输出目标 |
| 采集 | 原始动捕、模型输入/输出、请求目标、SDK 实际目标与反馈可关联；中断/丢帧/时钟未知不被标为完整有效数据 |
| 现场动作 | 区分软件接受、SDK 发布、实测反馈和现场任务完成，不用模型已加载或一次收据宣称通过 |

## 9. 当前证据和未完成项

已有[本地 profiling 结论](../../artifacts/q1/profiling/2026-11-15-local-blinkmorph/analysis.json)和[动作图一致性报告](../../artifacts/q1/profiling/2026-11-15-local-blinkmorph/parity-validation/report.json)：最终动作实验图在 1/2/4 线程下完成 5,022 次成对比较，最大 action 误差为 `3.0517578125e-5`，测试阈值为 `1e-4`。这些主要为导出和合成输入，不是机械动作验收。

PICO 独立模型、双模型 loader、页面双模式编排和完整遥操采集尚未实现。当前 PICO legacy 原始流存在时间/质量契约不足，不能只改 verified 标志进入真实遥操。原始 Torch JIT 尚未提供；当前 ONNX 拆分和等价折叠无需它，如未来需结构压缩或重新导出再使用。
