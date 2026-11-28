# BlinkMorph 动作模型与配置说明

状态：设计及本地实现说明；独立模型已生成、完成本地数值对照，未部署验收。所属方案：[双模型与控制台双模式](2026-11-15-blinkmorph-dual-model.md)。本说明描述模式 1，以及两模式共用的显式起身/回中立任务。

## 1. 功能定位

模型根据实际机器人观测历史和指定参考窗口，输出 Q1 的下一步原始 policy action。用于已有舞蹈/动作播放、训练起身窗口和站立参考保持。动作选择、初始姿态检查、片段推进、结束策略和停止由 Controller 管理；模型文件不自行完成这些编排。

“完成指定动作”的业务状态分为已请求、播放中、参考播放结束、执行/反馈结果。模型原始输出或参考游标到尾不直接等于本体已完成动作。动作目录继续按资源声明可用性，训练起身成功或历史舞蹈成功不能外推为所有动作已经验收。

本模型不消费实时 PICO 人体目标，不计算人体 encoder，不提供人体遥操能力。

## 2. 来源与派生

- 基线：Q1 BlinkMorph 6000；源 ONNX SHA256 为 `d756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65`。
- 提取 `action_motion` 的依赖子图，删除人体分支及其输入。
- 将 Q1 配套的 `obs_mean/var`、`goal_mean/var`、`morph` 冻结为模型内常量，固定 batch=1。
- 将四组固定 FiLM 缩放/偏移折叠到 decoder 全连接权重、偏置，并将 decoder 与 reference head 输入中的固定 `morph` 项合入偏置。
- 原始模型与 `q1.json` 不覆盖；正式产物由新版发布清单给出独立摘要。

本地实验起点为 `artifacts/q1/profiling/2026-11-15-local-blinkmorph/motion_q1_specialized.onnx`。当前生成器产物为 `resources/policies/q1/blinkmorph-split/6000-q1/motion.onnx`，通过可选 split_models 装配；与设计 schema 的兼容实现差异见[本地生成与装配](../deployment/blinkmorph-split.md)。

## 3. 拟定模型 ABI

| 名称 | 类型/形状 | 含义 |
| --- | --- | --- |
| `obs_history` | float32 `[1,930]` | 10 帧 × 93 维实际观测，旧到新 |
| `goal_motion` | float32 `[1,670]` | 当前参考帧起连续 10 帧 × 67 维动作目标 |
| `action_motion` | float32 `[1,29]` | canonical 关节顺序、缩放前的原始 action |

93 维观测为 `q_rel29 + qd29 + gyro3 + gravity3 + previous_action29`。继承 `features.rs` 的 native→canonical 映射、缺失槽处理和原始 action 历史语义；episode 首帧初始化与运行中历史提交继续走现有 ledger。

67 维目标为参考 `q29 + qd29 + anchor_position3 + relative_anchor_rotation6`，窗口末端按现有规则钳制。目标根据当前实际 anchor 姿态构造，不预先把参考假定为实时机器人状态。

输入保持原始特征数值；归一化已在派生图中保留或等价折叠，调用方不得再次归一化。输出仍为 29 维，不因 Q1 只有 22 个有效关节而改变公共 action 契约。

## 4. 固定与动态配置

| 类别 | 内容 | 更新方式 |
| --- | --- | --- |
| 图内固定 | 五组统计/形态数组、FiLM 与固定形态贡献 | 跟随模型版本，变更需重新生成并验证派生图 |
| 模型配套 | 原始 `q1.json`、translator、默认关节位置、action scale、IMU/anchor/FK 定义 | 不可变文件，摘要绑定到该模型包 |
| 动作资源 | 动作目录、参考数据、起身窗口、任务结束行为 | 独立资源摘要，必须满足该特征契约 |
| 运行配置 | ORT 线程、CPU provider、输入/推理日志配置、资源选择 | 本地显式配置；ARM 性能验证后确定线程数 |
| 实时输入 | 观测、上一动作、参考窗口、当前 anchor | 每周期更新，绝不冻结 |
| SDK 执行 | 写入权限、PD、机械限制、期限、停止 | 属于 robot-runtime，不由模型包或页面授予 |

以下为拟议 `model.json` 的关键字段，摘要占位符在正式打包时必须替换为实际值：

```json
{
  "schema": "embodied.blinkmorph.model/v1",
  "role": "motion",
  "robot": "q1",
  "interface": "blinkmorph-motion-q1/v1",
  "capabilities": ["reference_motion", "trained_recovery_reference", "standing_reference"],
  "policy_hz": 50,
  "batch_size": 1,
  "model_file": "policy.onnx",
  "model_sha256": "<派生模型实际摘要>",
  "source_metadata": "source/q1.json",
  "frozen_inputs": ["obs_mean", "obs_var", "goal_mean", "goal_var", "morph"],
  "inputs": {
    "obs_history": {"dtype": "float32", "shape": [1, 930]},
    "goal_motion": {"dtype": "float32", "shape": [1, 670]}
  },
  "outputs": {"action_motion": {"dtype": "float32", "shape": [1, 29]}}
}
```

`policy_hz` 表示目标周期，不表示已经达到稳定性能；`capabilities` 表示软件接口支持范围，不是硬件动作资格。

对应的本地运行配置拟使用下列字段，均为待实施契约：

```json
{
  "schema": "embodied.blinkmorph.runtime/v1",
  "model_role": "motion",
  "model_release_sha256": "<发布清单实际摘要>",
  "execution_provider": "cpu",
  "ort_intra_threads": 2,
  "ort_inter_threads": 1,
  "reference_catalog": "<实际参考目录>",
  "reference_catalog_sha256": "<实际参考目录摘要>",
  "journal": "<部署日志目录>"
}
```

线程数 2 是对照测试起点；实际 ARM 配置需实测，不能据此硬编码为最优值。参考目录必须按该模型的关节顺序、目标版本和 50Hz 数据验证，不能混用旧 BlinkMimic 的 594 维目标。

## 5. 页面流程与继承项

模式 1 自动绑定此模型及其有效配置。用户选择动作并点击播放，Controller 继续处理新鲜观测、准备、开始和许可；起身、停止回中立继续使用训练 policy，不改为 SDK 插值。

播放完成后继承已验证的任务结束策略及实际状态报告，不默认持续循环同一片段。失能、源/反馈过期和操作许可撤销沿用 runtime 停止。正常发布只对新绑定/序号下发新目标，不重复发送旧目标来填满发送频率。

## 6. 数值与性能验收

基准始终是原始 ONNX 的 `action_motion`。逐项比较全部 29 维，额外检查 22 轴目标转换、模型原始输出与实际请求目标的区别。原始导出样本、扰动和压力输入、线程配置及模型摘要保留在报告中。

已有本地测试：1,674 组案例分别在 1/2/4 线程下比对，最大绝对误差 `3.0517578125e-5`，`atol=1e-4, rtol=0`，没有超阈值输出。详见[一致性报告](../../artifacts/q1/profiling/2026-11-15-local-blinkmorph/parity-validation/report.json)。不是逐位相同，不等于 Torch JIT 对照、ARM64 对照或真机动作验收。

正式发布前在 ARM64 上重复数值/算子测试，并测量观测构造、模型调用、审计、RPC、SDK 收据在内的完整周期。50Hz 的周期预算为 20ms；报告 P50/P95/P99、最大值及超时次数，不以平均耗时替代稳定性结论。
