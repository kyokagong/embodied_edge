# BlinkMorph PICO 模型与配置说明

状态：设计及本地实现说明；PICO H1 独立图已在本地生成并通过数值对照，未做真实遥操验收。所属方案：[双模型与控制台双模式](2026-11-15-blinkmorph-dual-model.md)。

生成器产物：`resources/policies/q1/blinkmorph-split/6000-q1/human_h1.onnx` 及同名 JSON 配置说明。现行兼容装配入口与本设计 schema 的差异见[本地生成与装配](../deployment/blinkmorph-split.md)。

## 1. 功能定位

本模型根据实际机器人观测和 PICO 转换得到的五点因果 H1 人体目标，输出 Q1 的下一步原始 action，用于模式 2 的实时人体跟随。数据记录由[遥操采集会话](blinkmorph-teleop-dataset.md)完成，模型文件本身不包含录制器。

输入设备为双手柄加左右踝 Tracker，骨盆来自 SDK 估算。模型使用 pelvis、左右踝、左右腕五个解剖槽，但不能把它称为五枚独立实测追踪器或实测腰部 Tracker。现有事实以[PICO PC 接线](../teleoperation/pico-pc.md)为准。

本模型不读取动作片段或计算 motion encoder，不自行选择舞蹈、起身轨迹，不提供任意姿态自动起身。公共起身/回中立请求由动作模型串行处理，完成后等待用户显式开始遥操。

## 2. 派生方案

从与动作模型相同的原始 Q1 BlinkMorph 6000 ONNX 提取 `action_human` 依赖子图，保留 human encoder、共享 decoder 的人体调用和必要的 reference head。删除 motion encoder 及 `goal_motion` 输入。

冻结配套的 `obs_mean/var`、`human_mean/var`、`heading_mean/var` 和 `morph`，按 Q1 固定形态折叠 FiLM 与形态偏置。固定 batch=1。H1 图固定五点、当前帧及有效 heading 掩码；缺失/过期/未授权输入必须在图调用前被拒绝，不能因为图内掩码已固定就放过来源校验。

逻辑角色拟为 `pico_h1`，接口拟为 `blinkmorph-human-h1-q1/v1`。这是五点 H1 专用接口，不声明支持任意可见点组合、未来帧预测或其他人体模式。

## 3. 拟定模型 ABI

| 名称 | 类型/形状 | 含义 |
| --- | --- | --- |
| `obs_history` | float32 `[1,930]` | 机器人实际观测历史，与动作模型使用同一观测契约 |
| `goal_human` | float32 `[1,2160]` | 10 帧 × 24 槽 × 9 维人体目标特征，按现有 H1 构造 |
| `human_heading` | float32 `[1,60]` | 10 帧 × 6 维人体相对机器人 anchor 的朝向特征 |
| `action_human` | float32 `[1,29]` | canonical 顺序、缩放前的原始 action |

保留现有 2160/60 维原始特征接口，复用 `features::human_h1`，避免同时改变特征构造与图 ABI。归一化仍在图内或其等价折叠中完成，调用方不重复归一化。

冻结的掩码为 `human_point_mask` 仅槽 `[0,7,8,20,21]` 为 true、`human_frame_mask` 仅第 0 帧为 true、`human_heading_mask=true`。未来帧仍按现有函数做有限的重复 padding，不构造虚假未来人体测量。

后续可在图内部对第一层做 H1 专化：只有 45 维点特征和 6 维 heading 动态有效，其余零列与固定掩码贡献可消除或合入偏置。即使内部收缩为 51 个动态特征，第一版外部接口仍保持上述三输入。该优化须单独对原始 H1 分支验算，不把通用随机掩码测试当作固定 H1 的正确性依据。

## 4. 配置说明

| 类别 | 内容 | 管理方式 |
| --- | --- | --- |
| 图内固定 | 七组统计/形态数组及三组 H1 掩码 | 模型版本绑定，单独记录冻结值摘要 |
| 本体资料 | 原始 Q1 JSON、translator、默认位置、action scale、IMU/anchor/FK | 与动作模型源资料一致并校验摘要，派生包分别可追溯 |
| 输入特征 | `human_h1` 特征版本、单位、坐标和 canonical 槽位 | 模型配置声明，接收端与策略服务核对 |
| PICO 来源 | 设备/stream、PC receiver、标定 hash/epoch、部件角色、时钟映射和许可 | 运行时绑定，不能冻结成一个虚假的有效样本 |
| 数据采集 | 任务标签、会话 ID、记录容量与持续时间、最终文件索引 | 单独的会话配置，不属于网络权重 |

拟议 `model.json` 关键字段如下，尚不被当前 loader 接受：

```json
{
  "schema": "embodied.blinkmorph.model/v1",
  "role": "pico_h1",
  "robot": "q1",
  "interface": "blinkmorph-human-h1-q1/v1",
  "capabilities": ["human_five_point_h1"],
  "policy_hz": 50,
  "batch_size": 1,
  "model_file": "policy.onnx",
  "model_sha256": "<派生模型实际摘要>",
  "source_metadata": "source/q1.json",
  "input_profile": "pico-four-point-sdk-pelvis/v2",
  "pelvis_origin": "sdk_estimated",
  "frozen_inputs": [
    "obs_mean", "obs_var", "human_mean", "human_var", "heading_mean", "heading_var", "morph",
    "human_point_mask", "human_frame_mask", "human_heading_mask"
  ],
  "inputs": {
    "obs_history": {"dtype": "float32", "shape": [1, 930]},
    "goal_human": {"dtype": "float32", "shape": [1, 2160]},
    "human_heading": {"dtype": "float32", "shape": [1, 60]}
  },
  "outputs": {"action_human": {"dtype": "float32", "shape": [1, 29]}}
}
```

本地运行配置拟使用：

```json
{
  "schema": "embodied.blinkmorph.runtime/v1",
  "model_role": "pico_h1",
  "model_release_sha256": "<发布清单实际摘要>",
  "execution_provider": "cpu",
  "ort_intra_threads": 2,
  "ort_inter_threads": 1,
  "pico_state": "<实际本机loopback转接地址>",
  "receiver_profile": "pico-four-point-sdk-pelvis/v2",
  "receiver_config_id": "<已核实的receiver配置ID>",
  "collection_profile_id": "<后端采集配置ID>",
  "journal": "<部署日志目录>"
}
```

时钟、来源资格、标定内容和失效期限仍按原有受信接收契约校验，不能用上述配置 ID 自行证明 verified。原始 SDK Body 部件的未知时间、质量继续标为未知。

## 5. 运行流程

1. 在 PC 通过已有唯一 SDK 订阅者分发人体数据，检查真实来源、四点角色、SDK 骨盆、标定与时间。页面预览可用不等于这一步完成。
2. 将五个槽的有效位姿转换成原始人体特征，用实际机器人 anchor 构造 heading；实际机器人观测与 PICO 数据分别检查保鲜。
3. 创建或恢复显式采集准备流程，确认各记录器可用；用户点击开始后建立新的 episode 和 source/model binding。
4. 每周期仅执行 PICO 模型，记录人体序号、机器人观测序号、完整输入、29 维输出与 22 轴目标。原始 action 历史沿用执行 ledger 的成功发布提交语义。
5. 来源失效、标定 epoch 变化、时钟映射过期、许可撤销等继续走现有停止路径。采集记录中断原因，重新连接后不自动继续旧 episode。

`synthetic`、`replay` 数据可用于本地数值/回放验证，来源标签不得升级为 native 真机控制资格。PC 接收时间不能冒充 PICO 传感采样时间。

## 6. 验收要求

独立图与原始 ONNX 的 `action_human` 比较全部 29 维输出；采用现有 `atol=1e-4, rtol=0` 作为第一轮数值标准，覆盖导出样本、真实录制输入、有效 H1 扰动、机器人历史和边界姿态。优化器关闭/开启及不同线程配置分别记录。

对输入不满足 H1 契约的情况，验证接收端和策略层拒绝而非测试模型继续运行。将压缩第一层视为独立转换步骤，单独保留误差证据。

PICO 图需独立 profiling，确认不存在 motion encoder 计算，再在 ARM64 上测完整 20ms 周期及源延迟。动作图已有一致性与速度结果不能代替 PICO 图的结论。原始来源接线、shadow 推理、采集完整性与真实遥操效果分别验收。
