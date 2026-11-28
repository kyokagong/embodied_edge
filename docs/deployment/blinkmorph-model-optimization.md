# BlinkMorph 模型优化脚本

本工具支持当前已验证导出结构的 Q1 BlinkMorph 6000、7000 和 20000，执行单分支导出、常量冻结、FiLM 折叠，以及与原模型的输出对比。只使用已有 ONNX、Q1 JSON 和导出验证输入，不需要 Torch JIT 或训练环境。脚本不连接 Q1、不创建 SDK/HAL publisher、不修改部署配置。

## 入口和依赖

在仓库根目录运行，Python 3.10–3.12：

```bash
python3 -m venv .local/blinkmorph/tools-venv
.local/blinkmorph/tools-venv/bin/python -m pip install \
  -r scripts/q1/requirements-blinkmorph-tools.txt
```

依赖固定为 NumPy 1.26.4、ONNX 1.19.1、ONNX Runtime 1.23.2。已有满足依赖的隔离环境也可直接使用；离线环境需预先准备这些包及其依赖。下文的 `python` 指该环境的解释器，例如 `.local/blinkmorph/tools-venv/bin/python`。

| 文件 | 用途 |
| --- | --- |
| `scripts/q1/export-blinkmorph-split.py` | 导出并验证两个优化模型；兼容原来的 `--source/--destination` 调用 |
| `scripts/q1/check-blinkmorph-split.py` | 独立重新对比输出，可选 CPU 基准和 ORT profiling |
| `scripts/q1/blinkmorph_model_tools.py` | 两个入口共用的数据、摘要、输入契约和验证逻辑 |
| `scripts/q1/requirements-blinkmorph-tools.txt` | Python 依赖版本 |

两个入口的 `--help` 无需加载模型，也无需安装模型依赖。

## 导出

`--source` 可指向原始 bundle，也可指向包含 `bundle/` 的不可变模型发布目录。必须能找到：

```text
model/q1/policy.onnx
model/q1/q1.json
validation/q1-parity-inputs.npz
```

```bash
python scripts/q1/export-blinkmorph-split.py \
  --source /home/kyokagong/models/blinkmorph_7000 \
  --destination resources/policies/q1/blinkmorph-split/7000-q1-new \
  --threads 2
```

目的目录必须不存在，并位于原发布目录之外。脚本先在临时目录生成、检查、对比两张图，两者均通过后才发布目标目录，最后写入 manifest。原始 ONNX、JSON 和验证输入均保持不变；不覆盖已有优化模型。

生成文件：

```text
motion.onnx
motion.json
human_h1.onnx
human_h1.json
manifest.json
```

| 图 | 运行时输入 | 输出 | 功能 |
| --- | --- | --- | --- |
| motion | `obs_history[1,930]`、`goal_motion[1,670]` | `action_motion[1,29]` | 参考动作、训练起身、站姿保持 |
| human_h1 | `obs_history[1,930]`、`goal_human[1,2160]`、`human_heading[1,60]` | `action_human[1,29]` | 双手柄、双踝 Tracker 加 SDK 估算骨盆的 H1 遥操 |

PICO 对应一张人体输入模型。双模型表示一张动作图加一张人体图；模式运行时只执行对应图。起身和回中立仍使用动作图。

每个 JSON 包含功能、输入输出、模型 SHA256、节点数、文件大小及原模型对比结果；manifest 绑定原 ONNX、原 JSON、验证输入和两张派生图的摘要，保持 `embodied.blinkmorph.split/v1` 契约。

## 优化内容与固定参数

1. 从原双输出图按输出依赖拆出动作和人体两个独立子图，batch 固定为 1。
2. 将 Q1 JSON 的九项常量写入图：`morph`，以及 `obs/goal/human/heading` 的 mean、var。关节反馈、IMU 构造的历史和当前目标仍是动态输入，没有冻结机器人当前姿态。
3. 人体图固定既有 H1 掩码：五点索引 `0,7,8,20,21`、仅当前帧和有效 heading。其他人体点数/时间窗需另行导出和验证，不能直接套用该图。
4. 将四层 FiLM 折叠进线性层。固定形态向量后，`g,b = split(Wfilm × morph + bfilm)`，`gamma = 1 + g`。对 `y = (Wx + bias) × gamma + b`，使用 `W' = gamma[:,None] × W`、`bias' = gamma × bias + b`。
5. 对两个首层中的固定形态拼接，将 `Wmorph × morph` 合并到 bias，去除该部分动态拼接和乘法，再清理无用节点。

不量化、不改动作缩放/关节映射、不重新训练。脚本检查既有四层解码器、节点和 Gemm 布局，**仅支持已验证的 Q1 导出结构**；未来权重若保持相同布局，可重新执行全量对比。换本体、改归一化、掩码或网络结构必须重新导出；布局不匹配时会明确失败，不尝试猜测。

## 必须进行的输出对比

导出自带逐图对比：默认每图 260 组，包括原包四组 golden 输入和 256 组固定随机种子的扰动输入，噪声标准差 0.2。每组都将优化图输出与同一次输入下的原 ONNX 对应输出比较；检查形状、双方有限值和最大绝对误差，阈值默认 `1e-4`。

独立复核已生成的目录，可使用不同种子：

```bash
python scripts/q1/check-blinkmorph-split.py \
  --source /home/kyokagong/models/blinkmorph_7000 \
  --models resources/policies/q1/blinkmorph-split/7000-q1 \
  --report-directory artifacts/q1/model-optimization/check-7000-new \
  --samples 260 --seed 20261117 --threads 2
```

检查器先核对原模型归属和派生模型摘要，再重新推理，**不信任 manifest 中历史的“passed”或误差值**。`--samples` 至少为 4，`--atol` 可收紧但不能放宽到大于 `1e-4`。失败返回非零；验证开始后发生失败会写 `failure.json`，不会生成成功的 `report.json`。报告目录必须是新目录，且不能写入输入模型目录。

## CPU 性能与 profiling

```bash
python scripts/q1/check-blinkmorph-split.py \
  --source /home/kyokagong/models/blinkmorph_7000 \
  --models resources/policies/q1/blinkmorph-split/7000-q1 \
  --report-directory artifacts/q1/model-optimization/profile-7000-threads2 \
  --threads 2 --benchmark-samples 500 --warmup 20 --hz 50 \
  --profile --profile-samples 20
```

`report.json` 包含每张图对比原模型的数值结果、原模型/优化模型的 P50/P95/P99/最大耗时、超过20ms次数、超周期次数、实际采样频率和逐次耗时。原模型也只请求对应输出，沿用 ORT 默认执行设置；不通过额外要求两个输出来放大优化收益。

基准使用 CPU provider、inter-op=1、intra-op 为 `--threads`，关闭线程池空转，与当前 runner 设置一致。可分别用 `--threads 1/2/3/4` 和新的报告目录比较。默认按50Hz节拍测试，慢周期重新定时，不补发突发推理。计时范围是预先准备好的 NumPy 输入调用 `session.run`；没有传感采样、Rust张量/日志、RPC或SDK发送开销，不能用它宣称机器人已经达到50Hz闭环。

profiling 在单独的有仪器开销的 pass 中进行，不计入前述基准。输出目录同时保存动作/人体图各自的原模型和优化模型 ORT JSON trace，以及报告中的 `top_operators` 汇总。profiling 包含冷启动；各算子的累计时间可能重叠，不能直接相加当作端到端延迟。`--profile` 和 `--benchmark-samples` 均可独立使用；不传时只做数值复核。

## 接入现有打包

```bash
bash scripts/q1/build-onboard-arm64.sh \
  --split-models resources/policies/q1/blinkmorph-split/7000-q1
```

构建仍使用既有 ARM64 环境，见[构建与部署](build-and-deploy.md)。新模型目录会产生新的摘要；不要手改旧 manifest 或沿用旧 SHA。原模型逻辑包 ID、参考资源和共享服务边界不变，配置仍使用 `policy.split_models.manifest/sha256`；示例见[装配配置](../../config/runtime/q1-blinkmorph-split.example.json)。本工具不执行部署，也不代表动作、PICO采集或闭环时序已经验收。

相关记录：[7000 本地交付](2026-11-17-blinkmorph-7000.md)、[双模型装配与采集](blinkmorph-split.md)、[Q1连续站姿与自动停止排查](2026-11-16-q1-continuous-standing.md)。模型运行参数和执行链路优化属于现有 Rust 服务，导出脚本不会改写这些服务。
