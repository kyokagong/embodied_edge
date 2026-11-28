# BlinkMorph 双模型的本地生成与装配

当前可复用的优化脚本、依赖安装、独立输出复核和性能 profiling 命令统一见[BlinkMorph模型优化脚本使用](blinkmorph-model-optimization.md)。

本页记录最初本地交付阶段；后续Q1部署、ARM64模型数值检查和真实站姿范围见[连续站姿与自动停止排查](2026-11-16-q1-continuous-standing.md)。下文“未部署”等表述仅指该阶段。

本次仅完成本地代码和测试，未连接或部署 Q1。`robot-runtime` 和执行协议保持原样。

## 实现与设计稿的最小差异

保留现行 runner/v1、blinkmorph-v1、原模型包和 RPC；增加可选 `policy.split_models`，不引入新的服务或全套 v2 发布格式。原模型包提供参考、原始 JSON 与 SDK 绑定的逻辑包身份，派生图由独立 manifest SHA256 绑定。SDK `model_package` 仍是原逻辑包 ID，实际活动图按 `mode` 选择，图角色与两个图的摘要保留在状态 `metrics.model_artifacts` 及完整推理日志中。切换/准备重置历史，按现有停止确认和新任务代际处理。

未配置 split_models 时兼容原双输出模型；配置后仅加载两个单分支 ORT session，不额外加载原图、不并发推理。两个图均预热后服务才报告就绪。公共起身/回中立继续使用动作模型。

## 本地模型生成

使用已有包含 NumPy、ONNX、ONNX Runtime 1.23.2 的隔离 Python 环境运行，不需要 Torch JIT：

```bash
python scripts/q1/export-blinkmorph-split.py \
  --source resources/policies/q1/blinkmorph/q1-blinkmorph-6000-16b375b0e98f3f80/bundle \
  --destination resources/policies/q1/blinkmorph-split/6000-q1
```

目标目录必须不存在。脚本生成 `motion.onnx`、`human_h1.onnx`、各自 JSON 功能说明以及 `manifest.json`。原文件不覆盖；派生模型为本地生成资源，不作为源码提交。manifest 绑定原 ONNX、原 JSON 及两个图摘要，loader 检查摘要、角色和固定输入输出 ABI。

- 动作图：输入 `obs_history[1,930]`、`goal_motion[1,670]`；输出 `action_motion[1,29]`。支持参考动作、训练起身、站立参考。
- PICO H1 图：输入 `obs_history[1,930]`、`goal_human[1,2160]`、`human_heading[1,60]`；输出 `action_human[1,29]`。五点、当前帧及 heading 掩码固定；进入图前仍要求完整有效的 H1 来源。PICO 图本身不执行预设动作。

两图均冻结同体参数、折叠 FiLM 与固定形态偏置，保持原 action 映射。每图生成时对原分支做 260 组数值对照，最大绝对误差要求小于等于 `1e-4`。实际报告和摘要放在生成目录；N95 数值/性能不代表 ARM64 已通过。

## 可选打包与配置

生成后可在原离线构建命令追加 `--split-models resources/policies/q1/blinkmorph-split/6000-q1`。该选项仅将派生资源放进密封服务包，安装工具据实际 manifest 摘要添加 split_models 配置；不启动动作、不改变 SDK 配置。未传选项则保留原打包行为。安装仍需单独获得部署授权，本轮未执行打包/安装。

完整字段见[装配示例](../../config/runtime/q1-blinkmorph-split.example.json)。占位符需按实际部署填写，不能直接启动示例。PICO 状态 receiver 与原始预览/录制地址是不同职责，即使转发在同一台机器也不能混淆；当前 legacy 原始预览仍不具备 native H1 资格。

## 页面与采集

页面提供动作跟随和 PICO 遥操采集两模式。模式切换先停止、确认后提交新模式；仅切换不开始动作。PICO 主按钮在准备通过后启动有 collection ID 的 PC 原始录制，等待录制就绪，再开始遥操。原始录制的归属检查防止诊断页面误停另一个采集者。停止先经过现有 SDK 停止路径，再请求 PC 结束录制。

`policy.collection` 可选配置采集索引目录、PC loopback 原始录制控制和实际 SDK 日志目录。录制网络操作在独立线程，沿用策略 command/RPC，不阻塞推理线程。完整人体模型输入/29维输出、source/observation 序号与 collection ID 保留在现有策略审计，SDK 请求/发布/反馈仍在原日志，通过绑定关联，不经浏览器转存。

生成的 `manifest.json`、`summary.json` 关联 PC 录制和 Q1 策略/SDK 日志。`status=complete` 仅指录制协调正常结束；当前 `dataset_complete=false`、`alignment_quality=unknown`、`training_ready=false`：跨主机文件搬运、校验封存和离线时钟对齐尚需单独工具，不宣称已经导出完整训练集。PC 端也需使用支持 collection ID 的新版采集/预览服务；旧版只接受 action 字段，采集准备会明确失败，不会自动开始遥操。PC 现有 64MiB/300秒录制预算沿用并暴露；停止/预算耗尽/写入失败会结束采集，不静默继续。

## 验证边界

可在无设备环境跑 Rust 双模型黄金输入对照、摘要拒绝、H1校验、录制归属、PC假服务及页面流程回归。源码与SDK契约不因这些测试变为真机合格；Q1开机后仍需在独立授权下验证 ARM 数值/完整周期、实际 receiver/许可、SDK执行资格和记录对齐。

## 离线文件封存

将 PC 原始录制文件复制到本地（本工具不执行 SSH）后，使用 `scripts/q1/export-teleop-collection.py --summary <采集summary.json> --pc-directory <PC原始目录> --policy-directory <策略session目录> --sdk-directory <SDK session目录> --destination <新的导出目录>`。工具核对 collection ID 和 PC 原始分片摘要，封存三路文件及其 SHA256；不覆盖已有目的目录，不删除源记录。SDK/策略仍在追加时按导出开始的文件大小取完整 JSONL 行，遇到不完整尾行标记 `dataset_complete=false`。

导出包含指定 session 目录的完整文件快照，可能含该 episode 前后记录，不声称已经按帧对齐或清洗；需要利用 binding、人体/观测/目标序号进行后续离线对齐。`dataset_complete` 仅是文件完整性，不是训练可用或真实动作合格，`training_ready` 保持 false。协议保留未知传感时间和SDK骨盆来源，不将采样未知改为已验证。
