# 高动态舞蹈参考动作零重训优化与部署说明

本文记录面向 Q1 与 Bumi 真机部署的高动态参考动作（`.npz`）零重训动力学可行性后处理方案、脚本入口、数值核对结果及换模型时的复现步骤。

> [!NOTE]
> 本文中的指标来自 `q1-v8-25000-deploy-20261212` 与 `bumi-v8-25000-deploy-20261212` 动作资产的离线处理与正运动学（FK）校验；软件构建与静态校验通过不代表真机舞蹈动作已完成实机验收。

## 1. 优化背景与问题证据

在 Q1 真机运行 `motiondecode_dance_Pendulum_Shake_2_81574456` 的 50 Hz 飞行日志排查中，排除 `LiftGuard` 误触发与 SDK 软限截断后，仍存在固定舞步（`ref=564/683/830/1039` 附近）的大幅晃动。直接检查原始参考 `.npz` 发现，高动态 MotionDecode 舞蹈片段本身包含逼近小型人形机器人静/动平衡边界的参考姿态与角速度尖峰：

- `Pendulum_Shake_2`：原始骨盆倾角峰值 `31.66°`（Q1）/ `28.02°`（Bumi），超过 `20°` 的帧数分别达 `296` / `112` 帧，最大关节角速度 `15.92` / `17.64 rad/s`。
- `30sexy`：原始骨盆倾角峰值高达 `62.08°`（Q1）/ `61.52°`（Bumi），最大关节角速度 `22.35` / `16.24 rad/s`。
- `Bloom_And_Fall_Flower_Shake` 与 `Unintentional`：原始骨盆倾角峰值 `25.9° ~ 32.1°`，最大关节角速度 `16.5 ~ 20.8 rad/s`。

在不重新训练策略模型的前提下，对参考轨迹执行统一的动力学可行性后处理，可在保留编舞节奏与主体舞感的同时，显著增加真机平衡裕度，并保持 Q1 与 Bumi 双机同步编舞帧数完全一致。

## 2. 零重训优化流水线

实现脚本：[scripts/optimize_motion_npz.py](../../scripts/optimize_motion_npz.py)（仅依赖 Python 标准库与 `numpy`，不接触硬件）。

### 适用范围
- **执行优化**：全部 `motiondecode_dance_*` 高动态舞蹈片段（当前共 4 支）。
- **保持原样（字节不变）**：`neutral.npz`、`fallAndGetUp*` 恢复窗口、`walk_*` / `turn_*`（方案 A 首尾中立桥接）与 `dance1_subject1..3`，避免破坏恢复窗口索引或中立位起止对齐。

### 四阶段处理步骤（默认参数）

1. **等比降速（`--speed 0.90`）**
   - 将时间轴拉长至 `round((N - 1) / 0.90) + 1` 帧（仍保持 `fps = 50`）：关节角与根节点位置做线性插值，根节点四元数做半球连续化后的 SLERP 插值。
   - 节奏放慢 `10%`，惯性离心力约下降 `19%`，同时给下肢关节提供约 `11%` 额外跟踪裕度。
   - **双机同步约束**：Q1 与 Bumi 对同一支舞必须使用相同的 `--speed`，保证优化后两台机器人的帧数与播放总时长逐帧一致（供 [scripts/sync_dance.py](../../scripts/sync_dance.py) 同步触发）。

2. **骨盆倾角 `C¹` 平滑软限幅（`--tilt-knee-deg 15.0`，`--tilt-max-deg 20.0`）**
   - 将根节点姿态分解为世界系纯偏航与局部倾角：`q_root = q_yaw * q_tilt`。
   - 对倾角幅值 $\theta$ 施加连续可微的 `tanh` 软饱和：
     - $\theta \le 15^\circ$ 时完全不变；
     - $\theta > 15^\circ$ 时平滑压缩为 $\theta' = 15^\circ + 5^\circ \cdot \tanh((\theta - 15^\circ) / 5^\circ) < 20^\circ$。
   - 完整保留水平朝向 `q_yaw` 与中小幅度律动，将 `27° ~ 62°` 的极限倾身拉回脚掌支撑多边形内。

3. **零相移低通平滑（`--cutoff-hz 4.5`，50 Hz 采样）**
   - 对 `joint_pos`、`root_pos` 与 `root_quat` 施加对称高斯核零相移低通滤波（边界采用边缘填充），无相位滞后，避免打乱双机节拍对齐，并削弱瞬时高角速度/加速度尖峰。

4. **精确正运动学（FK）与有限差分速度重建**
   - 修改前先用精确 FK 校验原始 `.npz` 所有 14 个连杆（Q1 使用 `q1.json` 中 `robot.fk`，Bumi 使用与 `crates/policy-runner/src/adapters/bumi/reference.rs::bumi_fk` 一致的 URDF 链），误差超 `1e-3` 直接中止。
   - 优化后按新 `(root_pos, root_quat, joint_pos)` 重算全部 14 个连杆的 `body_pos_w`、`body_quat_w`，并以 50 Hz 中心差分重算 `joint_vel`、`body_lin_vel_w` 与世界系四元数对数映射角速度 `body_ang_vel_w`，确保 `goal_motion` 与 `ref_feedback` 运动学 100% 自洽。

## 3. v8-25000 优化前后对比（2026-12-12）

本次针对 `q1-v8-25000-deploy-20261212` 与 `bumi-v8-25000-deploy-20261212` 的 4 支 `motiondecode_dance_*` 执行上述默认参数优化（`speed=0.90, knee=15°, max=20°, cutoff=4.5 Hz`），实测离线结果如下：

| 舞蹈名称 | 本体 | 帧数（前 → 后） | 时长（后） | 最大倾角（前 → 后） | `>20°` 帧数（前 → 后） | 最大关节角速度 `rad/s`（前 → 后） | 原轨迹 FK 校验误差 |
| --- | --- | --- | ---: | --- | --- | --- | --- |
| `motiondecode_dance_Pendulum_Shake_2_81574456` | Q1 | `1959 → 2177` | `43.54 s` | `31.66° → 18.73°` | `296 → 0` | `15.92 → 13.44` | `0.000000 m` |
| `motiondecode_dance_Pendulum_Shake_2_81574456` | Bumi | `1959 → 2177` | `43.54 s` | `28.02° → 18.78°` | `112 → 0` | `17.64 → 14.83` | `0.000001 m` |
| `motiondecode_dance_30sexy_7b395bf5` | Q1 | `1562 → 1735` | `34.70 s` | `62.08° → 18.81°` | `142 → 0` | `22.35 → 19.01` | `0.000000 m` |
| `motiondecode_dance_30sexy_7b395bf5` | Bumi | `1562 → 1735` | `34.70 s` | `61.52° → 18.83°` | `140 → 0` | `16.24 → 13.60` | `0.000001 m` |
| `motiondecode_dance_Bloom_And_Fall_Flower_Shake_88c97064` | Q1 | `1944 → 2160` | `43.20 s` | `27.43° → 18.74°` | `126 → 0` | `20.75 → 17.35` | `0.000000 m` |
| `motiondecode_dance_Bloom_And_Fall_Flower_Shake_88c97064` | Bumi | `1944 → 2160` | `43.20 s` | `25.91° → 18.74°` | `20 → 0` | `16.82 → 14.23` | `0.000001 m` |
| `motiondecode_dance_Unintentional_d0a5e41f` | Q1 | `2312 → 2569` | `51.38 s` | `32.05° → 18.76°` | `34 → 0` | `19.39 → 16.20` | `0.000000 m` |
| `motiondecode_dance_Unintentional_d0a5e41f` | Bumi | `2312 → 2569` | `51.38 s` | `30.61° → 18.80°` | `24 → 0` | `16.47 → 13.72` | `0.000001 m` |

## 4. 单文件执行与换模型部署清单

单条 `.npz` 离线优化命令示例：

```bash
python3 scripts/optimize_motion_npz.py \
  --robot q1 \
  --input /path/to/raw_dance.npz \
  --output /path/to/optimized_dance.npz \
  --speed 0.90 --tilt-knee-deg 15.0 --tilt-max-deg 20.0 --cutoff-hz 4.5
```

换新版模型或新增舞蹈片段部署前，必须按顺序完成以下核对：

1. **同步优化双机动作**：对 Q1 和 Bumi 的高动态 `motiondecode_dance_*` 使用相同的 `--speed`、`--tilt-knee-deg`、`--tilt-max-deg`、`--cutoff-hz` 参数处理，确认成对舞蹈的 `frames` 一致。
2. **重算完整性清单**：
   - **Bumi**：同步更新 `motions/catalog.json` 中的 `frames` 与 `sha256`，并重签包内 `SHA256SUMS` 与 `manifest.json`。
   - **Q1**：将优化后的动作与模型封装为 `resources/policies/q1/mimic/q1-mimic-<iter>-<sha16>`，重算 `compact-source/SHA256SUMS_ALL`、`bundle/SHA256SUMS_ALL` 与 `release.json`，并在 `scripts/q1/sdk-session.py` 的 `hoisted` 白名单登记新的 `(release_id, source_manifest_sha256, model_sha256)`。
3. **推理后端核对**：
   - **Bumi**（Jetson Orin）使用 `--engine onnx_cuda`，直接加速 `motion.onnx`。
   - **Q1**（RK3588）若模型包内提供了对应权重的 `motion.rknn` / `human_h10.rknn`，部署时应传入 `--engine rknn --rknn-core-mask 2`；若新版模型包尚未附带 `.rknn`，需先以 `--engine onnx` 验证或补充 RKNN 转换后再切 NPU。
4. **配套运行时实时性**：参考动作优化与运行时 50 Hz 实时性优化（核心绑定 + `SCHED_FIFO`、合并单次 `PermitAndTarget` RPC、异步 `sdk.json` 遥测、关闭非必要视觉进程）共同生效，缺一不可。
