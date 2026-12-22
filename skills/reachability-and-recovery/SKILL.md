---
name: reachability-and-recovery
description: "Pre-check X2 arm workspace reachability (x<=0.54m) before grasping/placing; plan safe stand-mode locomotion repositioning or opposite-arm reassignment when out of reach."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_ik_locate_target
  - x2_locomotion_move
  - x2_reset_neutral_stand
  - x2_set_mode
  - x2_head_look
  - x2_get_robot_state
  - robot_stop
---

# 可达性预判与移步恢复（Reachability & Recovery）

灵犀 X2 双臂物理臂展有限，且**移动（`STAND_DEFAULT`）与上肢操作（`UPPERBODY_REMOTE_SPLIT`）为互斥模式**。本技能用于在发起 IK 动作前提前排除不可达目标，并规范“收臂 → 移步 → 停稳 → 重定位”的恢复闭环。

## 1. X2 有效工作空间硬边界（`base_link` 骨盆系）
- **前向距离 `x`**：`[0.10, 0.54] m`（**最佳舒适抓取带：`0.30 ~ 0.46 m`**；超过 `0.53m` 接近伸直奇异区，极易 IK 失败或撞肩限位）。
- **左右横向 `y`**：`[-0.55, +0.55] m`（`+Y` 左臂，`-Y` 右臂；舒适侧向带 `|y| ∈ [0.10, 0.38] m`）。
- **垂直高度 `z`**：`[-0.12, +0.72] m`（肩高约 `z = 0.397m`）。
- **单臂肩心最大半径**：`<= 0.55 m`。

## 2. 抓取/放置前的可达性分诊决策
收到 `x2_ik_locate_target` 返回后，按以下顺序判断：

| 诊断情形 | 判定条件 | 推荐对策 |
|---|---|---|
| **距离过远** | `reachable == false` 或 `x > 0.50m` | 1. 若当前在 `upper_body`（且未持物），先调 `x2_reset_neutral_stand` 收臂切回 `stand`；<br/>2. 参考 `recommended_step_forward_m`（或按 `x - 0.38m` 估算前进量），以 `vx = 0.25 m/s` 调 `x2_locomotion_move` 分段靠近（单次步进建议 `<= 0.4m`，防撞货架）；<br/>3. 停稳后**必须重新调用 `x2_ik_locate_target`**，再执行抓取。 |
| **距离过近** | `x < 0.20m`（贴太近导致肘部无空间折叠） | 先确保收臂在 `stand` 模式，调 `x2_locomotion_move(vx_m_s=-0.22, duration_s=0.6~0.8)` 后退 `12~18 cm`，再重新定位。 |
| **横向偏出单臂舒适区** | `|y| > 0.38m` 或目标在画面最边缘 | 若为远距，用原地转向 `wz = ±0.30 rad/s` 对正目标；若已在货架正前方，优先用侧移 `vy = ±0.50 m/s` 短时（`0.3~0.5s`）微调，再重新定位。 |
| **同侧臂被阻挡但目标近中线** | `|y| <= 0.12m` 且主手臂报 `collision_blocked` 或 IK 失败 | 尝试切换另一侧手臂（`left` ↔ `right`）执行，无需移动底盘。 |
| **高度超出上下限** | `z < -0.12m`（贴地）或 `z > 0.72m`（过高顶层） | 灵犀 X2 Phase 1 高级接口不支持深蹲/垫脚作业；**严禁强行下发超限坐标**，如实通过 `finish_task(status="blocked", ...)` 或对话告知用户高度超出当前机械臂可达范围。 |

## 3. 持物状态下的移步安全红线
- **严禁在持物时调用 `x2_reset_neutral_stand`**（该接口会张开双爪导致商品掉落！）。
- 若已抓稳商品需要走到另一处货架/收银台放置：先确认商品在安全收拢高度（不挡视线、不碰腿部），再切换 `x2_set_mode(mode="stand")` 低速移动（详见 `return-to-start/SKILL.md`）。
