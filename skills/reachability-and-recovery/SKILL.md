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

## 1. X2 有效工作空间参考（`base_link` 骨盆系，以 `x2_ik_locate_target` 实测返回为准）
- **前向距离 `x`**：`[0.10, 0.595] m`（随实测 OmniPicker TCP 长度动态计算，**请以定位工具返回的 `reachable` 和 `max_shoulder_reach_m` 为唯一依据**；纸箱/桌面上物品在自动刹车净空下常处于 `0.42 ~ 0.58 m`，只要 `reachable == true` 即可直接尝试抓取）。
- **左右横向 `y`**：`[-0.55, +0.55] m`（`+Y` 左臂，`-Y` 右臂；舒适侧向带 `|y| ∈ [0.10, 0.38] m`）。
- **垂直高度 `z`**：`[-0.12, +0.72] m`（肩高约 `z = 0.397 m`）。
- **单臂肩心最大半径**：动态约 `0.595 m`（见工具返回 `max_shoulder_reach_m`）。

## 2. 抓取/放置前的自主调位与决策参考
收到 `x2_ik_locate_target` 返回后，结合实测坐标与周围环境自主决策：

| 诊断情形 | 判定条件 | 推荐对策 |
|---|---|---|
| **已在可达区** | `reachable == true`（含 `0.48~0.58 m` 的箱/桌上物品） | 直接切入 `x2_arm_preset(ready_pick)` 并调用 `x2_ik_run_grasp` 尝试抓取（底层 IK 与 3D 碰撞检查会真实把关；若遇碰撞再换方向、换臂或退半步调位）。 |
| **距离过远** | `reachable == false` 且 `x > max_shoulder_reach_m` | 1. 直接调 `x2_locomotion_move`（内置 LiDAR+RGB-D 自动刹车与停稳等待，会自动先切回 `stand` 收臂，不会撞上箱子/桌子）；<br/>2. 以 `vx = 0.25~0.30 m/s` 分段靠近，若触发自动刹车停稳（`stopped_early_by_brake=true`），说明已留出最佳抓取净空，立即重新 `x2_ik_locate_target` 评估即可。 |
| **贴太近 / 角度卡死** | 前方障碍卡住切入角或 `x < 0.22 m` | 后退（`vx_m_s = -0.25`）、侧移（`vy_m_s = ±0.50`）与原地转向（`wz_rad_s = ±0.78`）**不受前向刹车限制**，可随时退 15~20 cm 并侧移/微转重新对正目标，再复测定位。 |
| **横向偏出单臂舒适区** | `|y| > 0.38 m` 或目标在画面边缘 | 远距用原地转向 `wz = ±0.78 rad/s` 对正；近距优先侧移 `vy = ±0.50 m/s` 短时（`0.3~0.5 s`）微调，或直接换另一侧手臂。 |
| **同侧臂碰撞但目标近中线** | `|y| <= 0.15 m` 或一侧臂报 `collision_blocked` | 切换另一侧手臂（`left` ↔ `right`）、改换切入方向（`front`/`inward`/`outward`），或退半步微调站位。 |
| **高度超出物理上下限** | `z < -0.12 m`（贴地）或 `z > 0.72 m`（过高顶层） | 灵犀 X2 Phase 1 高级接口不支持深蹲/垫脚作业，如实通过 `finish_task(status="blocked", ...)` 说明高度超出物理臂展。 |

## 3. 持物状态下的移步安全红线
- **严禁在持物时调用 `x2_reset_neutral_stand`**（该接口会张开双爪导致商品掉落！）。
- 若已抓稳商品需要走到另一处货架/收银台放置：先确认商品在安全收拢高度（不挡视线、不碰腿部），再切换 `x2_set_mode(mode="stand")` 低速移动（详见 `return-to-start/SKILL.md`）。
