---
name: reachability-and-recovery
description: "Check X2 arm workspace reachability (~0.595m shoulder reach) using visual context + live TCP; plan safe stand-mode locomotion repositioning or opposite-arm reassignment when out of reach."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_locomotion_move
  - x2_reset_neutral_stand
  - x2_set_mode
  - x2_head_look
  - x2_get_robot_state
  - robot_stop
---

# 可达性预判与移步恢复（Reachability & Recovery）

灵犀 X2 双臂物理臂展有限，且**移动（`STAND_DEFAULT`）与上肢操作（`UPPERBODY_REMOTE_SPLIT`）为互斥模式**。本技能用于在目标偏远或逼近臂展极限时，规划“收臂 → 移步调位 → 停稳 → 视觉伺服续抓”的恢复闭环。

## 1. X2 有效工作空间参考（`base_link` 骨盆系）
- **前向距离 `x`**：`[0.10, 0.595] m`（舒适抓取区约 `0.38 ~ 0.52 m`）。
- **左右横向 `y`**：`[-0.55, +0.55] m`（`+Y` 左臂，`-Y` 右臂；舒适侧向带 `|y| ∈ [0.05, 0.36] m`）。
- **垂直高度 `z`**：`[-0.12, +0.72] m`（肩高约 `z = 0.397 m`）。
- **单臂肩心最大半径**：约 `0.595 m`。

## 2. 抓取/放置前的自主调位与决策参考
结合 `front_center`、`rgbd_rgb` 俯视图、`floor_rgbd_corridor` 和实测 `left_tcp`/`right_tcp` 自主决策：

| 诊断情形 | 判定条件 | 推荐对策 |
|---|---|---|
| **已在舒适可达区** | 目标完整落在 `rgbd_rgb` 俯视图正前方中下部（未被画面上缘裁切），`floor_rgbd_corridor <= 0.45 m` 且 `x2_ik_locate_target` 返回 `reachable == true` | 直接用定位坐标调 `x2_ik_run_grasp(stage="pre_grasp", point_base=..., arm=...)` 入场，再结合 `rgbd_rgb_zoom*` + `wrist_rgb` 微调收口。 |
| **距离过远 / 伸臂报 `ik_not_converged`** | 目标在 `rgbd_rgb` 中看不到或紧贴画面最上缘被裁切、或 `floor_rgbd_corridor > 0.48 m`、或 `x2_ik_locate_target` 返回 `reachable == false` | 直接调 `x2_locomotion_move`（内置按速度自适应 LiDAR+RGB-D 自动刹车与自动回 `stand` 收臂），以 `vx = 0.22~0.28 m/s` 贴近至前方障碍约 `0.38~0.44 m` 停稳，再调用 `x2_ik_locate_target` 确认 `reachable == true` 后抓取。 |
| **贴太近 / 角度卡死** | 前方障碍卡住切入角或手臂贴胸口展不开 | 后退（`vx_m_s = -0.25`）、侧移（`vy_m_s = ±0.50`）与原地转向（`wz_rad_s = ±0.78`）**不受前向刹车限制**，可随时微调身位重新对正目标。 |
| **横向偏出单臂舒适区** | 目标偏在 `rgbd_rgb` 画面边缘 | 远距用原地转向 `wz = ±0.78 rad/s` 对正；近距优先侧移 `vy = ±0.50 m/s` 短时（`0.3~0.5 s`）微调，或直接换另一侧手臂。 |
| **同侧臂碰撞但目标近中线** | 一侧臂报 `collision_blocked` | 切换另一侧手臂（`left` ↔ `right`），或退半步/微侧移重新对正。 |
| **高度超出物理上下限** | 目标贴地（`z < -0.12 m`）或过高（`z > 0.72 m`） | 灵犀 X2 Phase 1 高级接口不支持深蹲/垫脚作业，如实通过 `finish_task(status="blocked", ...)` 说明高度超出物理臂展。 |

## 3. 持物状态下的移步安全红线
- **严禁在持物时调用 `x2_reset_neutral_stand`**（该接口会张开双爪导致商品掉落！）。
- 若已抓稳商品需要走到另一处货架/收银台放置：先确认商品在安全收拢高度（不挡视线、不碰腿部），再切换 `x2_set_mode(mode="stand")` 低速移动（详见 `return-to-start/SKILL.md`）。
