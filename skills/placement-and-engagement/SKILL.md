---
name: placement-and-engagement
description: "Safe placement onto retail shelves, counters, or into shopping baskets using x2_ik_run_place: check clearances, approach from above, verify stable release without snagging."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_ik_locate_target
  - x2_ik_run_place
  - x2_arm_reach_pose
  - x2_hand_claw_control
  - x2_reset_neutral_stand
  - read_skill
---

# 放置与装篮操作（Placement & Engagement）

本技能适用于将已抓取的商品放回货架空位、放到收银台/桌面，或放入购物篮/容器内。

## 1. 优先使用多阶段避障放置工具
- 放置商品时**必须优先调用 `x2_ik_run_place(point_base, arm)`**，严禁直接用单步 `x2_arm_reach_pose` 向下猛砸或水平横扫穿过货架/箱子。
- `x2_ik_run_place` 会自动执行：**高位平移至放置点上方 → 垂直平稳下放 → 张开夹爪松手 → 垂直抬离 → 高净空安全撤回**。

## 2. 放置目标点（`point_base`）的选取原则
1. **放回原位**：直接复用本次任务中最初成功抓取前的 `point_base_m`（前提是底盘未移动；若底盘移动过，必须重新定位目标落点）。
2. **放到新桌面/货架空位**：
   - 先观察 `front_center` 确认目标落点无其他商品占据，且位于对应持物手臂的可达区内（`x ∈ [0.22, 0.48]m`，同侧 `y` 区间）。
   - 调用 `x2_ik_locate_target` 定位目标落点表面后，将 **`z` 向上抬高半个物体高度（约 `+0.04 ~ +0.08m`）**作为持物爪心的放置 `point_base[2]`，确保商品底部刚好轻触台面而不是被压入台面引发碰撞或倾倒。
3. **放入购物篮 / 开口容器**：
   - 先确认篮口中心位置与容器边缘高度；
   - 将放置点设在**篮口正上方偏内且低于篮口边缘 `2~4 cm`**（若篮壁较高会碰指尖，则停在篮口平面上方 `3~5 cm` 轻放，仅限不易碎商品）。

## 3. 封闭货架层板内的放置注意
- 若目标位于上方有遮挡层板的货架隔层，高位垂直下放可能被 `ObstacleMap` 判为与上层板碰撞（`collision_blocked`）。
- 应对策略：改用分段受控动作——先用 `x2_arm_reach_pose` 移动到隔层前方外侧同高度处 → 水平缓慢推入货架空位（`max_vel_rad_s <= 0.35`）→ 轻降 `2~3 cm` 至接触层板 → `x2_hand_claw_control` 张爪释放 → 水平缓慢退出货架后再收臂。

## 4. 释放后防挂带与复核
- 张爪后通过手腕微距图确认商品已站稳、无包装袋/提手钩挂在指尖，再撤回手臂或调用 `x2_reset_neutral_stand`。
- 完整核验标准见 `read_skill("state-verification/SKILL.md")`。
