---
name: return-to-start
description: "Safely return Lingxi X2 arms, head, and claws to neutral stand (empty-hand vs carrying-item rules) before locomotion or task completion."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_reset_neutral_stand
  - x2_upper_body_preset
  - x2_arm_reach_pose
  - x2_set_mode
  - x2_get_robot_state
  - robot_stop
---

# 安全复位与收臂归位（Return to Start）

灵犀 X2 在结束任务或从上肢操作切回平地移动（`STAND_DEFAULT`）前，必须规范回收手臂。本技能严格区分**空臂归位**与**持物收臂**两种场景。

## 1. 空臂归位（双手未持有物品）
- **标准动作**：直接调用 `x2_reset_neutral_stand`。
  - 该工具会依次完成：平滑将双臂收回自然下垂中位姿 → 头部回正 → 双爪张开 → 可靠切换回 `STAND_DEFAULT` 稳定站立态（内置忙态退避，避免 `MotionBusy`）。
- **前置核对**：
  1. 确认双爪确实已松开并脱离物体/货架（若手臂还伸在封闭货架内部，先用 `x2_arm_reach_pose(delta_base=[-0.12, 0, 0])` 水平退出货架外部净空区，再调 `x2_reset_neutral_stand`，防止收臂时肘部刮倒货架商品）。
  2. 执行后通过下轮画面或 `x2_get_robot_state` 确认已回到 `STAND_DEFAULT` 且双臂自然垂于体侧。

## 2. 持物收臂（一只手正抓稳商品，需要移步搬运）
- **绝对红线**：**持物状态下严禁调用 `x2_reset_neutral_stand` 或 `x2_hand_claw_control(..., 1.0)`**，因为 `x2_reset_neutral_stand` 会自动张开双爪导致商品坠落！
- **安全携物准备步骤**：
  1. 确认商品已通过 `state-verification/SKILL.md` 核验抓稳。
  2. 如手臂伸出过远，先用 `x2_arm_reach_pose(arm=..., point_base=[0.26, ±0.22, 0.28], max_vel_rad_s=0.35)` 将持物手平滑收回胸前舒适携带区（不遮挡头部中眼/双目视线，也不碰撞躯干）。
  3. 确认当前处于安全停稳态后，再评估是否需要调 `x2_set_mode(mode="stand")`（注意：切回 `STAND_DEFAULT` 后厂商运控会接管上肢姿态；如当前固件在 `STAND_DEFAULT` 下会复位上肢或松爪，应先小步验证或避免在不可靠模式下长距离携物，必要时向操作员确认）。

## 3. 任务结束态检查
- 若用户要求“拿起来给我看看 / 拿在手里”，完成后保持上肢稳态即可，不要画蛇添足地调用 `x2_reset_neutral_stand` 把刚抓到的东西扔掉。
- 若用户要求“放回原处 / 放下并归位”，必须在确认放置稳固、松爪脱离后，再执行空臂 `x2_reset_neutral_stand`。
