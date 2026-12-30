---
name: evidence-driven-gripper
description: "Evidence-driven dual-arm OmniPicker gripper operating doctrine for retail manipulation: distinguish alignment, contact, and grasp attachment; verify lift before transport; maintain a compact evidence ledger."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - list_skills
  - read_skill
  - x2_ik_locate_target
  - x2_ik_run_grasp
  - x2_ik_run_place
  - x2_arm_reach_pose
  - x2_hand_claw_control
  - x2_get_robot_state
  - x2_reset_neutral_stand
  - finish_task
  - robot_stop
---

# 证据驱动的夹爪操作总纲（Evidence-Driven Gripper）

本纲领适用于灵犀 X2 双臂 + OmniPicker 平行夹爪在商超货架/台面执行的所有抓取、搬运与放置任务。核心原则：**只相信多模态视觉与硬件反馈共同证实的物理事实，绝不把“工具调用成功返回”等同于“物体已抓稳或任务已完成”。**

## 1. 严格区分三个物理阶段
1. **对齐（Aligned）**：末端到达目标附近或预抓取点，但手指尚未夹持物体；此时 `point_base` 误差小只代表轨迹到位。
2. **接触（Contacted）**：夹爪闭合碰到物体表面；OmniPicker 没有触觉阵列，仅凭手指闭合动作不能保证重心已锁死。
3. **抓取附着（Attached / Secured）**：必须同时满足以下证据才可判定真正抓稳：
   - **硬件开度证据**：`claw_feedback` 停在合理物体宽度区间（**未空合到底**，即显著高于闭合下限 `~0.05`，且未卡死在全开 `~1.0`）；
   - **抬起后视觉证据**：`x2_ik_run_grasp` 完成 8 cm 垂直抬升后，在下一轮自动附带的 `wrist_{left,right}_rgb` 微距图和 `front_center` 中眼图中，能清楚看到物体随夹爪离面悬空，而非留在原处。

## 2. 俯视 + 腕部双视角闭环伺服与抬起验证后再搬运
- **善用 `rgbd_rgb_zoom*` 俯视特写 + `wrist_{left,right}_rgb` 真实双指画面**：每轮抬臂观测均自动附带【42° 俯视 2.0× 特写 `rgbd_rgb_zoom*`（专门看手爪与目标在水平面上的 `±X` 前后与 `±Y` 左右位置）】以及【`wrist_{left,right}_rgb`（直接看画面下方伸出的真实两根黑色夹爪手指，专门看高度 `±Z` 与两指居中）】和实测 `left_tcp`/`right_tcp`。不依赖开环 3D 定位，直接通过双视角反复调用 `x2_arm_reach_pose(delta_base=..., claw=1.0)` 闭环逼近，双视角都确认两根张开手指已从两侧包住物体，再调用 `x2_ik_run_grasp(stage="close_lift")` 原地闭爪验证并抬升。
- **严禁空抓盲抬**：若 `close_lift` 或 `full` 返回 `grasp_detected == false` 且 `stayed_near_target == true`，手臂会保持在目标附近不盲抬；此时先核对当前 `left_tcp`/`right_tcp` 高度与腕部图偏移做小步修正，**严禁在未看 `tcp` 坐标时叠加 `+0.15m~+0.25m` 向上增量把手臂抬到半空**。
- 严禁在尚未看图确认物体悬空前，直接调用 `x2_set_mode(mode="stand")`、`x2_reset_neutral_stand`（会张爪！）或开始 `x2_locomotion_move`。
- 若发现抓空或物体歪斜即将滑落：先原地张爪释放或回退安全高度，调用 `read_skill("grasp-geometry/SKILL.md")` 调整抓取点，再重新定位抓取。

## 3. 双臂同侧分工规则
- 在 `base_link` 骨盆系中，`+Y` 为机器人左手侧（画面左半边），`-Y` 为机器人右手侧（画面右半边）。
- 默认严格遵守**同侧抓取**：`y >= 0` 用 `left` 臂，`y < 0` 用 `right` 臂，避免跨中线自碰撞与奇异姿态。
- 仅在 `|y| < 0.08m`（正中线附近）或同侧臂因货架/障碍阻断时，才考虑换另一侧臂，并在动作前核查 `reachable`。

## 4. 轻量证据账本（每步决策前心算核对）
在每次决定下一步动作前，先核对 4 项最新实测证据：
1. **双视角对齐证据**：`rgbd_rgb_zoom*` 俯视图里两指是否在水平面（`X/Y`）已包住目标，且 `wrist_{arm}_rgb` 里目标是否在两指正中且高度（`Z`）平齐。
2. **当前本体状态**：当前处于 `stand` 还是 `upper_body`、实测 `left_tcp`/`right_tcp`、左右 `claw_feedback` 当前开度。
3. **阻塞/故障证据**：上一步是否出现 `collision_blocked`、IK 超差或关节跳变拒绝；若有，先按 `motion-recovery/SKILL.md` 分诊，禁止原参数盲目重发。
4. **安全与权限证据**：若 `runtime_read_only == true` 或处于 `dry_run`，只做预览，严禁宣称已完成真实抓取。

## 5. 持续闭环微调与安全中断原则
- 若闭爪抓空，系统会自动原地张爪停在目标附近（不会盲目撤回）；请直接结合 `rgbd_rgb_zoom*` 俯视图与 `wrist_{arm}_rgb` 真实双指画面判断偏差方向继续微调并重试，**不设“2 次失败就放弃”的限制**；仅当目标触及臂展极限或被障碍阻挡时，才按需微调底盘站位或换臂继续。
- 收到任何急停或人声打断信号，立即调用 `robot_stop`。
