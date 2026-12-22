---
name: motion-recovery
description: "Diagnose and recover from IK failures, waypoint joint-jump rejections, Depth+LiDAR collision_blocked errors, and URDF/runtime blockers without blind retries."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_get_robot_state
  - x2_ik_locate_target
  - x2_ik_run_grasp
  - x2_ik_run_place
  - x2_arm_reach_pose
  - x2_reset_neutral_stand
  - x2_locomotion_move
  - robot_stop
  - read_skill
---

# 运动异常分诊与恢复（Motion Recovery）

当 `x2_ik_run_grasp`、`x2_ik_run_place`、`x2_arm_reach_pose` 或 `x2_set_mode` 返回失败时，**严禁原参数直接重试**。必须先根据返回 JSON 中的错误类型分诊，再执行针对性恢复。

## 1. 故障类型分诊表
| 返回特征 / 原因 | 物理含义 | 恢复策略 |
|---|---|---|
| **`collision_blocked`**（含障碍物点/连杆信息） | Depth + 3D LiDAR 实时体素地图检测到规划路径与桌面、货架层板、箱子或邻品净空不足 `< 2.5 cm` | 1. 检查 `point_base[2]` 是否贴桌面过近（应高于台面 `>= 4 cm`）；<br/>2. 若是高抬阶段撞上层板，改用低幅抬升+水平退出（见 `grasp-geometry/references/contact-calculation.md`）；<br/>3. 若机械臂连杆被侧方货架挡住，先收臂并微调站位（侧移/小幅转向）让出通道，或换另一侧手臂。 |
| **`target_out_of_arm_workspace` / `reachable == false`** | 目标超出 `x∈[0.10,0.54]m`、`y∈[-0.55,0.55]m`、`z∈[-0.12,0.72]m` 或肩距 `0.55m` | 转入 `read_skill("reachability-and-recovery/SKILL.md")`：收臂 → 切 `stand` → `x2_locomotion_move` 调整站位 → 停稳后重新定位。 |
| **IK 不收敛 / 位置误差超限** | 目标位于臂展边缘奇异区，或接近 `urdf_limit_margin_rad (0.03 rad)` 硬限位 | 1. 若 `x > 0.48m`，优先向前走近 `10~15 cm` 而不是硬解极限 IK；<br/>2. 若手臂当前处于扭曲姿态，先收回到中性预备姿（空臂用 `x2_upper_body_preset(preset="ready_pick")`）再重新规划。 |
| **关节跳变拒绝（`max_waypoint_joint_jump_rad > 1.6`）** | 当前关节构型与目标构型之间存在肘部翻转（分支切换），直接插值会甩臂 | **绝不强行绕过**。先分两步走中间过渡点（例如先退到胸前中立区，再伸向目标），或先调 `ready_pick` 建立标准肘部自然弯曲构型。 |
| **`mode_switch_timeout` / `MovingBusy` / `MotionBusy`** | 机器人正在行走未停稳，或上肢尚未回收导致无法切换 `STAND_DEFAULT` / `UPPERBODY_REMOTE_SPLIT` | 1. 调 `x2_get_robot_state` 核对 `runtime_state` 与 `mc_action`；<br/>2. 需回站立时优先调 `x2_reset_neutral_stand`（会自动平滑收臂再切站立）；<br/>3. 若持续卡死或有外部抢占，调 `robot_stop` 并向用户回报。 |
| **`preflight_refused:runtime_read_only` / `preflight_blocked` / `preempted_by_external_source`** | 硬件只读、遥控手柄 `rc` 抢占控制权或存在 HDS 告警 | **立即停止动作尝试**，调用 `finish_task(status="blocked", summary=...)` 如实透传原始 blocker，等待人工处理。 |

## 2. 强制升级规则
- 针对同一子目标，经过 **2 次不同策略的恢复仍失败**时，停止继续试探，优先确保机器人处于安全停稳姿态（空臂时可 `x2_reset_neutral_stand`），然后通过 `finish_task(status="failed" 或 "blocked")` 汇报具体卡点与观测证据。
