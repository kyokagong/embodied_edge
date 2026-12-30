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
| **`collision_blocked`**（含 `colliding_link`、`obstacle_direction`、`obstacle_point_base_m`、`z_surface_m`） | Depth + 3D LiDAR 实时体素地图检测到规划路径中机械臂连杆或非接触段夹爪与障碍物/台面存在碰撞风险 | 1. 看 `colliding_link` 与 `obstacle_direction`：若是大臂/肘部/前臂被侧方障碍（`left_side_wall`/`right_side_wall`）或前方遮挡（`front_obstacle`）挡住，优先换 `approach='inward'/'outward'`、换另一侧手臂，或收臂微调站位（小幅侧移/后退/转向）；<br/>2. 若是 `below_surface`（目标 `z` 低于支撑面 `z_surface_m`），核对视觉定位高度或适当抬高切入高度；<br/>3. 绝不原参数盲目重试，每次调整须改变策略（接近方向、手臂、目标微调或底盘站位）。 |
| **`target_out_of_arm_workspace` / `reachable == false`** | 目标超出当前站位下的机械臂实际可达包络（肩距上限约 `0.595m`） | 转入 `read_skill("reachability-and-recovery/SKILL.md")`：按需收臂切 `STAND_DEFAULT` → `x2_locomotion_move` 调整站位（支持前/后/侧移/转向，前进受自动避障刹车保护）→ 停稳后重新定位。 |
| **IK 不收敛 / 位置误差超限** | 目标位于臂展边缘奇异区，或接近 `urdf_limit_margin_rad (0.03 rad)` 硬限位 | 1. 若目标接近臂展边界，优先通过底盘微调改善距离或偏角，而不是硬解极限 IK；<br/>2. 若手臂当前处于扭曲姿态，先收回到中性预备姿（空臂用 `x2_upper_body_preset(preset="ready_pick")`）再重新规划。 |
| **关节跳变拒绝（`max_waypoint_joint_jump_rad > 1.6`）** | 当前关节构型与目标构型之间存在肘部翻转（分支切换），直接插值会甩臂 | **绝不强行绕过**。先分两步走中间过渡点（例如先退到胸前中立区，再伸向目标），或先调 `ready_pick` 建立标准肘部自然弯曲构型。 |
| **`mode_switch_timeout` / `MovingBusy` / `MotionBusy`** | 机器人正在行走未停稳，或上肢尚未回收导致无法切换 `STAND_DEFAULT` / `UPPERBODY_REMOTE_SPLIT` | 1. 调 `x2_get_robot_state` 核对 `runtime_state` 与 `mc_action`；<br/>2. 需回站立时优先调 `x2_reset_neutral_stand`（会自动平滑收臂再切站立）；<br/>3. 若持续卡死或有外部抢占，调 `robot_stop` 并向用户回报。 |
| **`preflight_refused:runtime_read_only` / `preflight_blocked` / `preempted_by_external_source`** | 硬件只读、遥控手柄 `rc` 抢占控制权或存在 HDS 告警 | **立即停止动作尝试**，调用 `finish_task(status="blocked", summary=...)` 如实透传原始 blocker，等待人工处理。 |

## 2. 自主恢复与安全收尾原则
- 根据工具返回的结构化几何与传感器诊断信息自主组合恢复策略（换接近方向、换臂、后退/侧移/转向微调站位、重新视觉观测），不因单次局部失败过早放弃。
- 严禁完全相同参数原地死循环重试；若尝试多类不同策略后确实存在物理不可达或不可绕开的安全阻挡，再确保机器人回到安全停稳姿态（空臂时可 `x2_reset_neutral_stand`），并通过 `finish_task(status="failed" 或 "blocked")` 如实汇报具体卡点与证据。
