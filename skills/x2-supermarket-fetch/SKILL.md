---
name: x2-supermarket-fetch
description: "Composite supermarket fetch SOP combining memory lookup, x2-locomotion navigation, and x2-ik-manipulation grasping."
license: Apache-2.0
robot: lingxi_x2
required_capabilities:
  - manipulation.arm_sequence
  - vision.rgbd_rgb
allowed-tools:
  - list_skills
  - read_skill
  - memory_get_item_fact
  - memory_get_person
  - x2_locomotion_move
  - x2_head_look
  - x2_ik_locate_target
  - x2_ik_run_grasp
  - x2_ik_run_place
  - x2_arm_reach_pose
  - x2_hand_claw_control
  - x2_reset_neutral_stand
  - x2_get_robot_state
  - finish_task
  - robot_stop
---

# X2 超市商品拿取 5 步 SOP

1. **查记忆与判方位**：按需调用 `memory_get_item_fact` 查询商品所在货架与库存，并结合本轮自带的 `front_center` / `stereo_left` / `stereo_right` 画面确认目标方位与多商品身份。
2. **站位对齐与可达性预检**：调用 `x2_ik_locate_target` 测出 3D 坐标与 `reachable`。若距货架过远或 `reachable == false`，先确保安全收臂并在 `stand` 模式下调用 `x2_locomotion_move` 走到工作带（`x ∈ [0.30, 0.46]m`）停稳后**重新定位**（详见 `read_skill("reachability-and-recovery/SKILL.md")`）。
3. **避障定位与抓取/放置**：严格遵循同侧臂规则调用 `x2_ik_run_grasp`（或 `x2_ik_run_place`）。如遇抓空、滑落、碰撞阻断或特殊包装形态，先调用 `read_skill` 查阅 `grasp-geometry/SKILL.md`、`motion-recovery/SKILL.md` 或 `tool-selection/SKILL.md`，禁止原参数盲目重试。
4. **证据闭环核验（强制门禁）**：必须结合抬起后的 `wrist_{left,right}_rgb` 微距图、`front_center` 中眼图与 `claw_feedback` 共同确认“已抓稳悬空”或“已放稳脱离”（详见 `read_skill("evidence-driven-gripper/SKILL.md")` 与 `read_skill("state-verification/SKILL.md")`）。
5. **安全收尾与结束**：空臂归位调用 `x2_reset_neutral_stand`（**持物时严禁调用**，见 `read_skill("return-to-start/SKILL.md")`），确认所有目标达成或物理阻塞后调用 `finish_task` 结束任务，由后台 Hook 异步更新货架库存记忆。
