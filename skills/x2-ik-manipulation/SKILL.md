---
name: x2-ik-manipulation
description: "Locate a target object via X2 head center + binocular stereo cameras (with RGB-D + 3D LiDAR obstacle avoidance), solve 7-DOF collision-free arm Inverse Kinematics (full 14-DOF arm_pos + OmniPicker claw trajectory), and execute via control-core HTTP API. Invoke when the robot needs to pick, grasp, place, reach, wave, or manipulate objects with its arms or claws."
license: Apache-2.0
robot: lingxi_x2
required_capabilities:
  - manipulation.arm_sequence
  - vision.rgbd_rgb
allowed-tools:
  - x2_observe_scene
  - x2_calibrate_cameras
  - x2_ik_locate_target
  - x2_ik_solve_grasp_sequence
  - x2_ik_execute_sequence
  - x2_ik_run_grasp
  - x2_aim_observer_arm
  - x2_wrist_measure_gap
  - x2_arm_reach_pose
  - x2_arm_gesture
  - x2_hand_claw_control
  - x2_upper_body_preset
  - x2_head_look
  - x2_set_mode
  - x2_reset_neutral_stand
  - x2_get_robot_state
  - robot_stop
tools:
  - name: x2_observe_scene
    command: ["python3", "skills/x2-ik-manipulation/scripts/scene_observe.py"]
    description: "第一阶段只读场景观察：获取头部中眼/双目与底盘传感器信息，分析眼前有哪些物品、目标在机器人左/中/右哪个方位及下一步建议"
  - name: x2_calibrate_cameras
    command: ["python3", "skills/x2-ik-manipulation/scripts/calibrate_hand_eye.py"]
    description: "动态识别 AprilTag/ArUco 标定码与物理尺寸，执行多目外参对齐(align_head)、指尖轻触手眼标定(touch_hand_eye)与腕部D405眼在手上标定(wrist_eye_in_hand)，结果持久化保存"
  - name: x2_ik_locate_target
    command: ["python3", "skills/x2-ik-manipulation/scripts/vision_locate.py"]
    description: "第二阶段方案A+B联合 3D 精确定位：头部双目中心虚拟针孔裁剪 + TensorRT Fast-FoundationStereo 神经双目（自动回退 SGBM+WLS），联合胸部竖装 E1R 多帧聚合点云锥聚类与货架层板 RANSAC 平面交点，全高度（含与机身等高及高层货架）计算 base_link 下 3D 坐标与三眼叠加框"
  - name: x2_ik_solve_grasp_sequence
    command: ["python3", "skills/x2-ik-manipulation/scripts/ik_solver.py"]
    description: "根据 base_link 下 3D 目标位姿执行 IK 求解，输出 14 维手臂关节角与夹爪动作序列 JSON"
  - name: x2_ik_execute_sequence
    command: ["python3", "skills/x2-ik-manipulation/scripts/execute_control.py"]
    description: "校验前置安全条件、切换 upper_body 模式并经 control-core 执行动作序列"
  - name: x2_ik_run_grasp
    command: ["python3", "skills/x2-ik-manipulation/scripts/run_grasp.py"]
    description: "一键串联视觉定位 → IK 求解 → control-core 执行与抓取复核（支持 --dry-run）"
---

# X2 视觉-IK 手部关节求解与抓取 Skill 操作手册

## 1. 前置检查（Prerequisites）
1. 机器人已停稳（底盘速度为 0），与目标物品在有效工作空间内。
2. `GET /v1/capabilities` 返回 `runtime_connected == true`、`execution_available == true`、`blockers == []`。
3. 若处于只读环境（`runtime_read_only == true`）或开启了 `dry_run`，**只能**做视觉定位与 IK 求解预览，严禁报告动作已完成。

## 2. 三阶段分权定位与“大模型主导终段质心包络”执行流程

> **核心分工（3D 占据空间标尺 vs 大脑）**：传统单点俯视定位会打在物体前上肩导致 Z 系统性偏高 2~4 cm。现由 `x2_ik_locate_target` 利用 `bbox` 外圈局部支撑面 `support_surface_z_m` + 前景 3D 点云输出完整的 **3D 空间体检单**：实测包络 `visible_3d_bounds_m`、锚定底面并补全背面的 `inferred_3d_box_m`（含 `center`、`extents_xyz`、`back_face_inferred`）以及对齐 OmniPicker（**TCP = 指腹夹持中心、有效指深 ~7 cm、最大开口 ~10 cm、指尖超出 TCP 前方 ~3.5 cm**）的 `grasp_hints`（`side_grasp_z_band_m`、`width_fits_gripper_10cm`、`top_down_recommended`），并将 `point_base_m` 直接修正到物体腰部中心（同时保留实测前沿 `surface_point_base_m`）。最后 8~12 cm 由大模型对照 3D 空间、当前 `TCP_Z vs 推荐侧抓Z带` 与双视角真实双指画面自主定夺最终 `delta_base`！

| 阶段 | 工况 | 工具与角色 | 权威源与红线 |
| --- | --- | --- | --- |
| **Stage-1** | 远距（`> 0.60 m`）或高层货架，手臂下垂 | `x2_ik_locate_target(camera="front_center")` + `x2_approach_target`（或 `x2_base_move_relative`） | 双目 TRT + 胸部 LiDAR；闭环停靠至工作带（箱前硬净空 `>= 0.45 m` 绝不撞箱） |
| **Stage-2** | 中近距桌面（`0.35~0.58 m`），手臂未遮挡 | `x2_ik_locate_target(camera="rgbd_rgb", norm1000_bbox=...)` → `x2_ik_run_grasp(stage="pre_grasp")` | 输出局部支撑面 `support_surface_z_m` + `visible_3d_bounds_m` + `inferred_3d_box_m` + `side_grasp_z_band_m`；**手臂遮挡严禁重测** |
| **Stage-3A（3D 体检单 + 大模型包络）** | `pre_grasp` 到位（`< 15 cm`），结合双视角画面 | `x2_arm_reach_pose(delta_base=...)`（可按需用 `x2_wrist_measure_gap(mode="active_self")` 查 D405 表面直距与指尖余量） | 对照 `TCP_Z vs 推荐侧抓Z带`、区分实测与背面推断、结合腕部真实黑色双指自主定夺包络位移；若 `wrist_extrinsics_calibrated=false`，仅信 D405 相机直距 `d405_surface_z_m` |
| **Stage-3B（副手补盲）** | 目标被挡 / 侧偏不明 / 空抓 1 次 | `x2_aim_observer_arm`（自动锁定主手重力前馈不下坠）+ 侧视画面与可选 `mode="observer_side"` | 用副手侧视看清双指与物体包络关系，再由大模型拍板最终微调 |

1. **Stage-1 Observe & Approach（观察并闭环贴近目标）**：观察 `front_center`、`rgbd_rgb` 与 `floor_rgbd_corridor`。若目标在远处（`> 0.60 m`），用 `x2_ik_locate_target(camera="front_center")` 测出 3D 坐标后调用 `x2_approach_target(target_base=..., standoff_x_m=0.46)`（或 `x2_base_move_relative` 精确步进）闭环安全走近，全程受 360° 全向 AEB（前硬停 `0.45 m`）保护绝不撞箱。
2. **Stage-2 Tabletop 3D Space Locate & Bimanual Ready-Pick（无遮挡 3D 定位 → 双手准备姿 → 一步入场）**：
   - 先在手臂下垂态用 `x2_ik_locate_target(camera="rgbd_rgb", norm1000_point=..., norm1000_bbox=...)`（务必传紧密 `norm1000_bbox`）测出局部支撑面 `support_surface_z_m`、实测 `visible_3d_bounds_m`、推断 `inferred_3d_box_m`、`grasp_hints` 与腰部中心 `point_base_m`。
   - 随后调 `x2_upper_body_preset(preset="ready_pick")` 让**双手同时抬至腰间高位准备姿**（`z ≈ 0.30 m` 高于桌面、双肘收在腰侧，确保主手与副手均脱离桌沿约束、大幅提高 IK 成功率），再调 `x2_ik_run_grasp(stage="pre_grasp", point_base=..., arm=...)`（框架会自动继承 `support_z_m` 与 `object_extents_m`，动态退距至物体前沿前方并采用 3D 框 ACM 豁免；即使直接调 `pre_grasp`，底层也会自动先执行双手 `ready_pick` 抬升）。**抬臂后严禁反复调用头部 `x2_ik_locate_target`**。
3. **Stage-3 LLM-Led 3D Centroid Envelope Closure（对照 3D 空间与双指画面包络）**：
   - 结合 `support_surface_z_m`、`visible_3d_bounds_m`、`inferred_3d_box_m`、`side_grasp_z_band_m`、每轮自动计算的 `TCP_Z vs 推荐侧抓Z带` 以及俯视特写 `rgbd_rgb_zoom*` 与腕部真实黑色双指 `wrist_{arm}_rgb`，**由你自主定夺最终 `delta_base`**，调用 `x2_arm_reach_pose(arm=..., delta_base=..., claw=1.0)` 一步（或 1~2 步）把两指指腹中心送至物体腰部质心。
   - 若 `width_fits_gripper_10cm=false` 则换窄边抓取；若 `back_face_inferred=true` 且物体为深长条形，请结合画面判断实际纵深。
   - 若需确认表面余距，可调 `x2_wrist_measure_gap(mode="active_self", active_arm=..., target_norm1000=[u,v])` 获取 `d405_surface_z_m` 与 `fingertip_to_surface_est_m`；若返回 `wrist_extrinsics_calibrated=false`，仅信相机直距与指尖余量，不要被未标定投影坐标带偏。
   - 仅当主视被挡或抓空 1 次时，才调 `x2_aim_observer_arm` 抬起副手从侧面辅助确认包络（主手重力前馈自动锁定，不会下坠）。
4. **Close & Verify（亲眼确认双指包住再原地闭爪）**：确认两根张开手指已从两侧包住物体主体且落入腰部 Z 带后，调用 `x2_ik_run_grasp(stage="close_lift", arm=...)` 原地闭合夹爪并通过 `claw_feedback` 校验 `grasp_detected` 后抬升 `+8 cm`，同步记录 `pre_close_tcp_base_m`、`pre_close_tcp_z_vs_z_band_mm`、`last_head_target_base_m` 与 `last_wrist_target_base_m` 到 `x2_grasp_probe.jsonl`。
5. **Calibrate（按需动态标定）**：当场景中放置了 AprilTag / ArUco 标定码时，可调用 `x2_calibrate_cameras(mode="inspect" | "auto_8pt_hand_eye" | "auto_5pt_wrist_eye_in_hand")`，结果持久化在 `/home/agi/embodied_edge/config/calibration/` 并自动生效于定位与避障。
6. **Verify（视觉闭环复核）**：动作完成后，结合下一轮自动附带的 `wrist_{arm}_rgb`、`front_center`、实测 `tcp` 以及 `claw_feedback`、`grasp_detected` 确认物体确实随爪悬空；需要复位时调用 `x2_reset_neutral_stand`，完成后调用 `finish_task`。

## 3. 安全红线（Safety & Boundaries）
- 严禁 LLM 直接编造 14 维 `arm_pos` 数组；所有关节目标必须由确定性 IK 求解器或预设工具生成并通过 URDF 限位检查。
- 单次序列默认 `max_vel_rad_s = 0.5`（硬上限 `1.5`），帧数不超过 `1500`，采样率 `25 Hz`。
- 执行期间若收到打断信号，立即调用 `POST /v1/stop` 并终止任务。
