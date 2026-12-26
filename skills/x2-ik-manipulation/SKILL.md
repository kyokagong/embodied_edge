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

## 2. 推荐执行流程（Observe & Locate → Reposition if Needed → Waist Ready → Pre-Grasp → Wrist Align → Close & Verify）
1. **Observe & Locate（实时多目观测与纯双目 3D 定位 — 优先 `stereo_left`）**：每轮对话自动附带头部中眼 `front_center`、双目 `stereo_left`/`stereo_right`、腕部 `wrist_left_rgb`/`wrist_right_rgb`（带 `GRASP(500,450)` 准星）与 LiDAR/RGB-D 障碍距离。先在站立态直接从 `stereo_left` 网格读出目标 `norm1000_point` / `norm1000_bbox` 传入 `x2_ik_locate_target(camera="stereo_left", ...)`，**以返回的 `reachable` 和 `distance_from_shoulder_m / max_shoulder_reach_m`（约 `0.595 m`）为可达性依据**。
2. **Reposition（按需自主调位）**：若 `reachable == false` 或目标偏斜/被遮挡，自由调用 `x2_locomotion_move` 走近、后退（`vx < 0`）、侧移（`vy = ±0.50`）或转向（`wz = ±0.78`）调整身位（前向内置 LiDAR+RGB-D 自动刹车留出抓取净空，不会撞上纸箱/桌子），停稳后再复测定位。
3. **Waist Ready（进入可达区后再抬臂）**：确认 `reachable == true` 后，若双臂仍在站立态，先调 `x2_arm_preset(preset="ready_pick")` 切入「腰间后肘水平准备姿」并张开双爪，腕部 D405 平视前方桌面。
4. **水平直进两段式腕部视觉闭环抓取**：
   - **Stage A — `pre_grasp`（从腰间准备姿水平直进至预抓取点并悬停看腕部图）**：调用 `x2_ik_run_grasp(stage="pre_grasp", point_base=..., arm=..., approach="front")`。机械臂从腰间准备姿水平平稳前推到目标正前方约 `8~10cm` 处并完成重力下垂补偿，返回当前真实 `current_tcp_base_m`（切勿使用 `top_down` 高空下压）。
   - **Stage B — 腕部 `GRASP(500,450)` 准星精对准**：查看下一轮自动附带的 `wrist_{arm}_rgb` 微距画面（夹爪从画面正下方伸入，抓口在中上方绿色十字 `GRASP(500,450)` 处）与实测 `left_tcp`/`right_tcp` 坐标：
     - 目标在准星右侧 → `-Y`；在左侧 → `+Y`；在上方 → `+Z`；在下方 → `-Z`（近距 `10~15 cm` 处约 **100 网格 ≈ 2.2 cm**，可作步长参考）。
     - 若有偏移，调用 `x2_arm_reach_pose(arm=..., delta_base=[dx, dy, dz], claw=1.0)` 做 **`2~5 cm` 稳健渐进微调**，逐步将瓶身对正并推进到两指包裹位置（连续重力前馈已开启，微调平滑不掉臂；切勿一次大步跨过或盲目 `+Z` 抬高）。
   - **Stage C — `close_lift`（原地闭爪验证再抬升）**：确认目标已稳稳落在夹爪两指之间后，调用 `x2_ik_run_grasp(stage="close_lift", arm=...)`（可省略 `point_base`）。工具会**原地闭合夹爪并读取 `claw_feedback` 校验 `grasp_detected`**：只有确认夹住物体才垂直抬升 `+8cm`；若抓空则原地重新张开并停在目标附近（`stayed_near_target=true`），**严禁空抓时盲目抬高或撤回**。
   - 若简单场景需单步完成，仍可调用 `stage="full"`（默认），同样具备“腰间水平直进 + 先原地闭爪检验 + 空抓不盲抬”保护。
5. **Calibrate（按需动态标定）**：当场景中放置了 AprilTag / ArUco 标定码时，可调用 `x2_calibrate_cameras(mode="inspect" | "auto_8pt_hand_eye" | "auto_5pt_wrist_eye_in_hand")`，结果持久化在 `/home/agi/embodied_edge/config/calibration/` 并自动生效于定位与避障。
6. **Verify（视觉闭环复核）**：动作完成后，结合下一轮自动附带的 `wrist_{arm}_rgb`、`front_center`、实测 `tcp` 以及 `claw_feedback`、`grasp_detected` 确认物体确实随爪悬空；需要复位时调用 `x2_reset_neutral_stand`，完成后调用 `finish_task`。

## 3. 安全红线（Safety & Boundaries）
- 严禁 LLM 直接编造 14 维 `arm_pos` 数组；所有关节目标必须由确定性 IK 求解器或预设工具生成并通过 URDF 限位检查。
- 单次序列默认 `max_vel_rad_s = 0.5`（硬上限 `1.5`），帧数不超过 `1500`，采样率 `25 Hz`。
- 执行期间若收到打断信号，立即调用 `POST /v1/stop` 并终止任务。
