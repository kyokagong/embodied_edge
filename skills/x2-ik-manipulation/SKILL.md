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
    description: "第二阶段纯双目 3D 精确定位：在头部双目(stereo_left/stereo_right)极线校正图上执行全图 StereoSGBM+WLS 稠密双目深度估计与前景腰带 ROI 提取，计算目标在 base_link 下的 3D 坐标与三眼叠加框（完全不依赖脚部 RGB-D）"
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

## 2. 标准执行流程（Waist Ready → Pure Binocular Locate → Horizontal Pre-Grasp → Wrist Align → Close & Verify）
1. **Waist Ready（抓取任务强制起始姿）**：所有抓取/拿取任务必须从 **「腰间后肘水平准备姿 (`ready_pick`)」** 出发（Harness 会在首步自动切入并张开双爪：大臂后收 `+0.48 rad`、小臂水平前伸，TCP 位于胸前安全区，腕部 D405 天然平视前方桌面）。若双臂仍在低垂状态，先调用 `x2_upper_body_preset(preset="ready_pick")`。
2. **Observe（原生实时第一人称多传感器观测）**：多模态主模型每一步都会自动获得头部中眼 `front_center`（带 `0..1000` 网格）、前视双目左 `stereo_left`（带 `0..1000` 网格）、前视双目右 `stereo_right`、**左右手腕 D405 微距相机 `wrist_left_rgb` + `wrist_right_rgb`（带 `0..1000` 网格与绿色抓口十字准星 `GRASP(500,450)`）**，以及实测 `left_tcp`/`right_tcp` 3D 坐标和胸部 3D LiDAR 障碍距离 `chest_lidar_nearest`（F/L/R/B）。`rgbd_rgb` 硬件主要俯视脚下地面，仅用于避障建图和移动，**不作为主物体识别入口**。
3. **Locate（纯双目稠密深度 3D 精确定位 — 务必优先用 `stereo_left`）**：主模型直接从 **`stereo_left`（左眼双目，具备出厂精准鱼眼内参，Z 轴高度远比 `front_center` 精准）** 网格读出目标 `norm1000_point=[u, v]` 与 `norm1000_bbox=[x1, y1, x2, y2]` 传入 `x2_ik_locate_target(camera="stereo_left", ...)`（抓取瓶子/水杯等竖直物体时，目标点应打在**瓶身中下腰部 55%~65% 高度、有标签/边缘纹理处**，不要瞄瓶盖或空白处）。底层自动在双目极线校正图上跑全图 StereoSGBM+WLS 稠密深度并过滤前景与自遮挡。若 `reachable == false` 且 `front_clearance_blocked == false`，再按 `recommended_step_forward_m` 调整站位；**若 `front_clearance_blocked == true`（前方已有箱子/桌子阻挡），严禁切回站立或调用 `x2_locomotion_move` 前进（会导致反复放手/抬手死循环），应直接尝试水平抓取或如实汇报受阻**。
4. **水平直进两段式腕部视觉闭环抓取（禁止 `top_down`）**：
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
