---
name: tool-selection
description: "Choose between built-in live multi-camera views, head look, locomotion, and binocular stereo 3D localization (x2_ik_locate_target); diagnose RGB triangulation and depth grounding failures."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_ik_locate_target
  - x2_head_look
  - x2_observe_scene
  - x2_locomotion_move
  - x2_get_robot_state
  - read_skill
---

# 感知与定位工具选择（Tool Selection & Grounding）

本技能用于指导 Agent 在商超场景中正确选择视觉观测与 3D 定位手段，减少无效工具调用并避免把错误 3D 坐标传入 IK 抓取。

## 1. 先区分“每轮自带画面”与“主动定位工具”
1. **判断方位、盘点商品、复核抓稳状态 → 直接看本轮自带画面**
   - 每轮推理已自动附带 `front_center`（中眼，带 `0..1000` 网格）、`stereo_left`（左眼，带 `0..1000` 网格）、`stereo_right`（右眼）以及操作期 `wrist_{left,right}_rgb` 微距图。
   - 纯视觉问答、确认目标在左还是右、确认手里有没有抓到东西时，**无需调用 `x2_observe_scene`**，直接看图即可。
2. **需要 3D 抓取/放置坐标 → 必须调用纯双目 `x2_ik_locate_target`**
   - 严禁靠目测凭空估算 `point_base=[x, y, z]` 下发 `x2_ik_run_grasp`。
   - **纯头部双目稠密深度架构（不依赖脚部 RGB-D 定位）**：脚部 RGB-D 只能俯视脚下地面，不适用于平视或货架场景；`x2_ik_locate_target` 完全基于头部双目（`stereo_left` + `stereo_right`）鱼眼极线自动校正后的 **全图 StereoSGBM+WLS 稠密立体视觉深度** 计算 3D 坐标。
   - **常规物体 / 透明瓶**：从 `front_center`（或 `stereo_left`）的 `0..1000` 网格读出 `norm1000_point=[u, v]` 与紧密 `norm1000_bbox=[x1, y1, x2, y2]` 传入 `x2_ik_locate_target`；抓瓶子时瞄准**瓶身中部标签/有纹理轮廓处**，若报 `stereo_low_confidence` 可微调瞄准标签或边缘后重试。
   - **抬臂后切勿盲目重跑头眼定位**：若返回 `target_occluded_by_arm` 或手臂已悬在目标前方，优先沿用腰间准备姿下已验证的 `point_base_m`，并结合 `wrist_{left,right}_rgb` 绿色准星 `GRASP(500,450)` 做 2~4 cm 水平微调。
3. **目标不在中眼/双目清晰视野内 → 先调整视角或站位**
   - 目标偏上/偏下/略偏侧：先调 `x2_head_look(yaw_rad, pitch_rad)`（注意 `yaw ∈ [-0.36, 0.36]`、`pitch ∈ [-0.38, 0.38]`，正 `pitch` 为低头）。
   - 目标过远、被相邻货架遮挡或超出转头范围：先确认安全收臂，再调 `x2_locomotion_move` 调整站位。

## 2. 定位结果的 4 项必检门槛
拿到 `x2_ik_locate_target` 返回后，执行抓取前必须逐项核对：
1. **三维合理性**：`point_base_m = [x, y, z]` 是否符合人眼直觉（例如货架/桌面在前方 `0.25~0.54m`，高度与所见层板一致）；若出现明显飘飞（如 `x > 1.2m` 命中了背景墙，或 `x < 0.12m` 命中了自身手臂），判为定位失败。
2. **三眼叠加框一致性**：若返回包含 `overlays` 或下轮画面可见框，确认标注落在**目标物体本体**而非背景货架立柱或前排遮挡物。
3. **可达性与推荐手臂**：核对 `reachable` 与 `recommended_arm`。若 `reachable == false`，转入 `read_skill("reachability-and-recovery/SKILL.md")`。
4. **选点策略**：对于细长瓶体或盒装商品，点选**纹理清晰、利于双目匹配的标签中部或实体主体中心**，避开纯透明无纹理区域和强反光高光点。

## 3. 定位异常时的深度排查参考
- 遇到透明瓶、纯白包装、双目视差漂移或 `front_center` 与 `stereo_left` 偏差较大 → 调用 `read_skill("tool-selection/references/rgb-grounding.md")`。
- 遇到 RGB-D 交叉校验深度与双目结果分歧、边缘飞点或货架层板混叠 → 调用 `read_skill("tool-selection/references/depth-grounding.md")`。
