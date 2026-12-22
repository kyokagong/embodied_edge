---
name: grasp-geometry
description: "Select contact surfaces and grasp points by local object geometry for OmniPicker parallel claws; diagnose and recover from empty grasps or post-lift slip."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_ik_locate_target
  - x2_ik_run_grasp
  - x2_arm_reach_pose
  - x2_hand_claw_control
  - read_skill
---

# 抓取几何与防滑策略（Grasp Geometry）

本技能指导如何根据商品局部几何形态选择稳定接触面，并在出现“位姿到达但抓空”或“抬起后滑落”时系统化修正。

## 1. 按局部几何特征选抓取点（不按商品名硬编码）
- **核心约束**：OmniPicker 为双指平行夹爪（`1.0` 全开，`0.0` 全闭；默认闭合目标 `0.15`），要求抓取截面的最小跨度小于夹爪有效张开宽度，且两侧有近似平行或可包络的稳定接触面。
- **选点优先级**：
  1. **重心略上方、截面收敛处**：如瓶身中上部标签区或收腰区，既避开底部桌面/层板碰撞，又防止头重脚轻翻转。
  2. **盒装/纸箱窄边中段**：沿最小宽度方向夹持，避免夹在宽于夹爪张开行程的长边上。
  3. **带提手/耳环/开口结构**：若主体过粗，优先瞄准提手或较窄颈部，而非盲抓粗大主体。
- 详细几何分类见 `read_skill("grasp-geometry/references/shape-based-grasping.md")`；接触间隙与支撑面避让计算见 `read_skill("grasp-geometry/references/contact-calculation.md")`。

## 2. 诊断“位姿到位但抓空”（Empty Grasp）
若 `x2_ik_run_grasp` 返回成功，但 `claw_feedback` 接近完全闭合（`< 0.08`）或手腕微距图显示夹爪内无物体，先按下列原因排查再调整：
1. **深度偏浅（停在物体前方）**：视觉定位停在物体外前表面或透明区域，夹爪只摸到空气或把物体向前推倒。
   - **修正**：在目标标签实心区域重新 `x2_ik_locate_target`，或结合手腕微距图用 `x2_arm_reach_pose(delta_base=[+0.02..0.03, 0, 0])` 谨慎前探后闭合夹爪。
2. **左右/高度偏移**：定位框混入了相邻商品或背景。
   - **修正**：对照手腕微距图确认偏差方向（画面左=`+Y`、右=`-Y`），修正 `norm1000_point` 重定位，或用 `x2_arm_reach_pose(delta_base=[0, dy, dz])` 厘米级微调。
3. **物体在闭合瞬间滑走/被顶倒**：接近速度过快或碰到了物体顶部边缘。
   - **修正**：降低 `max_vel_rad_s` 至 `0.30~0.35`，先张爪退回安全高度，将定位点下移到物体稳固中段（仍距桌面/层板 `>= 4 cm`）再试。

## 3. 诊断“抬起验证后滑落”（Post-Lift Slip）
若夹爪闭合时接触到了物体，但抬起 `8 cm` 后物体脱手或剧烈歪斜：
- **成因 A（重心偏置）**：抓点离重心过远（例如只夹住高瓶顶部或大盒一角）。→ 重新选点向主体中段/重心投影轴移动。
- **成因 B（表面光滑/过重/夹持不足）**：光滑圆柱瓶或较重饮品在默认 `close_value=0.15` 下摩擦力偏弱。→ 若夹爪未完全合死且仍接触物体，可在抬起前谨慎调用 `x2_hand_claw_control` 略微收紧开度（如 `0.05~0.10`），确认夹稳再抬。
- **成因 C（与货架层板或邻品刮蹭）**：抬升过程中瓶顶撞到上方层板被刮脱。→ 先检查上方层板净空，改用水平缓慢抽出（`x2_arm_reach_pose(delta_base=[-0.08, 0, +0.02])`）替代高幅垂直抬升。
