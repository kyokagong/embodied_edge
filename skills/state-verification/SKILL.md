---
name: state-verification
description: "Verify physical task state before advancing or finishing: multi-object identity tracking on dense retail shelves, grasp/place confirmation via wrist & head views plus claw telemetry."
license: Apache-2.0
robot: lingxi_x2
allowed-tools:
  - x2_get_robot_state
  - x2_head_look
  - x2_ik_locate_target
  - finish_task
  - robot_stop
---

# 状态核验与多商品身份追踪（State Verification）

商超货架上往往同时陈列多件外观相近的商品，且硬件不存在“任务成功判定器”。本技能规定在推进下一阶段或调用 `finish_task` 前必须完成的物理状态核验。

## 1. 抓取成功核验（Grasp Verification Gate）
完成 `x2_ik_run_grasp` 或手动闭合夹爪并抬起后，必须同时核对以下 **3 项证据**：
1. **手腕微距图（`wrist_{left,right}_rgb`）**：目标商品可见于两指之间并紧贴指垫，且随抬升动作相对背景产生明显位移。
2. **头部中眼图（`front_center`）**：原货架/桌面位置已空出，商品被机械臂托举在空中。
3. **硬件回执（`claw_feedback` 与 `active_arm_max_err_rad`）**：
   - `claw_feedback` 未落到完全空闭（需显著大于 `0.05` 且小于全开 `0.95`）；
   - 若工具返回 `ok == false`、`dry_run == true` 或 `executed == false`，**绝不允许宣称已抓到**。

> 若视觉与回执冲突（例如回执 `ok: true` 但中眼图里水瓶还在桌上）→ **以实拍画面为准**，判为未抓到，转入 `grasp-geometry/SKILL.md` 排查。

## 2. 放置成功核验（Place Verification Gate）
完成 `x2_ik_run_place` 或松爪撤手后，必须确认：
1. **稳定支撑**：商品直立或平放于目标货架/台面/购物篮内，未倾倒、未卡在边缘摇晃。
2. **完全脱离**：`claw_feedback` 已回到张开状态（接近 `1.0`），手腕微距图确认手指与包装/提手完全分离，撤臂时未把商品挂带拖走。

## 3. 商超多物体身份追踪
当货架上同时存在多种饮品/零食（如“左边红色可乐、中间蓝色矿泉水、右边绿色绿茶”）：
- 在调用 `x2_ik_locate_target` 前，先明确锚定目标的**视觉特征（颜色/形状/标签）+ 相对方位（从左数第几个、位于哪一层）**。
- 若定位返回的叠加框或下轮画面显示瞄准到了相邻商品，立即放弃本次抓取，缩小并校准 `norm1000_bbox` 重新定位。
- 移动底盘或转动头部后，物体在图像中的像素位置会整体漂移；**永远以视觉特征和重新定位的结果为准，绝不沿用移动前的旧像素坐标**。

## 4. `finish_task` 准入条件
- 仅当**用户要求的所有子目标均通过实拍画面和遥测核验**，或已确认物理阻塞（如超臂展高度、商品缺货、只读权限）无法继续时，才调用 `finish_task`。
- `summary` 必须如实写明实际验证到的结果（例如“右臂已抓稳矿泉水并抬离台面，已恢复站立”或“目标位于顶层 z>0.72m 超出臂展，已阻塞结束”），禁止虚报完成。
